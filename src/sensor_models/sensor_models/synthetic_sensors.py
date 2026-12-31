#!/usr/bin/env python3
from collections import deque
import math
import os
from pathlib import Path
import struct
import yaml
import numpy as np
from pyproj import Transformer

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus, LaserScan, PointCloud2, PointField
from std_msgs.msg import Header


def rot_matrix_from_quat(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """3x3 rotation matrix from unit quaternion (body -> world)."""
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],
        [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)],
    ], dtype=float)


class SyntheticSensorsNode(Node):
    """Generates noisy dual-antenna RTK GNSS (/gnss/fix, /gnss/aux/fix) and radar point clouds.

    Strictly decoupled from state estimation: reads Ground Truth /odom solely to synthesize
    realistic sensor measurements with common-mode errors, moving-baseline noise, drift,
    latency, and dropouts.
    """

    def __init__(self):
        super().__init__('synthetic_sensors')

        default_repo = os.environ.get('SOLARROBOT_REPO_DIR', str(Path(__file__).resolve().parents[3]))
        self.declare_parameter('repo_dir', default_repo)
        base_dir = str(self.get_parameter('repo_dir').value)

        targets_cfg = self._load_yaml(os.path.join(base_dir, 'config', 'drilling_targets.yaml'))
        sensor_cfg = self._load_yaml(os.path.join(base_dir, 'config', 'sensor_params.yaml'))
        seed_cfg = self._load_yaml(os.path.join(base_dir, 'config', 'scenario_seeds.yaml'))

        self.origin_e = float(targets_cfg.get('origin_easting', 609000.0))
        self.origin_n = float(targets_cfg.get('origin_northing', 5426999.99))
        self.origin_h = float(targets_cfg.get('origin_elevation_msl', 193.825))

        self.to_wgs84 = Transformer.from_crs('EPSG:3045', 'EPSG:4326', always_xy=True)

        # Support both new schema (reproducibility.master_seed) and legacy fallback
        repro = seed_cfg.get('reproducibility', {}) if isinstance(seed_cfg.get('reproducibility'), dict) else {}
        seed = int(repro.get('master_seed', seed_cfg.get('default_seed', 42)))
        self.rng = np.random.default_rng(seed)

        self.gnss_cfg = sensor_cfg.get('gnss', {})
        self.gnss_rate = float(self.gnss_cfg.get('update_rate_hz', 10.0))
        self.gnss_frame = str(self.gnss_cfg.get('antenna_frame', 'gnss_link'))
        self.gnss_aux_frame = str(self.gnss_cfg.get('aux_antenna_frame', 'gnss_aux_link'))
        self.lever_arm = np.array(self.gnss_cfg.get('lever_arm_xyz', [-0.65, 0.90, 2.35]), dtype=float)
        self.aux_lever_arm = np.array(self.gnss_cfg.get('aux_lever_arm_xyz', [-0.65, -0.90, 2.35]), dtype=float)

        scenarios = seed_cfg.get('scenarios', {}) if isinstance(seed_cfg.get('scenarios'), dict) else {}
        nominal_mode = scenarios.get('baseline_nominal', {}).get('gnss_mode', 'NORMAL')
        default_mode = str(seed_cfg.get('active_gnss_mode', nominal_mode)).upper()

        self.declare_parameter('gnss_mode', default_mode)
        self.gnss_mode = str(self.get_parameter('gnss_mode').value).upper()
        self.add_on_set_parameters_callback(self._on_param_change)

        self.drift_x = 0.0
        self.drift_y = 0.0
        self.latest_gt_odom = None
        self.latency_queue = deque()  # (due_ns, primary_msg, aux_msg)

        # Ground Truth /odom is consumed ONLY here to simulate physical sensors
        self.gt_odom_sub = self.create_subscription(Odometry, '/odom', self._gt_odom_cb, 50)
        self.radar_sub = self.create_subscription(LaserScan, '/radar/raw_scan', self._radar_cb, 20)

        self.gnss_pub = self.create_publisher(NavSatFix, '/gnss/fix', 10)
        self.gnss_aux_pub = self.create_publisher(NavSatFix, '/gnss/aux/fix', 10)
        self.radar_pub = self.create_publisher(PointCloud2, '/radar/points', 10)

        self.gnss_timer = self.create_timer(1.0 / self.gnss_rate, self._sample_gnss)
        self.flush_timer = self.create_timer(0.02, self._flush_latency_queue)

        baseline = float(np.linalg.norm(self.aux_lever_arm[:2] - self.lever_arm[:2]))
        self.get_logger().info(
            f"Dual-antenna synthetic sensors started | Mode: {self.gnss_mode} ({self.gnss_rate:.1f} Hz) | "
            f"Baseline: {baseline:.2f} m | Seed: {seed}"
        )

    def _load_yaml(self, path: str) -> dict:
        if os.path.exists(path):
            with open(path, 'r', encoding='utf-8') as f:
                return yaml.safe_load(f) or {}
        return {}

    def _get_mode_cfg(self) -> dict:
        modes = self.gnss_cfg.get('modes', {})
        return modes.get(self.gnss_mode.lower(), modes.get(self.gnss_mode.upper(), {}))

    def _on_param_change(self, params):
        for p in params:
            if p.name == 'gnss_mode':
                val = str(p.value).upper()
                if val in ('NORMAL', 'DEGRADED', 'UNAVAILABLE'):
                    self.gnss_mode = val
                    self.drift_x = 0.0
                    self.drift_y = 0.0
                    self.latency_queue.clear()
                    self.get_logger().info(f"GNSS mode changed to: {self.gnss_mode}")
                    return SetParametersResult(successful=True)
                return SetParametersResult(
                    successful=False, reason="Allowed: NORMAL, DEGRADED, UNAVAILABLE"
                )
        return SetParametersResult(successful=True)

    def _gt_odom_cb(self, msg: Odometry):
        self.latest_gt_odom = msg

    def _make_fix_msg(self, stamp, frame_id: str, status_code: int,
                      pos_local: np.ndarray, h_std: float, v_std: float) -> NavSatFix:
        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.status.status = status_code
        msg.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GALILEO

        if status_code == NavSatStatus.STATUS_NO_FIX:
            msg.latitude = float('nan')
            msg.longitude = float('nan')
            msg.altitude = float('nan')
            msg.position_covariance = [0.0] * 9
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            return msg

        lon, lat = self.to_wgs84.transform(
            self.origin_e + float(pos_local[0]),
            self.origin_n + float(pos_local[1]),
        )
        msg.latitude = float(lat)
        msg.longitude = float(lon)
        msg.altitude = float(self.origin_h + float(pos_local[2]))
        msg.position_covariance = [
            h_std ** 2, 0.0, 0.0,
            0.0, h_std ** 2, 0.0,
            0.0, 0.0, v_std ** 2,
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return msg

    def _sample_gnss(self):
        if self.latest_gt_odom is None:
            return

        now = self.get_clock().now()
        stamp = now.to_msg()
        mode_cfg = self._get_mode_cfg()

        if self.gnss_mode == 'UNAVAILABLE':
            p_msg = self._make_fix_msg(stamp, self.gnss_frame, NavSatStatus.STATUS_NO_FIX, np.zeros(3), 999.0, 999.0)
            a_msg = self._make_fix_msg(stamp, self.gnss_aux_frame, NavSatStatus.STATUS_NO_FIX, np.zeros(3), 999.0, 999.0)
            self.gnss_pub.publish(p_msg)
            self.gnss_aux_pub.publish(a_msg)
            return

        dropout_prob = float(mode_cfg.get('dropout_probability', 0.0))
        if dropout_prob > 0.0 and self.rng.random() < dropout_prob:
            return

        h_std = float(mode_cfg.get('horizontal_std_dev_m', 0.02))
        v_std = float(mode_cfg.get('vertical_std_dev_m', 0.05))
        rel_std = float(mode_cfg.get('relative_std_dev_m', 0.005 if self.gnss_mode == 'NORMAL' else 0.06))
        drift_rate = float(mode_cfg.get('drift_rate_mps', 0.02 if self.gnss_mode == 'DEGRADED' else 0.0))
        latency_s = max(0.0, float(mode_cfg.get('latency_s', 0.0)))

        dt = 1.0 / self.gnss_rate
        if drift_rate > 0.0:
            self.drift_x += float(self.rng.normal(0.0, drift_rate * dt))
            self.drift_y += float(self.rng.normal(0.0, drift_rate * dt))

        pos = self.latest_gt_odom.pose.pose.position
        q = self.latest_gt_odom.pose.pose.orientation
        base_pos = np.array([pos.x, pos.y, pos.z], dtype=float)
        R = rot_matrix_from_quat(q.x, q.y, q.z, q.w)

        # Common-mode atmospheric/multipath error shared by both antennas
        common_err = np.array([
            self.drift_x + float(self.rng.normal(0.0, h_std)),
            self.drift_y + float(self.rng.normal(0.0, h_std)),
            float(self.rng.normal(0.0, v_std)),
        ], dtype=float)

        # Independent moving-baseline carrier-phase noise per antenna
        per_ant_std = rel_std / math.sqrt(2.0)
        rel_err_1 = np.array([
            float(self.rng.normal(0.0, per_ant_std)),
            float(self.rng.normal(0.0, per_ant_std)),
            float(self.rng.normal(0.0, per_ant_std * 2.0)),
        ], dtype=float)
        rel_err_2 = np.array([
            float(self.rng.normal(0.0, per_ant_std)),
            float(self.rng.normal(0.0, per_ant_std)),
            float(self.rng.normal(0.0, per_ant_std * 2.0)),
        ], dtype=float)

        ant1_pos = base_pos + R @ self.lever_arm + common_err + rel_err_1
        ant2_pos = base_pos + R @ self.aux_lever_arm + common_err + rel_err_2

        # ROS NavSatStatus standard mapping (matches bag_to_csv.py):
        #   STATUS_GBAS_FIX (2) = RTK fixed (NORMAL)
        #   STATUS_SBAS_FIX (1) = RTK float / multipath (DEGRADED)
        status_code = NavSatStatus.STATUS_GBAS_FIX if self.gnss_mode == 'NORMAL' else NavSatStatus.STATUS_SBAS_FIX

        p_msg = self._make_fix_msg(stamp, self.gnss_frame, status_code, ant1_pos, h_std, v_std)
        a_msg = self._make_fix_msg(stamp, self.gnss_aux_frame, status_code, ant2_pos, h_std, v_std)

        due_ns = now.nanoseconds + int(latency_s * 1e9)
        self.latency_queue.append((due_ns, p_msg, a_msg))

    def _flush_latency_queue(self):
        now_ns = self.get_clock().now().nanoseconds
        while self.latency_queue and self.latency_queue[0][0] <= now_ns:
            _, p_msg, a_msg = self.latency_queue.popleft()
            self.gnss_pub.publish(p_msg)
            self.gnss_aux_pub.publish(a_msg)

    def _radar_cb(self, scan: LaserScan):
        vx = self.latest_gt_odom.twist.twist.linear.x if self.latest_gt_odom else 0.0
        wz = self.latest_gt_odom.twist.twist.angular.z if self.latest_gt_odom else 0.0
        radar_x = 1.90

        points_bytes = []
        angle = scan.angle_min
        for r in scan.ranges:
            if scan.range_min < r < scan.range_max and math.isfinite(r):
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                z = 0.0
                v_radial = -(vx * math.cos(angle) - wz * radar_x * math.sin(angle)) + float(self.rng.normal(0.0, 0.08))
                rcs = float(max(1.0, 25.0 - 0.3 * r + self.rng.normal(0.0, 2.0)))
                points_bytes.append(struct.pack('<fffff', x, y, z, v_radial, rcs))
            angle += scan.angle_increment

        header = Header()
        header.stamp = scan.header.stamp
        header.frame_id = 'radar_link'

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='radial_velocity', offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name='rcs', offset=16, datatype=PointField.FLOAT32, count=1),
        ]

        pc2 = PointCloud2()
        pc2.header = header
        pc2.height = 1
        pc2.width = len(points_bytes)
        pc2.fields = fields
        pc2.is_bigendian = False
        pc2.point_step = 20
        pc2.row_step = 20 * len(points_bytes)
        pc2.is_dense = True
        pc2.data = b''.join(points_bytes)
        self.radar_pub.publish(pc2)


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticSensorsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
