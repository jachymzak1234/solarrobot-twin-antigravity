#!/usr/bin/env python3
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
from sensor_msgs.msg import NavSatFix, NavSatStatus, Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import Header


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SyntheticSensorsNode(Node):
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
        self.to_utm33 = Transformer.from_crs('EPSG:4326', 'EPSG:3045', always_xy=True)

        seed = int(seed_cfg.get('default_seed', 42))
        self.rng = np.random.default_rng(seed)

        self.gnss_cfg = sensor_cfg.get('gnss', {})
        self.gnss_rate = float(self.gnss_cfg.get('update_rate_hz', self.gnss_cfg.get('rate_hz', 10.0)))
        self.gnss_frame = self.gnss_cfg.get('antenna_frame', 'gnss_link')
        self.lever_arm = self.gnss_cfg.get('lever_arm_xyz', [0.25, 0.0, 2.30])
        default_mode = str(seed_cfg.get('active_gnss_mode', 'NORMAL')).upper()

        self.declare_parameter('gnss_mode', default_mode)
        self.gnss_mode = str(self.get_parameter('gnss_mode').value).upper()
        self.add_on_set_parameters_callback(self._on_param_change)

        self.drift_x = 0.0
        self.drift_y = 0.0
        self.latest_gt_odom = None

        # Stav odhadu polohy (slepý vuci /odom - fuzuje pouze /gnss/fix + /wheel_odom + /imu/data)
        self.est_x = None
        self.est_y = None
        self.est_yaw = None
        self.prev_wheel_odom = None
        self.latest_imu_wz = 0.0

        # Ground truth odebira POUZE generator syntetickych senzoru (nikdy rizeni ani fúze)
        self.gt_odom_sub = self.create_subscription(Odometry, '/odom', self._gt_odom_cb, 50)
        self.wheel_sub = self.create_subscription(Odometry, '/wheel_odom', self._wheel_cb, 50)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self._imu_cb, 100)
        self.radar_sub = self.create_subscription(LaserScan, '/radar/raw_scan', self._radar_cb, 20)

        self.gnss_pub = self.create_publisher(NavSatFix, '/gnss/fix', 10)
        self.est_odom_pub = self.create_publisher(Odometry, '/estimated/odom', 20)
        self.radar_pub = self.create_publisher(PointCloud2, '/radar/points', 10)

        self.gnss_timer = self.create_timer(1.0 / self.gnss_rate, self._publish_gnss)

        self.get_logger().info(
            f"Synteticke senzory + Lokalizacni fuze (/estimated/odom) spusteny | "
            f"GNSS rezim: {self.gnss_mode} ({self.gnss_rate} Hz) | Seed: {seed}"
        )

    def _load_yaml(self, path):
        if os.path.exists(path):
            with open(path, 'r') as f:
                return yaml.safe_load(f) or {}
        return {}

    def _get_mode_cfg(self):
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
                    self.get_logger().info(f"Zmena rezimu GNSS na: {self.gnss_mode}")
                    return SetParametersResult(successful=True)
                return SetParametersResult(successful=False, reason="Povolene: NORMAL, DEGRADED, UNAVAILABLE")
        return SetParametersResult(successful=True)

    def _gt_odom_cb(self, msg: Odometry):
        self.latest_gt_odom = msg
        if self.est_yaw is None:
            self.est_yaw = yaw_from_quat(msg.pose.pose.orientation)

    def _imu_cb(self, msg: Imu):
        self.latest_imu_wz = msg.angular_velocity.z

    def _wheel_cb(self, msg: Odometry):
        # Predikce odhadu polohy ciste z prokluzujici odometrie pasu a IMU (BEZ Ground Truth)
        if self.prev_wheel_odom is None:
            self.prev_wheel_odom = msg
            return

        dt = (msg.header.stamp.sec - self.prev_wheel_odom.header.stamp.sec) + \
             (msg.header.stamp.nanosec - self.prev_wheel_odom.header.stamp.nanosec) * 1e-9
        if dt <= 0.0 or dt > 0.5:
            self.prev_wheel_odom = msg
            return

        dx_w = msg.pose.pose.position.x - self.prev_wheel_odom.pose.pose.position.x
        dy_w = msg.pose.pose.position.y - self.prev_wheel_odom.pose.pose.position.y
        prev_wyaw = yaw_from_quat(self.prev_wheel_odom.pose.pose.orientation)
        # Dopredna slozka pohybu z odometrie pasu (zatizena prokluzem)
        ds = dx_w * math.cos(prev_wyaw) + dy_w * math.sin(prev_wyaw)
        self.prev_wheel_odom = msg

        if self.est_x is None or self.est_y is None or self.est_yaw is None:
            return

        self.est_yaw = normalize_angle(self.est_yaw + self.latest_imu_wz * dt)
        self.est_x += ds * math.cos(self.est_yaw)
        self.est_y += ds * math.sin(self.est_yaw)
        self._publish_estimated_odom(msg.header.stamp)

    def _update_filter_with_gnss(self, gnss_msg: NavSatFix):
        if gnss_msg.status.status == NavSatStatus.STATUS_NO_FIX or math.isnan(gnss_msg.latitude):
            return

        e, n = self.to_utm33.transform(gnss_msg.longitude, gnss_msg.latitude)
        ant_x = e - self.origin_e
        ant_y = n - self.origin_n

        yaw = self.est_yaw if self.est_yaw is not None else 0.0
        lx, ly = float(self.lever_arm[0]), float(self.lever_arm[1])
        # Odecteni lever-armu anteny -> ziskame merenou polohu base_link
        meas_x = ant_x - (lx * math.cos(yaw) - ly * math.sin(yaw))
        meas_y = ant_y - (lx * math.sin(yaw) + ly * math.cos(yaw))

        if self.est_x is None or self.est_y is None:
            self.est_x = meas_x
            self.est_y = meas_y
            return

        var_xy = max(gnss_msg.position_covariance[0], 1e-4)
        # Kalmanuv zisk podle sumu GPS (RTK NORMAL -> silna korekce, DEGRADED -> potlaceni sumu)
        alpha = 0.75 if var_xy < 0.01 else 0.12
        self.est_x += alpha * (meas_x - self.est_x)
        self.est_y += alpha * (meas_y - self.est_y)
        self._publish_estimated_odom(gnss_msg.header.stamp)

    def _publish_estimated_odom(self, stamp):
        if self.est_x is None or self.est_y is None or self.est_yaw is None:
            return
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(self.est_x)
        odom.pose.pose.position.y = float(self.est_y)
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = math.sin(self.est_yaw * 0.5)
        odom.pose.pose.orientation.w = math.cos(self.est_yaw * 0.5)
        self.est_odom_pub.publish(odom)

    def _publish_gnss(self):
        if self.latest_gt_odom is None:
            return

        mode_cfg = self._get_mode_cfg()
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.gnss_frame

        if self.gnss_mode == 'UNAVAILABLE':
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.status.service = NavSatStatus.SERVICE_GPS
            msg.latitude = float('nan')
            msg.longitude = float('nan')
            msg.altitude = float('nan')
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            self.gnss_pub.publish(msg)
            return

        h_std = float(mode_cfg.get('horizontal_std_dev_m', mode_cfg.get('horizontal_std_m', 0.02)))
        v_std = float(mode_cfg.get('vertical_std_dev_m', mode_cfg.get('vertical_std_m', 0.05)))
        drift_rate = float(mode_cfg.get('drift_rate_mps', 0.02 if self.gnss_mode == 'DEGRADED' else 0.0))

        dt = 1.0 / self.gnss_rate
        if drift_rate > 0.0:
            self.drift_x += float(self.rng.normal(0.0, drift_rate * dt))
            self.drift_y += float(self.rng.normal(0.0, drift_rate * dt))

        pos = self.latest_gt_odom.pose.pose.position
        gt_yaw = yaw_from_quat(self.latest_gt_odom.pose.pose.orientation)
        lx, ly, lz = float(self.lever_arm[0]), float(self.lever_arm[1]), float(self.lever_arm[2])

        # Fyzicka poloha anteny gnss_link ve svete + synteticky sum a drift
        ant_x = pos.x + (lx * math.cos(gt_yaw) - ly * math.sin(gt_yaw)) + self.drift_x + float(self.rng.normal(0.0, h_std))
        ant_y = pos.y + (lx * math.sin(gt_yaw) + ly * math.cos(gt_yaw)) + self.drift_y + float(self.rng.normal(0.0, h_std))
        ant_z = pos.z + lz + float(self.rng.normal(0.0, v_std))

        lon, lat = self.to_wgs84.transform(self.origin_e + ant_x, self.origin_n + ant_y)

        msg.status.status = NavSatStatus.STATUS_SBAS_FIX if self.gnss_mode == 'NORMAL' else NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GALILEO
        msg.latitude = float(lat)
        msg.longitude = float(lon)
        msg.altitude = float(self.origin_h + ant_z)
        msg.position_covariance = [h_std**2, 0.0, 0.0, 0.0, h_std**2, 0.0, 0.0, 0.0, v_std**2]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.gnss_pub.publish(msg)

        # Predame synteticke zasumele GNSS mereni do lokalizacniho filtru
        self._update_filter_with_gnss(msg)

    def _radar_cb(self, scan: LaserScan):
        vx = self.latest_gt_odom.twist.twist.linear.x if self.latest_gt_odom else 0.0
        wz = self.latest_gt_odom.twist.twist.angular.z if self.latest_gt_odom else 0.0

        points_bytes = []
        angle = scan.angle_min
        for r in scan.ranges:
            if scan.range_min < r < scan.range_max and math.isfinite(r):
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                z = 0.0
                v_radial = -(vx * math.cos(angle) - wz * 1.75 * math.sin(angle)) + float(self.rng.normal(0.0, 0.08))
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
