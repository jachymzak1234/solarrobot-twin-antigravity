#!/usr/bin/env python3
from collections import deque
import math
import os
from pathlib import Path
import yaml
import numpy as np
from pyproj import Transformer

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def euler_from_quat(qx: float, qy: float, qz: float, qw: float):
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def quat_from_euler(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def rot_rp_matrix(roll: float, pitch: float) -> np.ndarray:
    """R_y(pitch) @ R_x(roll) to project chassis lever arms onto the horizontal heading plane."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=float)
    return ry @ rx


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class DualAntennaEKFNode(Node):
    """4-state Extended Kalman Filter: [x, y, yaw, gyro_bias_z].

    STRICTLY BLIND to Ground Truth /odom. Fuses ONLY:
      - /gnss/fix (primary RTK antenna)
      - /gnss/aux/fix (secondary RTK antenna -> moving-baseline heading)
      - /imu/data (100 Hz gyro Z + tilt estimate roll/pitch)
      - /wheel_odom (forward incremental displacement prediction)
    """

    def __init__(self):
        super().__init__('state_estimator')

        default_repo = os.environ.get('SOLARROBOT_REPO_DIR', str(Path(__file__).resolve().parents[3]))
        self.declare_parameter('repo_dir', default_repo)
        base_dir = str(self.get_parameter('repo_dir').value)

        targets_cfg = self._load_yaml(os.path.join(base_dir, 'config', 'drilling_targets.yaml'))
        sensor_cfg = self._load_yaml(os.path.join(base_dir, 'config', 'sensor_params.yaml'))

        self.origin_e = float(targets_cfg.get('origin_easting', 609000.0))
        self.origin_n = float(targets_cfg.get('origin_northing', 5426999.99))
        self.origin_h = float(targets_cfg.get('origin_elevation_msl', 193.825))

        gnss_cfg = sensor_cfg.get('gnss', {})
        self.r1 = np.array(gnss_cfg.get('lever_arm_xyz', [-0.65, 0.90, 2.35]), dtype=float)
        self.r2 = np.array(gnss_cfg.get('aux_lever_arm_xyz', [-0.65, -0.90, 2.35]), dtype=float)
        self.r_mid = 0.5 * (self.r1 + self.r2)
        self.b_vec = self.r2 - self.r1
        self.baseline_m = float(np.linalg.norm(self.b_vec[:2]))
        modes = gnss_cfg.get('modes', {})
        self.rel_std_normal = float(modes.get('normal', {}).get('relative_std_dev_m', 0.005))
        self.rel_std_degraded = float(modes.get('degraded', {}).get('relative_std_dev_m', 0.06))

        imu_cfg = sensor_cfg.get('imu', {})
        gyro_cfg = imu_cfg.get('gyroscope', {})
        self.gyro_std = float(gyro_cfg.get('stddev_rad_s', 0.003))
        self.gyro_bias_rw = max(float(gyro_cfg.get('random_walk_rad_s2_sqrthz', 0.00002)), 1e-5)

        self.to_utm33 = Transformer.from_crs('EPSG:4326', 'EPSG:3045', always_xy=True)

        # EKF state: [x, y, yaw, b_z]
        self.initialized = False
        self.state = np.zeros(4, dtype=float)
        self.P = np.diag([1.0, 1.0, 0.5, 1e-4])
        # Ring buffer of (timestamp_sec, state_vector) for GNSS latency compensation
        self.state_hist = deque(maxlen=250)

        # Tilt & IMU tracking (from /imu/data only)
        self.roll = 0.0
        self.pitch = 0.0
        self.last_imu_t = None
        self.prev_wz = 0.0
        self.last_wz_corr = 0.0
        self.last_vx = 0.0
        self.last_z_est = 0.0

        self.prev_wheel_msg = None
        self.latest_primary = None
        self.latest_aux = None
        self.last_pair_stamp = None

        # Strictly sensor-only subscriptions (NO /odom!)
        self.create_subscription(NavSatFix, '/gnss/fix', self._gnss_primary_cb, 10)
        self.create_subscription(NavSatFix, '/gnss/aux/fix', self._gnss_aux_cb, 10)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 100)
        self.create_subscription(Odometry, '/wheel_odom', self._wheel_cb, 50)

        self.est_odom_pub = self.create_publisher(Odometry, '/estimated/odom', 20)
        self.heading_pub = self.create_publisher(PoseWithCovarianceStamped, '/gnss/heading', 10)

        self.get_logger().info(
            f"DualAntennaEKF started (blind to /odom) | Baseline: {self.baseline_m:.2f} m | "
            f"Mid lever arm: {np.round(self.r_mid, 3).tolist()}"
        )

    def _load_yaml(self, path: str) -> dict:
        if os.path.exists(path):
            with open(path, 'r', encoding='utf-8') as f:
                return yaml.safe_load(f) or {}
        return {}

    def _imu_cb(self, msg: Imu):
        t = stamp_to_sec(msg.header.stamp)
        # Estimate roll/pitch from IMU orientation quaternion (or gravity vector if identity/unset)
        q = msg.orientation
        q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if q_norm > 0.5:
            self.roll, self.pitch, _ = euler_from_quat(q.x, q.y, q.z, q.w)
        else:
            ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z
            if math.sqrt(ax * ax + ay * ay + az * az) > 7.0:
                roll_acc = math.atan2(ay, az)
                pitch_acc = math.atan2(-ax, math.hypot(ay, az))
                self.roll = 0.9 * self.roll + 0.1 * roll_acc
                self.pitch = 0.9 * self.pitch + 0.1 * pitch_acc

        wz = float(msg.angular_velocity.z)
        if self.last_imu_t is not None:
            dt = t - self.last_imu_t
            if 0.0 < dt < 0.2 and self.initialized:
                # Trapezoidal gyro integration with online bias correction
                wz_avg = 0.5 * (self.prev_wz + wz) - self.state[3]
                self.last_wz_corr = wz_avg
                self.state[2] = normalize_angle(self.state[2] + wz_avg * dt)

                F = np.eye(4, dtype=float)
                F[2, 3] = -dt
                Q = np.zeros((4, 4), dtype=float)
                Q[2, 2] = (self.gyro_std ** 2) * dt + 1e-6 * dt
                Q[3, 3] = (self.gyro_bias_rw ** 2) * dt
                self.P = F @ self.P @ F.T + Q
                self.state_hist.append((t, self.state.copy()))
        self.last_imu_t = t
        self.prev_wz = wz

    def _wheel_cb(self, msg: Odometry):
        if self.prev_wheel_msg is None:
            self.prev_wheel_msg = msg
            return

        dt = stamp_to_sec(msg.header.stamp) - stamp_to_sec(self.prev_wheel_msg.header.stamp)
        if dt <= 0.0 or dt > 0.5:
            self.prev_wheel_msg = msg
            return

        dx_w = msg.pose.pose.position.x - self.prev_wheel_msg.pose.pose.position.x
        dy_w = msg.pose.pose.position.y - self.prev_wheel_msg.pose.pose.position.y
        _, _, prev_wyaw = euler_from_quat(
            self.prev_wheel_msg.pose.pose.orientation.x,
            self.prev_wheel_msg.pose.pose.orientation.y,
            self.prev_wheel_msg.pose.pose.orientation.z,
            self.prev_wheel_msg.pose.pose.orientation.w,
        )
        # Forward displacement along chassis axis, projected to horizontal plane using IMU pitch
        ds_chassis = dx_w * math.cos(prev_wyaw) + dy_w * math.sin(prev_wyaw)
        ds_horiz = ds_chassis * math.cos(self.pitch)
        self.last_vx = ds_chassis / dt
        self.prev_wheel_msg = msg

        if not self.initialized:
            return

        yaw = self.state[2]
        self.state[0] += ds_horiz * math.cos(yaw)
        self.state[1] += ds_horiz * math.sin(yaw)

        F = np.eye(4, dtype=float)
        F[0, 2] = -ds_horiz * math.sin(yaw)
        F[1, 2] = ds_horiz * math.cos(yaw)

        # Track slip uncertainty scales with distance driven
        sigma_ds = max(0.06 * abs(ds_horiz), 0.002)
        Q = np.zeros((4, 4), dtype=float)
        Q[0, 0] = (sigma_ds ** 2) * (math.cos(yaw) ** 2) + 1e-5 * dt
        Q[1, 1] = (sigma_ds ** 2) * (math.sin(yaw) ** 2) + 1e-5 * dt
        Q[2, 2] = (0.01 * abs(ds_horiz)) ** 2
        self.P = F @ self.P @ F.T + Q

        self._publish_estimated_odom(msg.header.stamp)

    def _to_local_xyz(self, msg: NavSatFix):
        e, n = self.to_utm33.transform(msg.longitude, msg.latitude)
        return np.array([e - self.origin_e, n - self.origin_n, msg.altitude - self.origin_h], dtype=float)

    def _gnss_primary_cb(self, msg: NavSatFix):
        if msg.status.status == NavSatStatus.STATUS_NO_FIX or math.isnan(msg.latitude):
            return
        self.latest_primary = msg
        self._try_dual_antenna_update()

    def _gnss_aux_cb(self, msg: NavSatFix):
        if msg.status.status == NavSatStatus.STATUS_NO_FIX or math.isnan(msg.latitude):
            return
        self.latest_aux = msg
        self._try_dual_antenna_update()

    def _state_at_time(self, t_meas: float) -> np.ndarray:
        """Interpolate predicted EKF state at measurement timestamp to cancel GNSS latency lag."""
        if not self.state_hist:
            return self.state.copy()
        if t_meas <= self.state_hist[0][0]:
            return self.state_hist[0][1].copy()
        if t_meas >= self.state_hist[-1][0]:
            return self.state.copy()
        prev_t, prev_s = self.state_hist[0]
        for cur_t, cur_s in self.state_hist:
            if cur_t >= t_meas:
                dt = cur_t - prev_t
                if dt < 1e-6:
                    return cur_s.copy()
                alpha = (t_meas - prev_t) / dt
                s = prev_s + alpha * (cur_s - prev_s)
                s[2] = normalize_angle(prev_s[2] + alpha * normalize_angle(cur_s[2] - prev_s[2]))
                return s
            prev_t, prev_s = cur_t, cur_s
        return self.state.copy()

    def _try_dual_antenna_update(self):
        if self.latest_primary is None or self.latest_aux is None:
            return

        t1 = stamp_to_sec(self.latest_primary.header.stamp)
        t2 = stamp_to_sec(self.latest_aux.header.stamp)
        if abs(t1 - t2) > 0.03:
            return
        if self.last_pair_stamp is not None and abs(t1 - self.last_pair_stamp) < 1e-4:
            return
        self.last_pair_stamp = t1

        p1 = self._to_local_xyz(self.latest_primary)
        p2 = self._to_local_xyz(self.latest_aux)
        mid = 0.5 * (p1 + p2)
        baseline_world = p2[:2] - p1[:2]
        meas_len = float(np.linalg.norm(baseline_world))

        # Project lever arms using IMU roll/pitch for accurate slope compensation
        R_rp = rot_rp_matrix(self.roll, self.pitch)
        r_mid_lvl = R_rp @ self.r_mid
        b_lvl = R_rp @ self.b_vec
        expected_len = float(np.linalg.norm(b_lvl[:2]))
        alpha_base = math.atan2(b_lvl[1], b_lvl[0])

        is_rtk_fixed = (
            self.latest_primary.status.status == NavSatStatus.STATUS_GBAS_FIX
            and self.latest_aux.status.status == NavSatStatus.STATUS_GBAS_FIX
        )
        var_xy = max(float(self.latest_primary.position_covariance[0]), 1e-4)
        rel_std = self.rel_std_normal if is_rtk_fixed else self.rel_std_degraded
        var_yaw = (rel_std / max(expected_len, 0.5)) ** 2

        # Reject wild multipath baseline outliers
        baseline_valid = abs(meas_len - expected_len) < (0.15 if is_rtk_fixed else 0.50)
        yaw_meas = normalize_angle(math.atan2(baseline_world[1], baseline_world[0]) - alpha_base)

        if baseline_valid:
            h_msg = PoseWithCovarianceStamped()
            h_msg.header.stamp = self.latest_primary.header.stamp
            h_msg.header.frame_id = 'odom'
            qx, qy, qz, qw = quat_from_euler(self.roll, self.pitch, yaw_meas)
            h_msg.pose.pose.position.x = float(mid[0] - (r_mid_lvl[0] * math.cos(yaw_meas) - r_mid_lvl[1] * math.sin(yaw_meas)))
            h_msg.pose.pose.position.y = float(mid[1] - (r_mid_lvl[0] * math.sin(yaw_meas) + r_mid_lvl[1] * math.cos(yaw_meas)))
            h_msg.pose.pose.position.z = float(mid[2] - r_mid_lvl[2])
            h_msg.pose.pose.orientation.x = qx
            h_msg.pose.pose.orientation.y = qy
            h_msg.pose.pose.orientation.z = qz
            h_msg.pose.pose.orientation.w = qw
            cov = [0.0] * 36
            cov[0] = var_xy
            cov[7] = var_xy
            cov[35] = var_yaw
            h_msg.pose.covariance = cov
            self.heading_pub.publish(h_msg)

        if not self.initialized:
            if not baseline_valid:
                return
            init_x = mid[0] - (r_mid_lvl[0] * math.cos(yaw_meas) - r_mid_lvl[1] * math.sin(yaw_meas))
            init_y = mid[1] - (r_mid_lvl[0] * math.sin(yaw_meas) + r_mid_lvl[1] * math.cos(yaw_meas))
            self.state = np.array([init_x, init_y, yaw_meas, 0.0], dtype=float)
            self.P = np.diag([var_xy, var_xy, var_yaw, 1e-4])
            self.last_z_est = float(mid[2] - r_mid_lvl[2])
            self.initialized = True
            self.get_logger().info(
                f"EKF initialized from dual-antenna RTK: x={init_x:.3f}, y={init_y:.3f}, "
                f"yaw={math.degrees(yaw_meas):.2f} deg"
            )
            self._publish_estimated_odom(self.latest_primary.header.stamp)
            return

        # Latency-compensated innovation: compare measurement z(t1) against predicted state x(t1)
        x_meas = self._state_at_time(t1)
        psi = x_meas[2]
        cp, sp = math.cos(psi), math.sin(psi)
        rx, ry = float(r_mid_lvl[0]), float(r_mid_lvl[1])

        pred_mid_x = x_meas[0] + rx * cp - ry * sp
        pred_mid_y = x_meas[1] + rx * sp + ry * cp

        if baseline_valid:
            y_res = np.array([
                mid[0] - pred_mid_x,
                mid[1] - pred_mid_y,
                normalize_angle(yaw_meas - psi),
            ], dtype=float)
            H = np.array([
                [1.0, 0.0, -rx * sp - ry * cp, 0.0],
                [0.0, 1.0,  rx * cp - ry * sp, 0.0],
                [0.0, 0.0,  1.0,               0.0],
            ], dtype=float)
            R = np.diag([var_xy, var_xy, var_yaw])
        else:
            y_res = np.array([
                mid[0] - pred_mid_x,
                mid[1] - pred_mid_y,
            ], dtype=float)
            H = np.array([
                [1.0, 0.0, -rx * sp - ry * cp, 0.0],
                [0.0, 1.0,  rx * cp - ry * sp, 0.0],
            ], dtype=float)
            R = np.diag([var_xy, var_xy])

        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.state = self.state + K @ y_res
        self.state[2] = normalize_angle(self.state[2])
        # Clamp gyro bias to realistic bounds (+/- 0.05 rad/s)
        self.state[3] = float(np.clip(self.state[3], -0.05, 0.05))

        # Joseph form covariance update for numerical stability
        I_KH = np.eye(4, dtype=float) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        self.last_z_est = float(mid[2] - r_mid_lvl[2])
        self._publish_estimated_odom(self.latest_primary.header.stamp)

    def _publish_estimated_odom(self, stamp):
        if not self.initialized:
            return
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(self.state[0])
        odom.pose.pose.position.y = float(self.state[1])
        odom.pose.pose.position.z = float(self.last_z_est)

        qx, qy, qz, qw = quat_from_euler(self.roll, self.pitch, float(self.state[2]))
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        cov = [0.0] * 36
        cov[0] = float(self.P[0, 0])
        cov[1] = float(self.P[0, 1])
        cov[6] = float(self.P[1, 0])
        cov[7] = float(self.P[1, 1])
        cov[35] = float(self.P[2, 2])
        odom.pose.covariance = cov

        odom.twist.twist.linear.x = float(self.last_vx)
        odom.twist.twist.angular.z = float(self.last_wz_corr)
        self.est_odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = DualAntennaEKFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
