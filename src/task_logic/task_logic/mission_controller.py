#!/usr/bin/env python3
import csv
import math
import os
from pathlib import Path
import yaml

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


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


def ramp_value(current: float, target: float, max_accel: float, max_decel: float, dt: float) -> float:
    diff = target - current
    accelerating = (abs(target) > abs(current)) and (target * current >= 0.0)
    limit = (max_accel if accelerating else max_decel) * dt
    if abs(diff) <= limit:
        return target
    return current + math.copysign(limit, diff)


class MissionControllerNode(Node):
    """Autonomous drilling mission controller using strictly EKF-estimated state (/estimated/odom).

    Phases per target:
      IDLE -> TRAVEL -> ALIGN -> FINE_DOCK -> ANCHOR -> DRILL -> VERIFY -> (next target | COMPLETE)
    Enters FAULT on GNSS loss/stale data or docking stall timeout.
    """

    def __init__(self):
        super().__init__('mission_controller')

        default_repo = os.environ.get('SOLARROBOT_REPO_DIR', str(Path(__file__).resolve().parents[3]))
        self.declare_parameter('repo_dir', default_repo)
        base_dir = str(self.get_parameter('repo_dir').value)

        targets_data = self._load_yaml(os.path.join(base_dir, 'config', 'drilling_targets.yaml'))
        machine_data = self._load_yaml(os.path.join(base_dir, 'config', 'machine_params.yaml'))

        self.site_name = targets_data.get('site_name', 'worksite')
        self.targets = targets_data.get('targets', [])
        if not self.targets:
            raise RuntimeError("No drilling targets found in config/drilling_targets.yaml.")

        limits = machine_data.get('motion_limits', {})
        self.v_max = float(limits.get('linear_velocity_max_mps', {}).get('value', 0.85))
        self.a_lin_max = float(limits.get('linear_acceleration_max_mps2', {}).get('value', 0.50))
        self.d_lin_max = float(limits.get('linear_deceleration_max_mps2', {}).get('value', 0.80))
        self.w_max = float(limits.get('angular_velocity_max_radps', {}).get('value', 0.40))
        self.a_ang_max = float(limits.get('angular_acceleration_max_radps2', {}).get('value', 0.35))

        tool_cfg = machine_data.get('drilling_tool', {})
        self.tool_offset_x = float(tool_cfg.get('tool_offset_x_m', {}).get('value', 1.85))
        self.tool_offset_y = float(tool_cfg.get('tool_offset_y_m', {}).get('value', 0.0))
        self.tool_offset_z = float(tool_cfg.get('tool_offset_z_m', {}).get('value', 0.0))

        # Tight RTK-grade tolerances (achievable with dual-antenna RTK EKF)
        self.dock_pos_tol_m = 0.04
        self.dock_yaw_tol_rad = math.radians(1.5)
        self.align_yaw_tol_rad = math.radians(1.5)

        self.state = 'IDLE'
        self.prev_active_state = 'TRAVEL'
        self.target_idx = 0
        self.fault_flag = 'NONE'
        self.state_enter_time = self.get_clock().now()
        self.dock_settle_since = None

        self.curr_v = 0.0
        self.curr_w = 0.0

        self.phase_durations = {
            'IDLE': 1.0,
            'ANCHOR': 1.2,
            'DRILL': 2.5,
            'VERIFY': 0.8,
        }

        # State estimate from EKF (/estimated/odom) - NO Ground Truth
        self.x = None
        self.y = None
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.meas_vx = 0.0
        self.meas_wz = 0.0

        self.last_gnss_time = None
        self.gnss_seen = False
        self.gnss_status = NavSatStatus.STATUS_NO_FIX

        sim_rec = os.path.join(base_dir, 'sim_recordings')
        os.makedirs(sim_rec, exist_ok=True)
        self.csv_path = os.path.join(sim_rec, f'{self.site_name}_mission_log.csv')
        self.csv_file = open(self.csv_path, 'w', newline='', encoding='utf-8')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'timestamp_sec', 'state', 'target_id', 'fault_flag',
            'est_base_x_m', 'est_base_y_m', 'est_yaw_rad',
            'est_tool_x_m', 'est_tool_y_m',
            'target_x_m', 'target_y_m', 'est_tool_error_m'
        ])

        self.create_subscription(Odometry, '/estimated/odom', self._est_odom_cb, 20)
        self.create_subscription(NavSatFix, '/gnss/fix', self._gnss_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/machine_state', 10)

        self.dt = 0.05
        self.ctrl_timer = self.create_timer(self.dt, self._control_loop)
        self.state_timer = self.create_timer(0.10, self._publish_state)

        self.get_logger().info(
            f"MissionController v4.0 (Dual-RTK EKF + 3D tool_link + PD/dock) | "
            f"Site: {self.site_name} | Targets: {len(self.targets)} | "
            f"tool_offset_x={self.tool_offset_x:.2f} m | tol={self.dock_pos_tol_m:.2f} m"
        )

    def _load_yaml(self, path: str) -> dict:
        if os.path.exists(path):
            with open(path, 'r', encoding='utf-8') as f:
                return yaml.safe_load(f) or {}
        return {}

    def _est_odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.roll, self.pitch, self.yaw = euler_from_quat(q.x, q.y, q.z, q.w)
        self.meas_vx = msg.twist.twist.linear.x
        self.meas_wz = msg.twist.twist.angular.z

    def _gnss_cb(self, msg: NavSatFix):
        self.last_gnss_time = self.get_clock().now()
        self.gnss_seen = True
        self.gnss_status = int(msg.status.status)

    def _get_tool_xy(self):
        """3D tilt-compensated horizontal projection of tool_link into world frame."""
        # Rotate tool offset by roll/pitch before rotating by yaw
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        tx_b = self.tool_offset_x
        ty_b = self.tool_offset_y
        tz_b = self.tool_offset_z
        # R_x(roll)
        y1 = cr * ty_b - sr * tz_b
        z1 = sr * ty_b + cr * tz_b
        # R_y(pitch)
        x_lvl = cp * tx_b + sp * z1
        y_lvl = y1
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        tx = self.x + (x_lvl * cy - y_lvl * sy)
        ty = self.y + (x_lvl * sy + y_lvl * cy)
        return tx, ty

    def _send_ramped_cmd(self, target_v: float, target_w: float):
        # Respect configured acceleration/deceleration limits strictly
        self.curr_v = ramp_value(self.curr_v, target_v, self.a_lin_max, self.d_lin_max, self.dt)
        self.curr_w = ramp_value(self.curr_w, target_w, self.a_ang_max, self.a_ang_max, self.dt)
        cmd = Twist()
        cmd.linear.x = float(self.curr_v)
        cmd.angular.z = float(self.curr_w)
        self.cmd_pub.publish(cmd)

    def _stop_smooth(self):
        self._send_ramped_cmd(0.0, 0.0)

    def _stop_immediate(self):
        self.curr_v = 0.0
        self.curr_w = 0.0
        self.cmd_pub.publish(Twist())

    def _transition_to(self, new_state: str, fault: str = 'NONE'):
        if self.state == new_state and self.fault_flag == fault:
            return
        if self.state not in ('FAULT', 'COMPLETE') and new_state == 'FAULT':
            self.prev_active_state = self.state
        self.state = new_state
        self.fault_flag = fault
        self.state_enter_time = self.get_clock().now()
        self.dock_settle_since = None

        tgt = self.targets[min(self.target_idx, len(self.targets) - 1)]
        tool_x, tool_y = self._get_tool_xy() if self.x is not None else (0.0, 0.0)
        tool_dist = math.hypot(tgt['x'] - tool_x, tgt['y'] - tool_y)
        now_sec = self.state_enter_time.nanoseconds * 1e-9

        self.csv_writer.writerow([
            f"{now_sec:.3f}", self.state, tgt['id'], self.fault_flag,
            f"{(self.x or 0.0):.4f}", f"{(self.y or 0.0):.4f}", f"{self.yaw:.5f}",
            f"{tool_x:.4f}", f"{tool_y:.4f}",
            f"{tgt['x']:.4f}", f"{tgt['y']:.4f}", f"{tool_dist:.4f}"
        ])
        self.csv_file.flush()
        self.get_logger().info(
            f"[{self.state}] Target: {tgt['id']} | Est tool_link error: {tool_dist:.3f} m | Fault: {self.fault_flag}"
        )
        self._publish_state()

    def _publish_state(self):
        tgt = self.targets[min(self.target_idx, len(self.targets) - 1)]
        msg = String()
        msg.data = (
            f"state={self.state};target_id={tgt['id']};"
            f"progress={self.target_idx}/{len(self.targets)};fault={self.fault_flag}"
        )
        self.state_pub.publish(msg)

    def _control_loop(self):
        if self.x is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.state_enter_time).nanoseconds * 1e-9

        # GNSS health monitor
        if self.gnss_seen and self.last_gnss_time is not None:
            gnss_age = (now - self.last_gnss_time).nanoseconds * 1e-9
            gnss_ok = (gnss_age <= 2.0) and (self.gnss_status != NavSatStatus.STATUS_NO_FIX)
            if not gnss_ok:
                if self.state not in ('FAULT', 'COMPLETE'):
                    self._stop_immediate()
                    self._transition_to('FAULT', fault='GNSS_UNAVAILABLE')
                return
            elif self.state == 'FAULT' and self.fault_flag == 'GNSS_UNAVAILABLE':
                self._transition_to(self.prev_active_state if self.prev_active_state in ('TRAVEL', 'ALIGN', 'FINE_DOCK', 'DOCK_BACKUP') else 'TRAVEL', fault='NONE')

        if self.state == 'COMPLETE' or self.state == 'FAULT':
            self._stop_immediate()
            return

        tgt = self.targets[self.target_idx]
        target_yaw = float(tgt.get('yaw', 0.0))
        is_degraded = (self.gnss_status == NavSatStatus.STATUS_SBAS_FIX)
        v_cap = self.v_max * (0.5 if is_degraded else 1.0)

        tool_x, tool_y = self._get_tool_xy()
        dx_tool = tgt['x'] - tool_x
        dy_tool = tgt['y'] - tool_y
        tool_dist = math.hypot(dx_tool, dy_tool)

        # Approach staging point well behind target so post-pivot drift stays behind the drill point
        standoff = 1.20
        approach_base_x = tgt['x'] - (self.tool_offset_x + standoff) * math.cos(target_yaw)
        approach_base_y = tgt['y'] - (self.tool_offset_x + standoff) * math.sin(target_yaw)
        dx_app = approach_base_x - self.x
        dy_app = approach_base_y - self.y
        dist_app = math.hypot(dx_app, dy_app)

        if self.state == 'IDLE':
            self._stop_immediate()
            if elapsed >= self.phase_durations['IDLE']:
                self._transition_to('TRAVEL')

        elif self.state == 'TRAVEL':
            if dist_app <= 0.18:
                self._stop_smooth()
                if abs(self.curr_v) < 0.03 and abs(self.meas_vx) < 0.05:
                    self._transition_to('ALIGN')
                return

            desired_heading = math.atan2(dy_app, dx_app)
            err_fwd = normalize_angle(desired_heading - self.yaw)
            err_rev = normalize_angle(desired_heading - normalize_angle(self.yaw + math.pi))

            # Use reverse gear for short repositions when it saves a large pivot
            if dist_app < 4.0 and abs(err_rev) < abs(err_fwd):
                direction = -1.0
                heading_err = err_rev
            else:
                direction = 1.0
                heading_err = err_fwd

            # Damped PD yaw control
            w_cmd = 1.6 * heading_err - 0.18 * self.meas_wz
            w_cmd = max(-self.w_max, min(self.w_max, w_cmd))

            # Pivot in place only for very large heading errors (> ~65 deg), else blend smoothly
            if abs(heading_err) > 1.13:
                self._send_ramped_cmd(0.0, w_cmd)
            else:
                v_brake = math.sqrt(2.0 * (self.d_lin_max * 0.65) * max(0.0, dist_app - 0.05))
                turn_scale = max(0.15, math.cos(heading_err) ** 2)
                v_mag = min(v_cap, max(0.08, v_brake)) * turn_scale
                self._send_ramped_cmd(direction * v_mag, w_cmd)

        elif self.state == 'ALIGN':
            align_err = normalize_angle(target_yaw - self.yaw)
            if abs(align_err) <= self.align_yaw_tol_rad and abs(self.meas_wz) < 0.04:
                self._stop_immediate()
                self._transition_to('FINE_DOCK')
                return

            if elapsed > 20.0:
                self._stop_immediate()
                self._transition_to('FAULT', fault='ALIGN_TIMEOUT')
                return

            # Smooth PD yaw controller (no hardcoded bang-bang minimum speed)
            w_cmd = 1.9 * align_err - 0.25 * self.meas_wz
            # Gentle stiction breakaway only when nearly stationary with non-trivial error
            if abs(align_err) > self.align_yaw_tol_rad and abs(self.meas_wz) < 0.015 and abs(w_cmd) < 0.08:
                w_cmd = math.copysign(0.08, align_err)
            w_cmd = max(-self.w_max, min(self.w_max, w_cmd))
            self._send_ramped_cmd(0.0, w_cmd)

        elif self.state == 'FINE_DOCK':
            # Non-holonomic precision docking onto target_base = target - tool_offset * u(target_yaw)
            cy, sy = math.cos(self.yaw), math.sin(self.yaw)
            err_long = dx_tool * cy + dy_tool * sy
            err_lat = -dx_tool * sy + dy_tool * cy
            align_err = normalize_angle(target_yaw - self.yaw)

            within_tol = (tool_dist <= self.dock_pos_tol_m) and (abs(align_err) <= self.dock_yaw_tol_rad)
            if within_tol:
                self._stop_immediate()
                if self.dock_settle_since is None:
                    self.dock_settle_since = now
                elif (now - self.dock_settle_since).nanoseconds * 1e-9 >= 0.30:
                    self._transition_to('ANCHOR')
                return
            self.dock_settle_since = None

            # If overshot longitudinally or laterally offset with too little runway, re-stage cleanly
            if (err_long < -0.06 and abs(err_lat) > 0.03) or (abs(err_lat) > 0.045 and err_long < 0.35):
                self._stop_immediate()
                self._transition_to('DOCK_BACKUP')
                return

            if elapsed > 35.0:
                self._stop_immediate()
                self._transition_to('FAULT', fault='DOCK_TIMEOUT')
                return

            # Smooth proportional longitudinal velocity with gentle stiction breakaway
            if abs(err_long) <= 0.015:
                v_cmd = 0.0
            else:
                v_cmd = max(-0.22, min(0.25, 0.70 * err_long))
                if abs(self.meas_vx) < 0.01 and abs(v_cmd) < 0.045:
                    v_cmd = math.copysign(0.045, err_long)

            # While moving forward, blend target-line heading tracking (eliminates lateral error cleanly)
            if err_long > 0.05:
                lookahead = max(err_long, 0.45)
                los_err = math.atan2(err_lat, lookahead)
                w_cmd = 1.6 * los_err + 0.6 * align_err - 0.22 * self.meas_wz
            else:
                w_cmd = 1.8 * align_err - 0.22 * self.meas_wz
            if abs(align_err) <= 0.012 and abs(err_lat) <= 0.015:
                w_cmd = 0.0
            w_cmd = max(-0.28, min(0.28, w_cmd))
            self._send_ramped_cmd(v_cmd, w_cmd)

        elif self.state == 'DOCK_BACKUP':
            # Reverse cleanly behind target to create runway and eliminate non-holonomic lateral offset
            goal_base_x = tgt['x'] - (self.tool_offset_x + 1.0) * math.cos(target_yaw)
            goal_base_y = tgt['y'] - (self.tool_offset_x + 1.0) * math.sin(target_yaw)
            dx_g = goal_base_x - self.x
            dy_g = goal_base_y - self.y
            dist_g = math.hypot(dx_g, dy_g)
            desired_rev_heading = normalize_angle(math.atan2(dy_g, dx_g) + math.pi)
            rev_err = normalize_angle(desired_rev_heading - self.yaw)

            if dist_g <= 0.20 or elapsed > 15.0:
                self._stop_immediate()
                self._transition_to('ALIGN')
                return

            w_cmd = max(-0.30, min(0.30, 1.5 * rev_err - 0.18 * self.meas_wz))
            v_mag = min(0.30, max(0.08, 0.55 * dist_g)) * max(0.2, math.cos(rev_err))
            self._send_ramped_cmd(-v_mag, w_cmd)

        elif self.state == 'ANCHOR':
            self._stop_immediate()
            if elapsed >= self.phase_durations['ANCHOR']:
                self._transition_to('DRILL')

        elif self.state == 'DRILL':
            self._stop_immediate()
            if elapsed >= self.phase_durations['DRILL']:
                self._transition_to('VERIFY')

        elif self.state == 'VERIFY':
            self._stop_immediate()
            if elapsed >= self.phase_durations['VERIFY']:
                self.target_idx += 1
                if self.target_idx >= len(self.targets):
                    self._transition_to('COMPLETE')
                    self.get_logger().info("MISSION COMPLETE: All drilling targets finished!")
                else:
                    self._transition_to('TRAVEL')

    def destroy_node(self):
        self._stop_immediate()
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MissionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
