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


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quat(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def ramp_value(current, target, max_accel, max_decel, dt):
    diff = target - current
    accelerating = (abs(target) > abs(current)) and (target * current >= 0.0)
    limit = (max_accel if accelerating else max_decel) * dt
    if abs(diff) <= limit:
        return target
    return current + math.copysign(limit, diff)


class MissionControllerNode(Node):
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
            raise RuntimeError("V config/drilling_targets.yaml nebyly nalezeny zadne cilove body.")

        limits = machine_data.get('motion_limits', {})
        self.v_max = float(limits.get('linear_velocity_max_mps', {}).get('value', 0.85))
        self.a_lin_max = float(limits.get('linear_acceleration_max_mps2', {}).get('value', 0.50))
        self.d_lin_max = float(limits.get('linear_deceleration_max_mps2', {}).get('value', 0.80))
        self.w_max = float(limits.get('angular_velocity_max_radps', {}).get('value', 0.40))
        self.a_ang_max = float(limits.get('angular_acceleration_max_radps2', {}).get('value', 0.35))

        self.tool_offset_x = 1.85

        self.state = 'IDLE'
        self.target_idx = 0
        self.fault_flag = 'NONE'
        self.state_enter_time = self.get_clock().now()

        self.curr_v = 0.0
        self.curr_w = 0.0
        self.segment_start = None
        self.dock_realign_back = False

        self.phase_durations = {
            'IDLE': 1.0,
            'ANCHOR': 1.2,
            'DRILL': 2.5,
            'VERIFY': 0.8,
        }

        self.x = None
        self.y = None
        self.yaw = 0.0
        self.last_gnss_time = None
        self.gnss_seen = False
        self.gnss_ok = True

        os.makedirs(os.path.join(base_dir, 'sim_recordings'), exist_ok=True)
        self.csv_path = os.path.join(base_dir, 'sim_recordings', f'{self.site_name}_mission_log.csv')
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'timestamp_sec', 'state', 'target_id', 'fault_flag',
            'est_base_x_m', 'est_base_y_m', 'est_yaw_rad',
            'est_tool_x_m', 'est_tool_y_m',
            'target_x_m', 'target_y_m', 'est_tool_error_m'
        ])

        self.est_odom_sub = self.create_subscription(Odometry, '/estimated/odom', self._est_odom_cb, 20)
        self.gnss_sub = self.create_subscription(NavSatFix, '/gnss/fix', self._gnss_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/machine_state', 10)

        self.dt = 0.05
        self.ctrl_timer = self.create_timer(self.dt, self._control_loop)
        self.state_timer = self.create_timer(0.10, self._publish_state)

        self.get_logger().info(
            f"MissionController v3.1 (Sensor-driven + tool_link={self.tool_offset_x} m) spusten | "
            f"Lokalita: {self.site_name} | Vrtu: {len(self.targets)}"
        )

    def _load_yaml(self, path):
        if os.path.exists(path):
            with open(path, 'r') as f:
                return yaml.safe_load(f) or {}
        return {}

    def _est_odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

    def _gnss_cb(self, msg: NavSatFix):
        self.last_gnss_time = self.get_clock().now()
        self.gnss_seen = True
        self.gnss_ok = (msg.status.status != NavSatStatus.STATUS_NO_FIX) and not math.isnan(msg.latitude)

    def _get_tool_xy(self):
        tx = self.x + self.tool_offset_x * math.cos(self.yaw)
        ty = self.y + self.tool_offset_x * math.sin(self.yaw)
        return tx, ty

    def _send_ramped_cmd(self, target_v, target_w):
        self.curr_v = ramp_value(self.curr_v, target_v, self.a_lin_max, self.d_lin_max, self.dt)
        self.curr_w = ramp_value(self.curr_w, target_w, self.a_ang_max * 1.4, self.a_ang_max * 2.0, self.dt)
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

    def _transition_to(self, new_state, fault='NONE'):
        if self.state == new_state and self.fault_flag == fault:
            return
        self.state = new_state
        self.fault_flag = fault
        self.state_enter_time = self.get_clock().now()

        if new_state == 'TRAVEL' and self.x is not None:
            self.segment_start = self._get_tool_xy()
        elif new_state == 'FINE_DOCK':
            self.dock_realign_back = False

        tgt = self.targets[min(self.target_idx, len(self.targets) - 1)]
        tool_x, tool_y = self._get_tool_xy() if self.x is not None else (0.0, 0.0)
        tool_dist = math.hypot(tgt['x'] - tool_x, tgt['y'] - tool_y)
        now_sec = self.state_enter_time.nanoseconds * 1e-9

        self.csv_writer.writerow([
            f"{now_sec:.3f}", self.state, tgt['id'], self.fault_flag,
            f"{(self.x or 0.0):.3f}", f"{(self.y or 0.0):.3f}", f"{self.yaw:.3f}",
            f"{tool_x:.3f}", f"{tool_y:.3f}",
            f"{tgt['x']:.3f}", f"{tgt['y']:.3f}", f"{tool_dist:.3f}"
        ])
        self.csv_file.flush()
        self.get_logger().info(
            f"[{self.state}] Cil: {tgt['id']} | Odhadovana chyba vrtaku (tool_link): {tool_dist:.3f} m | Fault: {self.fault_flag}"
        )
        self._publish_state()

    def _publish_state(self):
        tgt = self.targets[min(self.target_idx, len(self.targets) - 1)]
        msg = String()
        msg.data = f"state={self.state};target_id={tgt['id']};progress={self.target_idx}/{len(self.targets)};fault={self.fault_flag}"
        self.state_pub.publish(msg)

    def _control_loop(self):
        if self.x is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.state_enter_time).nanoseconds * 1e-9

        if self.gnss_seen and self.last_gnss_time is not None:
            gnss_age = (now - self.last_gnss_time).nanoseconds * 1e-9
            if gnss_age > 2.0 or not self.gnss_ok:
                if self.state not in ('FAULT', 'COMPLETE'):
                    self._stop_immediate()
                    self._transition_to('FAULT', fault='GNSS_UNAVAILABLE')
                return
            elif self.state == 'FAULT':
                self._transition_to('TRAVEL', fault='NONE')

        if self.state == 'COMPLETE':
            self._stop_immediate()
            return

        tgt = self.targets[self.target_idx]
        target_yaw = float(tgt.get('yaw', 0.0))

        tool_x, tool_y = self._get_tool_xy()
        dx_tool = tgt['x'] - tool_x
        dy_tool = tgt['y'] - tool_y
        tool_dist = math.hypot(dx_tool, dy_tool)

        standoff = 0.50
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
            if dist_app <= 0.25:
                self._stop_smooth()
                if abs(self.curr_v) < 0.06:
                    self._transition_to('ALIGN')
                return

            desired_heading = math.atan2(dy_app, dx_app)
            err_fwd = normalize_angle(desired_heading - self.yaw)
            err_rev = normalize_angle(desired_heading - normalize_angle(self.yaw + math.pi))

            if dist_app < 3.5 and abs(err_rev) < abs(err_fwd):
                direction = -1.0
                heading_err = err_rev
            else:
                direction = 1.0
                heading_err = err_fwd

            if abs(heading_err) > 0.45:
                raw_w = 1.8 * heading_err
                w_cmd = max(-self.w_max, min(self.w_max, raw_w if abs(raw_w) > 0.25 else math.copysign(0.25, heading_err)))
                self._send_ramped_cmd(0.0, w_cmd)
            else:
                v_brake = math.sqrt(2.0 * (self.d_lin_max * 0.65) * max(0.0, dist_app - 0.12))
                v_mag = min(self.v_max, max(0.18, v_brake)) * math.cos(heading_err)
                w_cmd = max(-self.w_max, min(self.w_max, 1.8 * heading_err))
                self._send_ramped_cmd(direction * v_mag, w_cmd)

        elif self.state == 'ALIGN':
            align_err = normalize_angle(target_yaw - self.yaw)
            if abs(align_err) <= 0.04 or elapsed > 6.0:
                self._stop_immediate()
                self._transition_to('FINE_DOCK')
            else:
                raw_w = 2.4 * align_err
                min_w = 0.28 if align_err > 0 else -0.28
                w_cmd = raw_w if abs(raw_w) > 0.28 else min_w
                w_cmd = max(-self.w_max, min(self.w_max, w_cmd))
                self._send_ramped_cmd(0.0, w_cmd)

        elif self.state == 'FINE_DOCK':
            err_long = dx_tool * math.cos(self.yaw) + dy_tool * math.sin(self.yaw)
            err_lat = -dx_tool * math.sin(self.yaw) + dy_tool * math.cos(self.yaw)
            align_err = normalize_angle(target_yaw - self.yaw)

            if (tool_dist <= 0.08 and abs(align_err) <= 0.08) or (elapsed > 10.0 and tool_dist <= 0.20):
                self._stop_immediate()
                self._transition_to('ANCHOR')
                return

            if abs(err_long) <= 0.025:
                v_creep = 0.0
            else:
                v_creep = max(-0.14, min(0.14, 0.75 * err_long))
                if abs(v_creep) < 0.08:
                    v_creep = math.copysign(0.08, err_long)

            w_dock = 0.0 if (abs(align_err) < 0.04 and abs(err_lat) < 0.04) else max(-0.14, min(0.14, 0.9 * align_err + 0.4 * err_lat))
            self._send_ramped_cmd(v_creep, w_dock)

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
                    self.get_logger().info("MISE DOKONCENA: Vsech 20 vrtu odvrtano!")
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
