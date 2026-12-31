#!/usr/bin/env python3
import os
from pathlib import Path
import sys
import time
import math
import yaml
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SystemAndGpsTester(Node):
    def __init__(self):
        super().__init__('system_and_gps_tester')
        self.gt_odom = None
        self.est_odom = None
        self.gnss_msgs = []
        self.machine_states = []

        repo_dir = os.environ.get('SOLARROBOT_REPO_DIR', str(Path(__file__).resolve().parents[1]))
        with open(os.path.join(repo_dir, 'config', 'drilling_targets.yaml'), 'r') as f:
            self.targets = {t['id']: t for t in yaml.safe_load(f)['targets']}
        with open(os.path.join(repo_dir, 'config', 'machine_params.yaml'), 'r') as f:
            mc = yaml.safe_load(f) or {}
        self.tool_offset_x = float(mc.get('drilling_tool', {}).get('tool_offset_x_m', {}).get('value', 1.85))
        self.gnss_aux_msgs = []

        self.create_subscription(Odometry, '/odom', self._gt_cb, 20)
        self.create_subscription(Odometry, '/estimated/odom', self._est_cb, 20)
        self.create_subscription(NavSatFix, '/gnss/fix', self._gnss_cb, 10)
        self.create_subscription(NavSatFix, '/gnss/aux/fix', self._gnss_aux_cb, 10)
        self.create_subscription(String, '/machine_state', self._state_cb, 10)

    def _gt_cb(self, msg):
        self.gt_odom = msg

    def _est_cb(self, msg):
        self.est_odom = msg

    def _gnss_cb(self, msg):
        self.gnss_msgs.append(msg)

    def _gnss_aux_cb(self, msg):
        self.gnss_aux_msgs.append(msg)

    def _state_cb(self, msg):
        if not self.machine_states or self.machine_states[-1] != msg.data:
            self.get_logger().info(f'[STATE] {msg.data}')
        self.machine_states.append(msg.data)

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

    def preflight_check(self) -> bool:
        self.get_logger().info('=== 1. KONTROLA PROCESU (SIMULACE + SENZORY + MISSION CONTROLLER) ===')
        self.spin_for(2.5)

        nodes = self.get_node_names()
        errors = []

        if self.gt_odom is None:
            errors.append('Nechodi /odom (Ground Truth) -> Gazebo simulace nebezi (spust bash bringup_sim.sh).')
        if len(self.gnss_msgs) == 0:
            errors.append('Nechodi /gnss/fix -> uzel synthetic_sensors nebezi.')
        if self.est_odom is None:
            errors.append('Nechodi /estimated/odom -> uzel synthetic_sensors (lokalizacni fuze) nebezi.')
        if not self.machine_states:
            errors.append('Nechodi /machine_state -> uzel mission_controller nebezi (spust ros2 run task_logic mission_controller).')

        if errors:
            self.get_logger().error('PRE-FLIGHT KONTROLA SELHALA:')
            for e in errors:
                self.get_logger().error(f'  - {e}')
            return False

        self.get_logger().info(f'OK: Simulace, synteticke senzory i mission_controller bezi. Uzly: {nodes}')
        return True

    def set_gnss_mode(self, mode: str) -> bool:
        client = self.create_client(SetParameters, '/synthetic_sensors/set_parameters')
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Sluzba /synthetic_sensors/set_parameters neodpovida.')
            return False
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='gnss_mode',
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=mode),
            )
        ]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        return bool(res and res.results and res.results[0].successful)

    def test_gps_modes(self) -> bool:
        self.get_logger().info('=== 2. TEST REZIMU GPS (NORMAL / DEGRADED / UNAVAILABLE) ===')
        for mode in ('NORMAL', 'DEGRADED', 'UNAVAILABLE'):
            if not self.set_gnss_mode(mode):
                self.get_logger().error(f'Selhalo prepnuti gnss_mode na {mode}')
                return False
            self.gnss_msgs.clear()
            self.spin_for(1.5)
            if not self.gnss_msgs:
                self.get_logger().error(f'V rezimu {mode} neprisly zpravy /gnss/fix')
                return False

            last = self.gnss_msgs[-1]
            if mode == 'UNAVAILABLE':
                if last.status.status != NavSatStatus.STATUS_NO_FIX or not math.isnan(last.latitude):
                    self.get_logger().error('UNAVAILABLE nevratil STATUS_NO_FIX / NaN')
                    return False
                self.get_logger().info('OK [UNAVAILABLE]: status=NO_FIX, lat/lon=NaN')
            else:
                std_xy = math.sqrt(last.position_covariance[0])
                self.get_logger().info(f'OK [{mode}]: lat={last.latitude:.7f}, lon={last.longitude:.7f}, std_xy={std_xy:.2f} m')

        self.set_gnss_mode('NORMAL')
        return True

    def wait_for_drill_completion(self, timeout_sec: float = 180.0) -> bool:
        self.get_logger().info(f'=== 3. CEKANI NA DOKONCENI VRTU A VALIDACE VRTÁKU (tool_link) ===')
        saw_drill = any('state=DRILL' in s for s in self.machine_states)
        end = time.monotonic() + timeout_sec

        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            for s in self.machine_states:
                if 'state=DRILL' in s:
                    saw_drill = True
                if saw_drill and 'state=VERIFY' in s:
                    parts = dict(item.split('=') for item in s.split(';') if '=' in item)
                    tid = parts.get('target_id', 'DRILL_01')
                    tgt = self.targets[tid]

                    # Skutecna poloha vrtaku (tool_link) z Ground Truth (/odom)
                    gt_pos = self.gt_odom.pose.pose.position
                    gt_yaw = yaw_from_quat(self.gt_odom.pose.pose.orientation)
                    gt_tool_x = gt_pos.x + self.tool_offset_x * math.cos(gt_yaw)
                    gt_tool_y = gt_pos.y + self.tool_offset_x * math.sin(gt_yaw)

                    true_drill_err = math.hypot(tgt['x'] - gt_tool_x, tgt['y'] - gt_tool_y)
                    loc_err = math.hypot(
                        gt_pos.x - self.est_odom.pose.pose.position.x,
                        gt_pos.y - self.est_odom.pose.pose.position.y,
                    )
                    self.get_logger().info(
                        f'USPECH [{tid}]: Vrt dokoncen! Skutecna chyba vrtaku (GT tool_link vs cil) = {true_drill_err:.3f} m '
                        f'| Chyba lokalizace ze senzoru = {loc_err:.3f} m'
                    )
                    return True

        self.get_logger().error(f'TIMEOUT: Vrt nebyl dokoncen do {timeout_sec:.0f} s. Stavy: {list(dict.fromkeys(self.machine_states))}')
        return False


def main():
    rclpy.init()
    tester = SystemAndGpsTester()
    try:
        if not tester.preflight_check():
            sys.exit(1)
        if not tester.test_gps_modes():
            sys.exit(2)
        if not tester.wait_for_drill_completion(timeout_sec=180.0):
            sys.exit(3)
    finally:
        tester.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
