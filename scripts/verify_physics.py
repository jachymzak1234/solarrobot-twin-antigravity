#!/usr/bin/env python3
import argparse
import math
import struct
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2, Image


def euler_from_quat(qx, qy, qz, qw):
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    return math.degrees(roll), math.degrees(pitch)


class PhysicsAndSensorsVerifier(Node):
    def __init__(self):
        super().__init__('physics_verifier')
        self.counts = {'odom': 0, 'wheel_odom': 0, 'imu': 0, 'gnss': 0, 'lidar': 0, 'camera': 0, 'radar': 0}

        # Odometry & path tracking
        self.prev_gt_xy = None
        self.prev_wh_xy = None
        self.gt_path_m = 0.0
        self.wh_path_m = 0.0
        self.z_samples = []
        self.v_samples = []
        self.w_samples = []
        self.roll_samples = []
        self.pitch_samples = []

        # IMU tracking
        self.imu_g_samples = []
        self.gyro_z_samples = []

        # Lidar, Camera, Radar
        self.lidar_pts = 0
        self.cam_res = None
        self.radar_pts = 0
        self.radar_v_min = 0.0
        self.radar_v_max = 0.0

        self.create_subscription(Odometry, '/odom', self._cb_odom, 50)
        self.create_subscription(Odometry, '/wheel_odom', self._cb_wheel, 50)
        self.create_subscription(Imu, '/imu/data', self._cb_imu, 100)
        self.create_subscription(NavSatFix, '/gnss/fix', self._cb_gnss, 10)
        self.create_subscription(PointCloud2, '/lidar/points', self._cb_lidar, 10)
        self.create_subscription(Image, '/camera/image_raw', self._cb_cam, 10)
        self.create_subscription(PointCloud2, '/radar/points', self._cb_radar, 20)

    def _cb_odom(self, msg: Odometry):
        self.counts['odom'] += 1
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t = msg.twist.twist

        if self.prev_gt_xy is not None and math.hypot(t.linear.x, t.linear.y) > 0.12:
            self.gt_path_m += math.hypot(p.x - self.prev_gt_xy[0], p.y - self.prev_gt_xy[1])
        self.prev_gt_xy = (p.x, p.y)

        self.z_samples.append(p.z)
        self.v_samples.append(math.hypot(t.linear.x, t.linear.y))
        self.w_samples.append(abs(t.angular.z))

        roll, pitch = euler_from_quat(q.x, q.y, q.z, q.w)
        self.roll_samples.append(roll)
        self.pitch_samples.append(pitch)

    def _cb_wheel(self, msg: Odometry):
        self.counts['wheel_odom'] += 1
        p = msg.pose.pose.position
        t = msg.twist.twist
        if self.prev_wh_xy is not None and abs(t.linear.x) > 0.12:
            self.wh_path_m += math.hypot(p.x - self.prev_wh_xy[0], p.y - self.prev_wh_xy[1])
        self.prev_wh_xy = (p.x, p.y)

    def _cb_imu(self, msg: Imu):
        self.counts['imu'] += 1
        a = msg.linear_acceleration
        self.imu_g_samples.append(math.sqrt(a.x**2 + a.y**2 + a.z**2))
        self.gyro_z_samples.append(abs(msg.angular_velocity.z))

    def _cb_gnss(self, msg: NavSatFix):
        self.counts['gnss'] += 1

    def _cb_lidar(self, msg: PointCloud2):
        self.counts['lidar'] += 1
        self.lidar_pts = msg.width * msg.height

    def _cb_cam(self, msg: Image):
        self.counts['camera'] += 1
        self.cam_res = f"{msg.width}x{msg.height} ({msg.encoding})"

    def _cb_radar(self, msg: PointCloud2):
        self.counts['radar'] += 1
        self.radar_pts = msg.width * msg.height
        if msg.data and msg.point_step == 20:
            vels = [pt[3] for pt in struct.iter_unpack('<fffff', msg.data)]
            if vels:
                self.radar_v_min = min(self.radar_v_min, min(vels))
                self.radar_v_max = max(self.radar_v_max, max(vels))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=8.0, help='Delka mereni v sekundach')
    args = parser.parse_args()

    rclpy.init()
    node = PhysicsAndSensorsVerifier()
    print(f"Merim fyzikalni parametry a senzory v pohybu po dobu {args.duration:.1f} s...")
    t0 = time.time()
    while time.time() - t0 < args.duration:
        rclpy.spin_once(node, timeout_sec=0.05)

    max_v = max(node.v_samples) if node.v_samples else 0.0
    mean_v = (sum(node.v_samples) / len(node.v_samples)) if node.v_samples else 0.0
    max_w = max(node.w_samples) if node.w_samples else 0.0
    mode_str = "V POHYBU" if max_v > 0.10 or max_w > 0.08 else "V KLIDU (spust mission_controller nebo teleop!)"

    print(f"\n============= REPORT FYZIKY A SENZORU ({mode_str}) =============")
    for k, cnt in node.counts.items():
        hz = cnt / args.duration
        status = "OK" if cnt > 0 else "CHYBI DATA!"
        print(f"  {k:<12}: {cnt:>4} zprav ({hz:>5.1f} Hz)  [{status}]")

    print("\n--- Kinematika a prokluz podvozku ---")
    print(f"  Rychlost vozidla (prumer / max)  : {mean_v:.2f} / {max_v:.2f} m/s (max otaceni: {max_w:.2f} rad/s)")
    print(f"  Ujeta draha Ground Truth (/odom) : {node.gt_path_m:.2f} m")
    print(f"  Ujeta draha Wheel Odom           : {node.wh_path_m:.2f} m")
    if node.gt_path_m > 0.2:
        slip_pct = abs(node.wh_path_m - node.gt_path_m) / node.gt_path_m * 100.0
        print(f"  Relativni prokluz pasu           : {slip_pct:.1f} % (realisticky rozsah: 2-20 %)")

    if node.roll_samples and node.pitch_samples:
        print(f"  Naklon podvozku Roll (min..max)  : {min(node.roll_samples):.2f}° .. {max(node.roll_samples):.2f}°")
        print(f"  Naklon podvozku Pitch (min..max) : {min(node.pitch_samples):.2f}° .. {max(node.pitch_samples):.2f}°")
    if node.z_samples:
        print(f"  Zmena nadmorske vysky Z v terenu  : {min(node.z_samples):.3f} m -> {max(node.z_samples):.3f} m")

    print("\n--- Odezva syntetickych senzoru ---")
    if node.imu_g_samples:
        g_min, g_max = min(node.imu_g_samples), max(node.imu_g_samples)
        g_mean = sum(node.imu_g_samples) / len(node.imu_g_samples)
        print(f"  IMU |a| (min / prumer / max)     : {g_min:.2f} / {g_mean:.2f} / {g_max:.2f} m/s^2 (bez narazu < 13.0)")
    print(f"  3D LiDAR (/lidar/points)         : {node.lidar_pts} bodu / sken")
    print(f"  RGB Kamera (/camera/image_raw)   : {node.cam_res}")
    print(f"  Radar (/radar/points)            : {node.radar_pts} odrazu | Doppler v_rad: [{node.radar_v_min:.2f}, {node.radar_v_max:.2f}] m/s")
    print("========================================================================\n")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
