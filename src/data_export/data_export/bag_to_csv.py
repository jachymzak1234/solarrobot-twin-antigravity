#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
from pathlib import Path
from datetime import datetime, timezone
import yaml
from pyproj import Transformer

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import NavSatStatus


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


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def gnss_status_to_mode(status_code: int) -> str:
    if status_code == NavSatStatus.STATUS_NO_FIX:
        return 'UNAVAILABLE'
    if status_code == NavSatStatus.STATUS_GBAS_FIX:
        return 'NORMAL'
    if status_code in (NavSatStatus.STATUS_SBAS_FIX, NavSatStatus.STATUS_FIX):
        return 'DEGRADED'
    return f'UNKNOWN_{status_code}'


def parse_machine_state(raw: str):
    parsed = {'state': '', 'target_id': '', 'progress': '', 'fault': ''}
    for part in raw.split(';'):
        if '=' in part:
            k, v = part.split('=', 1)
            k = k.strip()
            if k in parsed:
                parsed[k] = v.strip()
    return parsed


def load_yaml(path: str) -> dict:
    if os.path.exists(path):
        with open(path, 'r', encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    return {}


def export_bag(bag_uri: str, out_dir: str, base_dir: str):
    os.makedirs(out_dir, exist_ok=True)

    targets_cfg = load_yaml(os.path.join(base_dir, 'config', 'drilling_targets.yaml'))
    seed_cfg = load_yaml(os.path.join(base_dir, 'config', 'scenario_seeds.yaml'))

    origin_e = float(targets_cfg.get('origin_easting', 609000.0))
    origin_n = float(targets_cfg.get('origin_northing', 5426999.99))
    origin_h = float(targets_cfg.get('origin_elevation_msl', 193.825))
    crs_name = str(targets_cfg.get('crs', 'ETRS89 / TM33N (EPSG:3045)'))
    site_name = str(targets_cfg.get('site_name', 'worksite'))

    to_etrs = Transformer.from_crs('EPSG:4326', 'EPSG:3045', always_xy=True)

    storage_options = rosbag2_py.StorageOptions(uri=bag_uri, storage_id='')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr',
    )
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_classes = {}
    for topic, t_type in topic_types.items():
        try:
            msg_classes[topic] = get_message(t_type)
        except Exception:
            pass

    files = {
        'odom': open(os.path.join(out_dir, 'ground_truth_odom.csv'), 'w', newline='', encoding='utf-8'),
        'wheel_odom': open(os.path.join(out_dir, 'wheel_odom.csv'), 'w', newline='', encoding='utf-8'),
        'est_odom': open(os.path.join(out_dir, 'estimated_odom.csv'), 'w', newline='', encoding='utf-8'),
        'gnss': open(os.path.join(out_dir, 'synthetic_gnss.csv'), 'w', newline='', encoding='utf-8'),
        'gnss_aux': open(os.path.join(out_dir, 'synthetic_gnss_aux.csv'), 'w', newline='', encoding='utf-8'),
        'imu': open(os.path.join(out_dir, 'synthetic_imu.csv'), 'w', newline='', encoding='utf-8'),
        'state': open(os.path.join(out_dir, 'machine_states.csv'), 'w', newline='', encoding='utf-8'),
    }
    writers = {k: csv.writer(f) for k, f in files.items()}

    writers['odom'].writerow([
        'timestamp_sec', 'bag_time_sec', 'frame_id', 'child_frame_id',
        'x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad',
        'vx_mps', 'vy_mps', 'vz_mps', 'wx_radps', 'wy_radps', 'wz_radps'
    ])
    writers['wheel_odom'].writerow([
        'timestamp_sec', 'bag_time_sec', 'frame_id', 'child_frame_id',
        'x_m', 'y_m', 'z_m', 'yaw_rad', 'vx_mps', 'wz_radps'
    ])
    writers['est_odom'].writerow([
        'timestamp_sec', 'bag_time_sec', 'frame_id', 'child_frame_id',
        'x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad',
        'vx_mps', 'wz_radps', 'cov_xx_m2', 'cov_yy_m2', 'cov_yaw_rad2'
    ])
    writers['gnss'].writerow([
        'timestamp_sec', 'bag_time_sec', 'frame_id', 'status_code', 'gnss_mode',
        'latitude_deg', 'longitude_deg', 'altitude_msl_m',
        'local_easting_x_m', 'local_northing_y_m', 'local_z_m',
        'cov_xx_m2', 'cov_yy_m2', 'cov_zz_m2'
    ])
    writers['gnss_aux'].writerow([
        'timestamp_sec', 'bag_time_sec', 'frame_id', 'status_code', 'gnss_mode',
        'latitude_deg', 'longitude_deg', 'altitude_msl_m',
        'local_easting_x_m', 'local_northing_y_m', 'local_z_m',
        'cov_xx_m2', 'cov_yy_m2', 'cov_zz_m2'
    ])
    writers['imu'].writerow([
        'timestamp_sec', 'bag_time_sec', 'frame_id',
        'ax_mps2', 'ay_mps2', 'az_mps2', 'accel_norm_mps2',
        'wx_radps', 'wy_radps', 'wz_radps', 'qx', 'qy', 'qz', 'qw'
    ])
    writers['state'].writerow([
        'bag_time_sec', 'state', 'target_id', 'progress', 'fault_flag', 'raw_msg'
    ])

    counts = {k: 0 for k in files}
    t_min, t_max = None, None

    while reader.has_next():
        topic, raw_data, bag_t_ns = reader.read_next()
        bag_t_sec = bag_t_ns * 1e-9
        if t_min is None or bag_t_sec < t_min:
            t_min = bag_t_sec
        if t_max is None or bag_t_sec > t_max:
            t_max = bag_t_sec

        cls = msg_classes.get(topic)
        if cls is None:
            continue
        msg = deserialize_message(raw_data, cls)

        if topic == '/odom':
            t_sec = stamp_to_sec(msg.header.stamp)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            tw = msg.twist.twist
            r, pi, y = euler_from_quat(q.x, q.y, q.z, q.w)
            writers['odom'].writerow([
                f'{t_sec:.6f}', f'{bag_t_sec:.6f}', msg.header.frame_id, msg.child_frame_id,
                f'{p.x:.5f}', f'{p.y:.5f}', f'{p.z:.5f}',
                f'{r:.6f}', f'{pi:.6f}', f'{y:.6f}',
                f'{tw.linear.x:.5f}', f'{tw.linear.y:.5f}', f'{tw.linear.z:.5f}',
                f'{tw.angular.x:.5f}', f'{tw.angular.y:.5f}', f'{tw.angular.z:.5f}'
            ])
            counts['odom'] += 1

        elif topic == '/wheel_odom':
            t_sec = stamp_to_sec(msg.header.stamp)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            tw = msg.twist.twist
            _, _, y = euler_from_quat(q.x, q.y, q.z, q.w)
            writers['wheel_odom'].writerow([
                f'{t_sec:.6f}', f'{bag_t_sec:.6f}', msg.header.frame_id, msg.child_frame_id,
                f'{p.x:.5f}', f'{p.y:.5f}', f'{p.z:.5f}', f'{y:.6f}',
                f'{tw.linear.x:.5f}', f'{tw.angular.z:.5f}'
            ])
            counts['wheel_odom'] += 1

        elif topic == '/estimated/odom':
            t_sec = stamp_to_sec(msg.header.stamp)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            tw = msg.twist.twist
            r, pi, y = euler_from_quat(q.x, q.y, q.z, q.w)
            cov = list(msg.pose.covariance) if len(msg.pose.covariance) >= 36 else [0.0] * 36
            writers['est_odom'].writerow([
                f'{t_sec:.6f}', f'{bag_t_sec:.6f}', msg.header.frame_id, msg.child_frame_id,
                f'{p.x:.5f}', f'{p.y:.5f}', f'{p.z:.5f}',
                f'{r:.6f}', f'{pi:.6f}', f'{y:.6f}',
                f'{tw.linear.x:.5f}', f'{tw.angular.z:.5f}',
                f'{cov[0]:.6f}', f'{cov[7]:.6f}', f'{cov[35]:.6f}'
            ])
            counts['est_odom'] += 1

        elif topic in ('/gnss/fix', '/gnss/aux/fix'):
            key = 'gnss' if topic == '/gnss/fix' else 'gnss_aux'
            t_sec = stamp_to_sec(msg.header.stamp)
            mode = gnss_status_to_mode(msg.status.status)
            if mode == 'UNAVAILABLE' or not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
                writers[key].writerow([
                    f'{t_sec:.6f}', f'{bag_t_sec:.6f}', msg.header.frame_id, msg.status.status, mode,
                    '', '', '', '', '', '', '', '', ''
                ])
            else:
                e_m, n_m = to_etrs.transform(msg.longitude, msg.latitude)
                lx = e_m - origin_e
                ly = n_m - origin_n
                lz = msg.altitude - origin_h
                cov = list(msg.position_covariance) if len(msg.position_covariance) >= 9 else [0.0] * 9
                writers[key].writerow([
                    f'{t_sec:.6f}', f'{bag_t_sec:.6f}', msg.header.frame_id, msg.status.status, mode,
                    f'{msg.latitude:.9f}', f'{msg.longitude:.9f}', f'{msg.altitude:.4f}',
                    f'{lx:.5f}', f'{ly:.5f}', f'{lz:.4f}',
                    f'{cov[0]:.6f}', f'{cov[4]:.6f}', f'{cov[8]:.6f}'
                ])
            counts[key] += 1

        elif topic == '/imu/data':
            t_sec = stamp_to_sec(msg.header.stamp)
            a = msg.linear_acceleration
            w = msg.angular_velocity
            q = msg.orientation
            anorm = math.sqrt(a.x**2 + a.y**2 + a.z**2)
            writers['imu'].writerow([
                f'{t_sec:.6f}', f'{bag_t_sec:.6f}', msg.header.frame_id,
                f'{a.x:.5f}', f'{a.y:.5f}', f'{a.z:.5f}', f'{anorm:.5f}',
                f'{w.x:.5f}', f'{w.y:.5f}', f'{w.z:.5f}',
                f'{q.x:.6f}', f'{q.y:.6f}', f'{q.z:.6f}', f'{q.w:.6f}'
            ])
            counts['imu'] += 1

        elif topic == '/machine_state':
            st = parse_machine_state(msg.data)
            writers['state'].writerow([
                f'{bag_t_sec:.6f}', st['state'], st['target_id'], st['progress'], st['fault'], msg.data
            ])
            counts['state'] += 1

    for f in files.values():
        f.close()

    duration_sec = (t_max - t_min) if (t_min is not None and t_max is not None) else 0.0
    metadata = {
        'exported_at_utc': datetime.now(timezone.utc).isoformat(),
        'source_bag': os.path.abspath(bag_uri),
        'site_name': site_name,
        'duration_sec': round(duration_sec, 3),
        'coordinate_reference_system': crs_name,
        'local_origin_etrs89_tm33n': {
            'origin_easting_m': origin_e,
            'origin_northing_m': origin_n,
            'origin_elevation_msl_m': origin_h,
        },
        'scenario_seed': (seed_cfg.get('reproducibility', {}) or {}).get('master_seed', seed_cfg.get('default_seed', 42)),
        'exported_row_counts': counts,
        'units_and_schema': {
            'ground_truth_odom.csv': 'Position [m] in odom/map, orientation [rad], linear velocity [m/s], angular velocity [rad/s]',
            'wheel_odom.csv': 'Unfiltered skid-steer wheel odometry position [m], yaw [rad], velocity [m/s]',
            'synthetic_gnss.csv': 'Geodetic WGS84 [deg, m MSL] + projected local metric offset [m] in EPSG:3045',
            'synthetic_imu.csv': 'Linear acceleration [m/s^2], angular velocity [rad/s], orientation quaternion [-]',
            'machine_states.csv': 'Discrete state machine transitions and heartbeat (10 Hz + on change)',
        },
    }
    meta_path = os.path.join(out_dir, 'export_metadata.json')
    with open(meta_path, 'w', encoding='utf-8') as f:
        json.dump(metadata, f, indent=2)

    print(f"[DATA_EXPORT] Export dokonceny do: {out_dir}")
    print(f"[DATA_EXPORT] Delka zaznamu: {duration_sec:.1f} s | Pocty radku: {counts}")


def main():
    parser = argparse.ArgumentParser(description='Export rosbag2 recording to standardized CSV + metadata JSON')
    parser.add_argument('--bag', required=True, help='Path to rosbag2 directory')
    parser.add_argument('--out', default='', help='Output directory for CSV files (default: <bag>/csv_export)')
    default_repo = os.environ.get('SOLARROBOT_REPO_DIR', str(Path(__file__).resolve().parents[3]))
    parser.add_argument('--repo', default=default_repo, help='Project repository root')
    args = parser.parse_args()

    out_dir = args.out if args.out else os.path.join(args.bag, 'csv_export')
    export_bag(args.bag, out_dir, args.repo)


if __name__ == '__main__':
    main()
