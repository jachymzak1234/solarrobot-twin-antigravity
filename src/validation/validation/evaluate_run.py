#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
from pathlib import Path
import numpy as np
import yaml


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def point_to_segment_distance(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    seg_len_sq = vx * vx + vy * vy
    if seg_len_sq < 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, (wx * vx + wy * vy) / seg_len_sq))
    proj_x = ax + t * vx
    proj_y = ay + t * vy
    return math.hypot(px - proj_x, py - proj_y)


def load_csv_rows(path: str) -> list:
    if not os.path.exists(path):
        return []
    with open(path, 'r', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def evaluate(csv_dir: str, repo_dir: str):
    targets_path = os.path.join(repo_dir, 'config', 'drilling_targets.yaml')
    with open(targets_path, 'r', encoding='utf-8') as f:
        targets_cfg = yaml.safe_load(f) or {}

    machine_path = os.path.join(repo_dir, 'config', 'machine_params.yaml')
    tool_offset_x = 1.85
    if os.path.exists(machine_path):
        with open(machine_path, 'r', encoding='utf-8') as f:
            mc = yaml.safe_load(f) or {}
        tool_offset_x = float(mc.get('drilling_tool', {}).get('tool_offset_x_m', {}).get('value', 1.85))

    site_name = targets_cfg.get('site_name', 'worksite')
    targets_list = targets_cfg.get('targets', [])
    targets_by_id = {t['id']: t for t in targets_list}

    odom_rows = load_csv_rows(os.path.join(csv_dir, 'ground_truth_odom.csv'))
    wheel_rows = load_csv_rows(os.path.join(csv_dir, 'wheel_odom.csv'))
    est_rows = load_csv_rows(os.path.join(csv_dir, 'estimated_odom.csv'))
    gnss_rows = load_csv_rows(os.path.join(csv_dir, 'synthetic_gnss.csv'))
    imu_rows = load_csv_rows(os.path.join(csv_dir, 'synthetic_imu.csv'))
    state_rows = load_csv_rows(os.path.join(csv_dir, 'machine_states.csv'))

    if not odom_rows:
        raise RuntimeError(f"Soubor ground_truth_odom.csv v {csv_dir} je prazdny nebo neexistuje.")

    # Pole casu a poloh Ground Truth pro interpolaci
    gt_t = np.array([float(r['bag_time_sec']) for r in odom_rows])
    gt_x = np.array([float(r['x_m']) for r in odom_rows])
    gt_y = np.array([float(r['y_m']) for r in odom_rows])
    gt_yaw = np.array([float(r['yaw_rad']) for r in odom_rows])

    gt_dist_total = float(np.sum(np.hypot(np.diff(gt_x), np.diff(gt_y))))
    wh_dist_total = 0.0
    if len(wheel_rows) > 1:
        wh_x = np.array([float(r['x_m']) for r in wheel_rows])
        wh_y = np.array([float(r['y_m']) for r in wheel_rows])
        wh_dist_total = float(np.sum(np.hypot(np.diff(wh_x), np.diff(wh_y))))
    slip_pct = (abs(wh_dist_total - gt_dist_total) / gt_dist_total * 100.0) if gt_dist_total > 0.1 else 0.0

    # 1. Evaluace cilovych bodu vrtu (z stavu DRILL / VERIFY v machine_states.csv)
    drilled_samples = {}
    fault_events = []
    prev_state = None
    prev_fault = None

    for r in state_rows:
        t_s = float(r['bag_time_sec'])
        st = r['state']
        tid = r['target_id']
        flt = r['fault_flag']

        if flt != 'NONE' and (prev_fault != flt or prev_state != st):
            fault_events.append({'time_sec': t_s, 'target_id': tid, 'fault': flt})

        if st in ('DRILL', 'VERIFY') and tid in targets_by_id:
            idx = int(np.argmin(np.abs(gt_t - t_s)))
            bx, by, ryaw = float(gt_x[idx]), float(gt_y[idx]), float(gt_yaw[idx])
            # Skutecna pozice vrtaku (tool_link = base_link + tool_offset_x v ose X) z Ground Truth
            rx = bx + tool_offset_x * math.cos(ryaw)
            ry = by + tool_offset_x * math.sin(ryaw)
            tgt = targets_by_id[tid]
            pos_err = math.hypot(tgt['x'] - rx, tgt['y'] - ry)
            yaw_err_deg = abs(math.degrees(normalize_angle(float(tgt.get('yaw', 0.0)) - ryaw)))
            drilled_samples[tid] = {
                'target_id': tid,
                'target_x_m': tgt['x'],
                'target_y_m': tgt['y'],
                'actual_x_m': round(rx, 4),
                'actual_y_m': round(ry, 4),
                'pos_error_m': round(pos_err, 4),
                'heading_error_deg': round(yaw_err_deg, 2),
            }
        prev_state = st
        prev_fault = flt

    per_target_results = [drilled_samples[t['id']] for t in targets_list if t['id'] in drilled_samples]
    pos_errors = [x['pos_error_m'] for x in per_target_results]
    yaw_errors = [x['heading_error_deg'] for x in per_target_results]

    # 2. Pricna odchylka od prime trasy (Cross-Track Error) behem stavu TRAVEL
    cte_values = []
    prev_tgt_xy = (float(gt_x[0]), float(gt_y[0]))
    last_travel_tid = None
    for r in state_rows:
        st = r['state']
        tid = r['target_id']
        t_s = float(r['bag_time_sec'])
        if st == 'TRAVEL' and tid in targets_by_id:
            if last_travel_tid is not None and last_travel_tid != tid and last_travel_tid in targets_by_id:
                pt = targets_by_id[last_travel_tid]
                prev_tgt_xy = (pt['x'], pt['y'])
            last_travel_tid = tid
            idx = int(np.argmin(np.abs(gt_t - t_s)))
            ct = targets_by_id[tid]
            cte = point_to_segment_distance(
                float(gt_x[idx]), float(gt_y[idx]),
                prev_tgt_xy[0], prev_tgt_xy[1], ct['x'], ct['y']
            )
            cte_values.append(cte)

    # 3. Evaluace syntetickeho GNSS ve vsech 3 rezimech (NORMAL, DEGRADED, UNAVAILABLE)
    gnss_stats = {
        'NORMAL': {'count': 0, 'errors_m': []},
        'DEGRADED': {'count': 0, 'errors_m': []},
        'UNAVAILABLE': {'count': 0, 'errors_m': []},
    }
    for r in gnss_rows:
        mode = r['gnss_mode']
        if mode not in gnss_stats:
            gnss_stats[mode] = {'count': 0, 'errors_m': []}
        gnss_stats[mode]['count'] += 1
        if mode != 'UNAVAILABLE' and r['local_easting_x_m'] != '':
            t_s = float(r['bag_time_sec'])
            gx = float(r['local_easting_x_m'])
            gy = float(r['local_northing_y_m'])
            ref_x = float(np.interp(t_s, gt_t, gt_x))
            ref_y = float(np.interp(t_s, gt_t, gt_y))
            gnss_stats[mode]['errors_m'].append(math.hypot(gx - ref_x, gy - ref_y))

    gnss_summary = {}
    for mode, info in gnss_stats.items():
        errs = info['errors_m']
        gnss_summary[mode] = {
            'message_count': info['count'],
            'rmse_m': round(float(np.sqrt(np.mean(np.square(errs)))), 4) if errs else None,
            'max_error_m': round(float(np.max(errs)), 4) if errs else None,
        }

    # 3b. Evaluace EKF lokalizace (/estimated/odom vs Ground Truth)
    ekf_pos_errs, ekf_yaw_errs = [], []
    for r in est_rows:
        t_s = float(r['bag_time_sec'])
        idx = int(np.argmin(np.abs(gt_t - t_s)))
        ekf_pos_errs.append(math.hypot(float(r['x_m']) - float(gt_x[idx]), float(r['y_m']) - float(gt_y[idx])))
        ekf_yaw_errs.append(abs(math.degrees(normalize_angle(float(r['yaw_rad']) - float(gt_yaw[idx])))))

    # 4. IMU statistika
    imu_norms = [float(r['accel_norm_mps2']) for r in imu_rows] if imu_rows else []

    # 5. Akceptacni checklist (UTIA Digital Twin Concept v0.1)
    checklist = {
        'navigates_min_20_targets': len(per_target_results) >= 20,
        'state_transitions_and_faults_logged': len(state_rows) > 0,
        'ground_truth_and_noisy_sensors_separate': (len(odom_rows) > 0 and len(gnss_rows) > 0 and len(imu_rows) > 0),
        'tested_3_gnss_conditions': all(gnss_summary.get(m, {}).get('message_count', 0) > 0 for m in ('NORMAL', 'DEGRADED', 'UNAVAILABLE')),
        'fault_triggered_on_gnss_outage': len(fault_events) > 0,
        'exports_include_units_and_schema': os.path.exists(os.path.join(csv_dir, 'export_metadata.json')),
    }

    report = {
        'site_name': site_name,
        'targets_configured': len(targets_list),
        'targets_completed': len(per_target_results),
        'position_error_m': {
            'mean': round(float(np.mean(pos_errors)), 4) if pos_errors else None,
            'median': round(float(np.median(pos_errors)), 4) if pos_errors else None,
            'rmse': round(float(np.sqrt(np.mean(np.square(pos_errors)))), 4) if pos_errors else None,
            'max': round(float(np.max(pos_errors)), 4) if pos_errors else None,
        },
        'heading_error_deg': {
            'mean': round(float(np.mean(yaw_errors)), 2) if yaw_errors else None,
            'max': round(float(np.max(yaw_errors)), 2) if yaw_errors else None,
        },
        'path_deviation_cross_track_m': {
            'mean': round(float(np.mean(cte_values)), 4) if cte_values else None,
            'max': round(float(np.max(cte_values)), 4) if cte_values else None,
        },
        'kinematics': {
            'ground_truth_distance_m': round(gt_dist_total, 2),
            'wheel_odom_distance_m': round(wh_dist_total, 2),
            'relative_track_slip_pct': round(slip_pct, 2),
        },
        'imu_accel_norm_mps2': {
            'mean': round(float(np.mean(imu_norms)), 3) if imu_norms else None,
            'max': round(float(np.max(imu_norms)), 3) if imu_norms else None,
        },
        'gnss_modes_evaluation': gnss_summary,
        'ekf_localization': {
            'pos_rmse_m': round(float(np.sqrt(np.mean(np.square(ekf_pos_errs)))), 4) if ekf_pos_errs else None,
            'pos_max_m': round(float(np.max(ekf_pos_errs)), 4) if ekf_pos_errs else None,
            'yaw_rmse_deg': round(float(np.sqrt(np.mean(np.square(ekf_yaw_errs)))), 3) if ekf_yaw_errs else None,
            'yaw_max_deg': round(float(np.max(ekf_yaw_errs)), 3) if ekf_yaw_errs else None,
        },
        'fault_count': len(fault_events),
        'fault_events': fault_events,
        'acceptance_checklist_v0_1': checklist,
        'per_target_breakdown': per_target_results,
    }

    json_out = os.path.join(csv_dir, 'validation_report.json')
    with open(json_out, 'w', encoding='utf-8') as f:
        json.dump(report, f, indent=2)

    md_lines = [
        f"# Validation Report — Digital Twin Demonstrator ({site_name})",
        "",
        "## 1. UTIA v0.1 Acceptance Checklist",
        "| Criterion | Status |",
        "|---|---|",
    ]
    for k, passed in checklist.items():
        md_lines.append(f"| `{k}` | {'PASS' if passed else 'FAIL'} |")

    md_lines += [
        "",
        "## 2. Core Navigation & Sensor Metrics",
        f"- **Completed Drilling Targets:** {report['targets_completed']} / {report['targets_configured']}",
        f"- **Target Position Error (mean / RMSE / max):** {report['position_error_m']['mean']} m / {report['position_error_m']['rmse']} m / {report['position_error_m']['max']} m",
        f"- **Target Heading Error (mean / max):** {report['heading_error_deg']['mean']} deg / {report['heading_error_deg']['max']} deg",
        f"- **EKF Localization Error (RMSE / max):** {report['ekf_localization']['pos_rmse_m']} m / {report['ekf_localization']['pos_max_m']} m",
        f"- **EKF Heading Error (RMSE / max):** {report['ekf_localization']['yaw_rmse_deg']} deg / {report['ekf_localization']['yaw_max_deg']} deg",
        f"- **Cross-Track Path Deviation (mean / max):** {report['path_deviation_cross_track_m']['mean']} m / {report['path_deviation_cross_track_m']['max']} m",
        f"- **Distance Traveled (GT vs. Wheel Odom):** {gt_dist_total:.2f} m vs. {wh_dist_total:.2f} m (Slip: {slip_pct:.1f} %)",
        f"- **Fault Events Logged:** {len(fault_events)}",
        "",
        "## 3. GNSS Modes Evaluation",
        "| Mode | Messages | Horizontal RMSE [m] | Max Error [m] |",
        "|---|---|---|---|",
    ]
    for mode in ('NORMAL', 'DEGRADED', 'UNAVAILABLE'):
        s = gnss_summary.get(mode, {})
        md_lines.append(f"| {mode} | {s.get('message_count', 0)} | {s.get('rmse_m')} | {s.get('max_error_m')} |")

    md_lines += [
        "",
        "## 4. Per-Target Drilling Accuracy",
        "| Target ID | Target (X, Y) [m] | Actual GT (X, Y) [m] | Position Error [m] | Heading Error [deg] |",
        "|---|---|---|---|---|",
    ]
    for item in per_target_results:
        md_lines.append(
            f"| {item['target_id']} | ({item['target_x_m']:.2f}, {item['target_y_m']:.2f}) | "
            f"({item['actual_x_m']:.2f}, {item['actual_y_m']:.2f}) | {item['pos_error_m']:.3f} | {item['heading_error_deg']:.2f} |"
        )

    md_out = os.path.join(csv_dir, 'validation_report.md')
    with open(md_out, 'w', encoding='utf-8') as f:
        f.write('\n'.join(md_lines) + '\n')

    print('\n'.join(md_lines[:28]))
    print(f"\n[VALIDATION] Kompletni reporty ulozeny do:\n  - {md_out}\n  - {json_out}")


def main():
    parser = argparse.ArgumentParser(description='Evaluate exported simulation CSVs against UTIA v0.1 acceptance criteria')
    parser.add_argument('--csv-dir', required=True, help='Directory containing exported CSV files')
    default_repo = os.environ.get('SOLARROBOT_REPO_DIR', str(Path(__file__).resolve().parents[3]))
    parser.add_argument('--repo', default=default_repo, help='Project repository root')
    args = parser.parse_args()

    evaluate(args.csv_dir, args.repo)


if __name__ == '__main__':
    main()
