#!/usr/bin/env python3
import argparse
import csv
import glob
import json
import math
import os
from typing import Dict, List, Optional, Tuple

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def read_bag(bag_path: str) -> Dict[str, List[Tuple[float, object]]]:
    storage_id = 'mcap'
    meta_path = os.path.join(bag_path, 'metadata.yaml')
    if os.path.exists(meta_path):
        with open(meta_path, 'r') as f:
            text = f.read()
        if 'storage_identifier: sqlite3' in text:
            storage_id = 'sqlite3'

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr',
    )
    reader.open(storage_options, converter_options)

    type_map = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    target_topics = {'/ground_truth/odom', '/odom', '/cmd_vel', '/bumper', '/imu'}
    data: Dict[str, List[Tuple[float, object]]] = {k: [] for k in target_topics}

    while reader.has_next():
        topic, raw, _rec_t = reader.read_next()
        if topic not in target_topics:
            continue
        msg = deserialize_message(raw, type_map[topic])
        if hasattr(msg, 'header'):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        else:
            t = _rec_t * 1e-9
        data[topic].append((t, msg))

    return data


def count_contact_events(bumper_msgs: List[Tuple[float, object]],
                         debounce_s: float = 0.30) -> int:
    events = 0
    in_event = False
    last_contact_t = -1e9
    for t, msg in bumper_msgs:
        has_contact = len(msg.contacts) > 0
        if has_contact:
            if not in_event:
                events += 1
                in_event = True
            last_contact_t = t
        else:
            if in_event and (t - last_contact_t) >= debounce_s:
                in_event = False
    return events


def longest_still_interval(gt_samples: List[Tuple[float, float, float, float, float, float]],
                           t_lo: float, t_hi: float,
                           speed_thresh: float = 0.01,
                           yaw_rate_thresh: float = 0.05) -> float:
    max_dur = 0.0
    run_start: Optional[float] = None
    last_t: Optional[float] = None
    for t, _x, _y, _yaw, speed, wz in gt_samples:
        if t < t_lo or t > t_hi:
            continue
        if speed < speed_thresh and abs(wz) < yaw_rate_thresh:
            if run_start is None:
                run_start = t
            last_t = t
            max_dur = max(max_dur, last_t - run_start)
        else:
            run_start = None
    return max_dur


def nearest_sample(samples, target_t: float):
    return min(samples, key=lambda s: abs(s[0] - target_t))


def evaluate_trial(bag_path: str, world_json_path: str) -> Dict[str, object]:
    with open(world_json_path, 'r') as f:
        meta = json.load(f)

    heading_a = math.radians(meta['heading_A_deg_enu'])
    heading_b = math.radians(meta['heading_B_deg_enu'])
    ua = (math.cos(heading_a), math.sin(heading_a))
    ub = (math.cos(heading_b), math.sin(heading_b))

    bag = read_bag(bag_path)
    gt_msgs = bag['/ground_truth/odom']
    odom_msgs = bag['/odom']
    cmd_msgs = bag['/cmd_vel']
    bumper_msgs = bag['/bumper']

    if not gt_msgs or not odom_msgs or not cmd_msgs:
        raise RuntimeError(f'Missing required topics in {bag_path}')

    gt = []
    for i, (t, m) in enumerate(gt_msgs):
        p = m.pose.pose.position
        yaw = yaw_from_quat(m.pose.pose.orientation)
        vx = m.twist.twist.linear.x
        vy = m.twist.twist.linear.y
        wz = m.twist.twist.angular.z
        spd = math.hypot(vx, vy)
        # Fallback if twist is zeroed by plugin: finite difference speed
        if i > 0 and spd == 0.0:
            dt = t - gt_msgs[i - 1][0]
            if dt > 1e-4:
                p0 = gt_msgs[i - 1][1].pose.pose.position
                spd = math.hypot(p.x - p0.x, p.y - p0.y) / dt
        gt.append((t, p.x, p.y, yaw, spd, wz))

    cmds = [(t, m.linear.x, m.angular.z) for t, m in cmd_msgs]

    leg_time = float(meta.get('leg_time', 10.0))
    t_a_start = next((t for t, v, _w in cmds if v > 0.01), None)
    t_a_end = t_a_start + leg_time if t_a_start is not None else None
    t_b_start = (
        next((t for t, v, _w in cmds if t > t_a_end + 0.5 and v > 0.01), None)
        if t_a_end is not None else None
    )
    t_b_end = t_b_start + leg_time if t_b_start is not None else None

    collisions = count_contact_events(bumper_msgs)

    t_gt_end = gt[-1][0]
    mid_still = (
        longest_still_interval(gt, t_a_end, t_b_start)
        if (t_a_end is not None and t_b_start is not None) else 0.0
    )
    end_still = (
        longest_still_interval(gt, t_b_end, t_gt_end)
        if t_b_end is not None else 0.0
    )

    legs_completed = (
        t_a_start is not None
        and t_b_start is not None
        and t_gt_end >= t_b_end - 0.05
    )
    stops_held = (mid_still >= 2.0) and (end_still >= 1.9)
    run_success = int(collisions == 0 and legs_completed and stops_held)

    errs_a_deg = [
        math.degrees(wrap_angle(yaw - heading_a))
        for t, _x, _y, yaw, _spd, _wz in gt
        if t_a_start is not None and t_a_start <= t <= t_a_end
    ]
    errs_b_deg = [
        math.degrees(wrap_angle(yaw - heading_b))
        for t, _x, _y, yaw, _spd, _wz in gt
        if t_b_start is not None and t_b_start <= t <= t_b_end
    ]
    all_errs = errs_a_deg + errs_b_deg
    heading_rms_deg = float(np.sqrt(np.mean(np.square(all_errs)))) if all_errs else float('nan')
    heading_rms_a = float(np.sqrt(np.mean(np.square(errs_a_deg)))) if errs_a_deg else float('nan')
    heading_rms_b = float(np.sqrt(np.mean(np.square(errs_b_deg)))) if errs_b_deg else float('nan')

    if legs_completed:
        sa0 = nearest_sample(gt, t_a_start)
        sa1 = nearest_sample(gt, t_a_end)
        prog_a = (sa1[1] - sa0[1]) * ua[0] + (sa1[2] - sa0[2]) * ua[1]
        sb0 = nearest_sample(gt, t_b_start)
        sb1 = nearest_sample(gt, t_b_end)
        prog_b = (sb1[1] - sb0[1]) * ub[0] + (sb1[2] - sb0[2]) * ub[1]
        progress_m = 0.5 * (prog_a + prog_b)
    else:
        prog_a = prog_b = progress_m = float('nan')

    gt0 = gt[0]
    odom0_msg = odom_msgs[0][1]
    odom_end_msg = odom_msgs[-1][1]
    yaw0_gt = gt0[3]
    yaw0_od = yaw_from_quat(odom0_msg.pose.pose.orientation)
    d_yaw0 = wrap_angle(yaw0_gt - yaw0_od)
    dx_od = odom_end_msg.pose.pose.position.x - odom0_msg.pose.pose.position.x
    dy_od = odom_end_msg.pose.pose.position.y - odom0_msg.pose.pose.position.y

    x_od_world = gt0[1] + math.cos(d_yaw0) * dx_od - math.sin(d_yaw0) * dy_od
    y_od_world = gt0[2] + math.sin(d_yaw0) * dx_od + math.cos(d_yaw0) * dy_od
    gt_end = gt[-1]
    odom_error_m = math.hypot(x_od_world - gt_end[1], y_od_world - gt_end[2])
    yaw_od_world = wrap_angle(d_yaw0 + yaw_from_quat(odom_end_msg.pose.pose.orientation))
    odom_yaw_err_deg = math.degrees(wrap_angle(yaw_od_world - gt_end[3]))

    return {
        'run_success': run_success,
        'collisions': collisions,
        'heading_rms_deg': heading_rms_deg,
        'progress_m': progress_m,
        'odom_error_m': odom_error_m,
        'heading_rms_A_deg': heading_rms_a,
        'heading_rms_B_deg': heading_rms_b,
        'progress_A_m': prog_a,
        'progress_B_m': prog_b,
        'mid_stop_still_s': mid_still,
        'end_stop_still_s': end_still,
        'odom_yaw_err_deg': odom_yaw_err_deg,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bag', help='Evaluate a single bag directory')
    ap.add_argument('--world-json', help='World .json sidecar for --bag')
    ap.add_argument('--bags-dir', help='Directory containing <mech>_s<seed> bags')
    ap.add_argument('--worlds-dir', default=os.path.expanduser('~/mkem_ws/worlds'))
    ap.add_argument('--group', type=int, default=4)
    ap.add_argument('--out-csv', help='Output CSV path for batch evaluation')
    args = ap.parse_args()

    if args.bag:
        if not args.world_json:
            ap.error('--world-json is required with --bag')
        res = evaluate_trial(args.bag, args.world_json)
        print(json.dumps(res, indent=2))
        return

    if not args.bags_dir:
        ap.error('Specify either --bag or --bags-dir')

    rows = []
    for bag_path in sorted(glob.glob(os.path.join(args.bags_dir, '*_s*'))):
        if not os.path.isdir(bag_path):
            continue
        base = os.path.basename(bag_path)
        mech, seed_str = base.rsplit('_s', 1)
        seed = int(seed_str)
        wjson = os.path.join(args.worlds_dir, f'task_g{args.group}_s{seed}.json')
        res = evaluate_trial(bag_path, wjson)
        rows.append({'mechanism': mech, 'seed': seed, **res})

    mech_order = {'priority': 0, 'action_selection': 1, 'voting': 2}
    rows.sort(key=lambda r: (mech_order.get(r['mechanism'], 99), r['seed']))

    fieldnames = [
        'mechanism', 'seed', 'run_success', 'collisions',
        'heading_rms_deg', 'progress_m', 'odom_error_m',
        'heading_rms_A_deg', 'heading_rms_B_deg',
        'progress_A_m', 'progress_B_m',
        'mid_stop_still_s', 'end_stop_still_s', 'odom_yaw_err_deg',
    ]
    if args.out_csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.out_csv)), exist_ok=True)
        with open(args.out_csv, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        print(f'Wrote {len(rows)} rows to {args.out_csv}')

    mechs = sorted({r['mechanism'] for r in rows})
    for m in mechs:
        sub = [r for r in rows if r['mechanism'] == m]
        print(f'\n=== {m} (n={len(sub)}) ===')
        for k in ('run_success', 'collisions', 'heading_rms_deg', 'progress_m', 'odom_error_m'):
            vals = np.array([r[k] for r in sub], dtype=float)
            print(f'  {k:18s}: {vals.mean():.4f} +/- {vals.std(ddof=1) if len(vals) > 1 else 0.0:.4f}')


if __name__ == '__main__':
    main()
