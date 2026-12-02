#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np

from evaluate_bags import read_bag, wrap_angle, yaw_from_quat


MECH_STYLE = {
    'priority': {'label': 'Priority-based', 'color': '#1f77b4', 'ls': '-'},
    'action_selection': {'label': 'Action-selection', 'color': '#d62728', 'ls': '--'},
    'voting': {'label': 'Voting (DAMN)', 'color': '#2ca02c', 'ls': '-.'},
}


def unwrap_deg_around_180(yaw_rad: np.ndarray) -> np.ndarray:

    deg = np.degrees(yaw_rad)
    return np.where(deg < -90.0, deg + 360.0, deg)


def load_gt_traj(bag_path: str):
    bag = read_bag(bag_path)
    cmds = [(t, m.linear.x) for t, m in bag['/cmd_vel']]
    t_ref = next((t for t, v in cmds if v > 0.01), bag['/ground_truth/odom'][0][0])
    ts, xs, ys, yaws, vs = [], [], [], [], []
    for t, m in bag['/ground_truth/odom']:
        ts.append(t - t_ref)
        xs.append(m.pose.pose.position.x)
        ys.append(m.pose.pose.position.y)
        yaws.append(yaw_from_quat(m.pose.pose.orientation))
        vs.append(math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y))
    return np.array(ts), np.array(xs), np.array(ys), np.array(yaws), np.array(vs), t_ref, bag


def plot_trajectory_overlay(bags_dir: str, world_json: str, seed: int, out_path: str):
    with open(world_json, 'r') as f:
        meta = json.load(f)

    fig, ax = plt.subplots(figsize=(6.4, 5.4), dpi=300)

    sx, sy = meta['start']['x'], meta['start']['y']
    mx, my = meta['nominal_stop']['x'], meta['nominal_stop']['y']
    hb = math.radians(meta['heading_B_deg_enu'])
    leg = meta['nominal_speed'] * meta['leg_time']
    ex, ey = mx + leg * math.cos(hb), my + leg * math.sin(hb)
    ax.plot([sx, mx, ex], [sy, my, ey], ':', color='0.55', lw=1.3, label='Ideal path (2.0 m/leg)')

    for i, obs in enumerate(meta['obstacles']):
        c = Circle((obs['x'], obs['y']), meta['obstacle_radius'],
                   facecolor='#e67e22', edgecolor='#935116', alpha=0.85,
                   label='Obstacle ($r=0.08$ m)' if i == 0 else None, zorder=3)
        ax.add_patch(c)

    for mech in ('priority', 'action_selection', 'voting'):
        bag_path = os.path.join(bags_dir, f'{mech}_s{seed}')
        if not os.path.isdir(bag_path):
            continue
        _ts, xs, ys, _yaws, _vs, _t_ref, _bag = load_gt_traj(bag_path)
        st = MECH_STYLE[mech]
        ax.plot(xs, ys, color=st['color'], linestyle=st['ls'], lw=1.8,
                label=st['label'], zorder=4)
        ax.scatter([xs[-1]], [ys[-1]], color=st['color'], s=32, zorder=5)

    ax.scatter([sx], [sy], color='black', marker='*', s=120, label='Start', zorder=6)
    ax.set_xlabel('World East $x$ (m)')
    ax.set_ylabel('World North $y$ (m)')
    ax.set_title(f'Group 4 Trajectory Overlay (Seed {seed}: Leg A = West, Leg B = North)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, linestyle=':', alpha=0.5)
    ax.legend(loc='best', fontsize=8, framealpha=0.92)
    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_metrics_summary(csv_path: str, out_path: str):
    with open(csv_path, 'r') as f:
        rows = list(csv.DictReader(f))

    mechs = ['priority', 'action_selection', 'voting']
    colors = [MECH_STYLE[m]['color'] for m in mechs]

    # Scale odometry error to mm for clean display
    metrics = [
        ('run_success', 'Success Rate', 1.0, (0, 1.22), '{:.2f}'),
        ('collisions', 'Collisions / Run', 1.0, (0, 1.0), '{:.2f}'),
        ('heading_rms_deg', 'Heading RMS Err (deg)', 1.0, (0, 21.5), '{:.2f}'),
        ('progress_m', 'Leg Progress (m)', 1.0, (0, 2.35), '{:.3f}'),
        ('odom_error_m', 'Odometry Error (mm)', 1000.0, (0, 5.2), '{:.2f}'),
    ]

    fig, axes = plt.subplots(1, 5, figsize=(13.8, 3.3), dpi=300)
    for ax, (key, title, scale, ylim, fmt) in zip(axes, metrics):
        means, sds = [], []
        for m in mechs:
            vals = np.array([float(r[key]) * scale for r in rows if r['mechanism'] == m], dtype=float)
            means.append(np.nanmean(vals))
            sds.append(np.nanstd(vals, ddof=1) if len(vals) > 1 else 0.0)
        x = np.arange(len(mechs))
        bars = ax.bar(x, means, yerr=sds, capsize=4, color=colors, alpha=0.86,
                      edgecolor='black', lw=0.7)
        ax.set_xticks(x)
        ax.set_xticklabels(['Priority', 'Action\nSel.', 'Voting\n(DAMN)'], fontsize=8)
        ax.set_title(title, fontsize=9)
        ax.grid(axis='y', linestyle=':', alpha=0.5)
        ax.set_ylim(*ylim)
        if key == 'progress_m':
            ax.axhline(2.0, color='0.35', linestyle='--', lw=1.0)
        yrange = ylim[1] - ylim[0]
        for b, mu, sd in zip(bars, means, sds):
            ax.text(b.get_x() + b.get_width() / 2, mu + sd + 0.025 * yrange,
                    fmt.format(mu), ha='center', va='bottom', fontsize=7.5)

    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_timeseries(bags_dir: str, seed: int, out_path: str):
    fig, axes = plt.subplots(3, 1, figsize=(7.0, 6.2), dpi=300, sharex=True)
    for mech in ('priority', 'action_selection', 'voting'):
        bag_path = os.path.join(bags_dir, f'{mech}_s{seed}')
        if not os.path.isdir(bag_path):
            continue
        ts, gt_x, gt_y, yaws, vs, t_ref, bag = load_gt_traj(bag_path)
        yaws_cont = unwrap_deg_around_180(yaws)
        st = MECH_STYLE[mech]
        axes[0].plot(ts, yaws_cont, color=st['color'], linestyle=st['ls'], lw=1.35, label=st['label'])
        axes[1].plot(ts, vs, color=st['color'], linestyle=st['ls'], lw=1.35, label=st['label'])

        # Smooth odometry error using linear interpolation against ground truth
        gt0_x, gt0_y, gt0_yaw = gt_x[0], gt_y[0], yaws[0]
        od_msgs = bag['/odom']
        od0 = od_msgs[0][1]
        od0_yaw = yaw_from_quat(od0.pose.pose.orientation)
        d_yaw = wrap_angle(gt0_yaw - od0_yaw)
        od_ts, od_xws, od_yws = [], [], []
        for t, m in od_msgs:
            tr = t - t_ref
            if tr < ts[0] or tr > ts[-1]:
                continue
            dx = m.pose.pose.position.x - od0.pose.pose.position.x
            dy = m.pose.pose.position.y - od0.pose.pose.position.y
            od_ts.append(tr)
            od_xws.append(gt0_x + math.cos(d_yaw) * dx - math.sin(d_yaw) * dy)
            od_yws.append(gt0_y + math.sin(d_yaw) * dx + math.cos(d_yaw) * dy)
        od_ts = np.array(od_ts)
        gt_xi = np.interp(od_ts, ts, gt_x)
        gt_yi = np.interp(od_ts, ts, gt_y)
        od_errs_mm = 1000.0 * np.hypot(np.array(od_xws) - gt_xi, np.array(od_yws) - gt_yi)
        axes[2].plot(od_ts, od_errs_mm, color=st['color'], linestyle=st['ls'], lw=1.35, label=st['label'])

    axes[0].axhline(180.0, color='0.5', ls=':', lw=0.9)
    axes[0].axhline(90.0, color='0.5', ls=':', lw=0.9)
    axes[0].set_ylabel('Heading (deg ENU)')
    axes[0].set_title(f'Time-Series Comparison on Seed {seed} (Aligned to Leg A Start $t=0$)')
    axes[0].legend(loc='upper right', fontsize=8)
    axes[0].grid(True, linestyle=':', alpha=0.5)

    axes[1].axhline(0.20, color='0.5', ls=':', lw=0.9)
    axes[1].set_ylabel('Speed (m/s)')
    axes[1].grid(True, linestyle=':', alpha=0.5)

    axes[2].set_ylabel('Odom Error (mm)')
    axes[2].set_xlabel('Time Relative to Leg A Start (s)')
    axes[2].grid(True, linestyle=':', alpha=0.5)

    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bags-dir', required=True)
    ap.add_argument('--csv', required=True)
    ap.add_argument('--worlds-dir', default=os.path.expanduser('~/mkem_ws/worlds'))
    ap.add_argument('--group', type=int, default=4)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out-dir', required=True)
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    wjson = os.path.join(args.worlds_dir, f'task_g{args.group}_s{args.seed}.json')
    plot_trajectory_overlay(args.bags_dir, wjson, args.seed,
                            os.path.join(args.out_dir, f'trajectory_overlay_s{args.seed}.png'))
    plot_metrics_summary(args.csv, os.path.join(args.out_dir, 'metrics_summary.png'))
    plot_timeseries(args.bags_dir, args.seed,
                    os.path.join(args.out_dir, f'timeseries_s{args.seed}.png'))
    print(f'Saved figures to {args.out_dir}')


if __name__ == '__main__':
    main()
