#!/usr/bin/env python3
import argparse
import json
import os
import shutil
import signal
import subprocess
import time

GROUP4_SEEDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 11]
MECHANISMS = ['priority', 'action_selection', 'voting']
BAG_TOPICS = [
    '/ground_truth/odom',
    '/odom',
    '/imu',
    '/sonar/front',
    '/sonar/left',
    '/sonar/right',
    '/bumper',
    '/cmd_vel',
]


def kill_pg(proc: subprocess.Popen, sig=signal.SIGTERM, timeout=5.0) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, sig)
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=3.0)
        except Exception:
            pass
    except ProcessLookupError:
        pass


def wait_for_sim_ready(timeout_s: float = 25.0) -> bool:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        res = subprocess.run(
            ['ros2', 'topic', 'echo', '--once', '/imu'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
        )
        if res.returncode == 0:
            return True
        time.sleep(0.5)
    return False


def run_single(group: int, seed: int, mech: str, worlds_dir: str,
               bags_dir: str, logs_dir: str, overwrite: bool = False) -> bool:
    bag_path = os.path.join(bags_dir, f'{mech}_s{seed}')
    if os.path.exists(bag_path):
        if overwrite:
            shutil.rmtree(bag_path)
        else:
            print(f'[SKIP] {bag_path} already exists')
            return True

    sdf_path = os.path.join(worlds_dir, f'task_g{group}_s{seed}.sdf')
    json_path = os.path.join(worlds_dir, f'task_g{group}_s{seed}.json')
    with open(json_path, 'r') as f:
        meta = json.load(f)

    x = meta['start']['x']
    y = meta['start']['y']
    yaw = meta['start']['yaw']
    heading_a = meta['heading_A_deg_enu']
    heading_b = meta['heading_B_deg_enu']

    sim_log = open(os.path.join(logs_dir, f'{mech}_s{seed}_sim.log'), 'w')
    bag_log = open(os.path.join(logs_dir, f'{mech}_s{seed}_bag.log'), 'w')
    ctrl_log = open(os.path.join(logs_dir, f'{mech}_s{seed}_ctrl.log'), 'w')

    sim_proc = None
    bag_proc = None
    ctrl_proc = None
    ok = False

    try:
        print(f'[RUN] mechanism={mech} seed={seed} start=({x:.3f},{y:.3f},{yaw:.3f})', flush=True)
        sim_proc = subprocess.Popen(
            [
                'ros2', 'launch', 'mkem1883_wheeled', 'sim.launch.py',
                f'world:={sdf_path}',
                f'x:={x:.6f}',
                f'y:={y:.6f}',
                f'yaw:={yaw:.6f}',
                'gui:=false',
            ],
            stdout=sim_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        if not wait_for_sim_ready(timeout_s=30.0):
            print(f'[ERR] Simulation failed to become ready for {mech} s{seed}', flush=True)
            return False

        bag_proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', bag_path, '--use-sim-time', *BAG_TOPICS],
            stdout=bag_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        time.sleep(1.5)

        ctrl_proc = subprocess.Popen(
            [
                'ros2', 'run', 'mkem1883_controller', 'controller',
                '--ros-args',
                '-p', f'mechanism:={mech}',
                '-p', f'heading_a_deg:={heading_a}',
                '-p', f'heading_b_deg:={heading_b}',
                '-p', 'exit_on_complete:=true',
            ],
            stdout=ctrl_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        rc = ctrl_proc.wait(timeout=90.0)
        ok = (rc == 0)
        time.sleep(0.5)
        print(f'[DONE] mechanism={mech} seed={seed} rc={rc}', flush=True)

    except subprocess.TimeoutExpired:
        print(f'[TIMEOUT] mechanism={mech} seed={seed}', flush=True)
        kill_pg(ctrl_proc, signal.SIGTERM)
    finally:
        if bag_proc is not None and bag_proc.poll() is None:
            bag_proc.send_signal(signal.SIGINT)
            try:
                bag_proc.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                kill_pg(bag_proc, signal.SIGKILL)
        kill_pg(sim_proc, signal.SIGTERM, timeout=5.0)
        # Ensure any lingering gz sim server processes from this run are cleaned up
        subprocess.run(['pkill', '-TERM', '-f', '[g]z sim'], stderr=subprocess.DEVNULL)
        subprocess.run(['pkill', '-TERM', '-f', '[p]arameter_bridge'], stderr=subprocess.DEVNULL)
        time.sleep(1.0)
        sim_log.close()
        bag_log.close()
        ctrl_log.close()

    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--group', type=int, default=4)
    ap.add_argument('--seeds', type=int, nargs='+', default=GROUP4_SEEDS)
    ap.add_argument('--mechanisms', nargs='+', default=MECHANISMS)
    ap.add_argument('--worlds-dir', default=os.path.expanduser('~/mkem_ws/worlds'))
    ap.add_argument('--out-dir', default='/home/aruvii/Downloads/AMR/mkem1883_wheeled/results')
    ap.add_argument('--overwrite', action='store_true')
    args = ap.parse_args()

    bags_dir = os.path.join(args.out_dir, 'bags')
    logs_dir = os.path.join(args.out_dir, 'logs')
    os.makedirs(bags_dir, exist_ok=True)
    os.makedirs(logs_dir, exist_ok=True)

    failures = []
    for mech in args.mechanisms:
        for seed in args.seeds:
            if not run_single(args.group, seed, mech, args.worlds_dir,
                              bags_dir, logs_dir, overwrite=args.overwrite):
                failures.append((mech, seed))

    print(f'Finished all requested trials. Failures: {failures}')


if __name__ == '__main__':
    main()
