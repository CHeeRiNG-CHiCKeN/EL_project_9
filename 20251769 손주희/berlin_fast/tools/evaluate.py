"""Run the deployed Berlin scorer and racer on an isolated, local ROS domain."""

import argparse
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import time


if __package__:
    from .sessions import result_reason
else:
    from sessions import result_reason


def timing_start(score, manager_log):
    """Use the official epoch, or the timestamp of the legacy crossing message."""
    if 'timing_started_epoch' in score:
        return score['timing_started_epoch']
    match = re.search(r'\[([0-9]+\.[0-9]+)\] \[scorer\]: crossed the line — timing started',
                      manager_log)
    return float(match[1]) if match else None


def evaluate(args):
    directory = args.log_dir.resolve()
    directory.mkdir(parents=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
               ROS_HOME=str(directory / 'ros_home'), ROS_LOG_DIR=str(directory / 'ros'),
               OPENBLAS_NUM_THREADS='1')
    scores = directory / "race_result"
    processes = []

    def start(name, command, cwd=None):
        with (directory / (name + '.log')).open('w') as log:
            log.write(shlex.join(command) + '\n')
            log.flush()
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       env=env, cwd=cwd, start_new_session=True)
        processes.append(process)
        return process

    def wait_for(name, process, marker, seconds, what):
        for _ in range(int(seconds / 0.25)):
            if process.poll() is not None:
                raise RuntimeError(f'{name} exited before {what}')
            if marker in (directory / f'{name}.log').read_text():
                return
            time.sleep(0.25)
        raise RuntimeError(f'{name} did not report {what} within {seconds:.0f} seconds')

    try:
        launched = []
        sequenced = args.stack == 'berlin_fast'
        if sequenced:
            # 1) simulator first, so the bridge is already subscribed to
            #    /sim/obstacles when the spawner places the first layout.
            sim_args = ['ros2', 'launch', 'berlin_fast', 'sim.launch.py']
            if args.rviz:
                sim_args.append('rviz:=true')
            sim = start('sim', sim_args)
            launched.append(sim)
            wait_for('sim', sim, 'Using simulator map', 60, 'map load')
            # The bridge creates /sim/obstacles after gym.make; its first /scan
            # means the constructor has finished.
            with (directory / 'sim_ready.log').open('w') as log:
                ready = subprocess.run(['timeout', '60', 'ros2', 'topic', 'echo', '/scan', '--once',
                                        '--no-daemon', '--field', 'header.stamp'],
                                       stdout=log, stderr=subprocess.STDOUT, env=env)
            if ready.returncode != 0:
                raise RuntimeError('simulator published no /scan within 60 seconds')

        # 2) race manager (obstacle spawner + scorer)
        manager = start('manager', [
            'ros2', 'launch', 'race_manager', 'race_manager_launch.xml', 'map_name:=berlin',
            f'seed:={args.seed}', f'num_obstacles:={args.obstacles}', f'plot:={str(args.plot).lower()}',
            f'log_dir:={scores}',
        ], cwd=directory)
        launched.append(manager)
        wait_for('manager', manager, 'lap 0 [', 75, 'initial placement')

        if sequenced:
            # Diagnostic only: verifies on lap 1 that the obstacles show up in /scan.
            start('obstacle_check', ['python3', str(Path(__file__).resolve().parent / 'obstacle_check.py'),
                                     str(directory / 'obstacle_check.json')])
            time.sleep(1.5)  # at least one spawner republish before the car moves
            stack_args = ['ros2', 'launch', 'berlin_fast', 'racer.launch.py']
        else:
            stack_args = ['ros2', 'launch', args.stack, 'berlin.launch.py']
            if args.rviz:
                stack_args.append('rviz:=true')
        # 3) racer
        if sequenced:
            stack_args.append(f'profile:={args.profile}')
        if args.controller:
            stack_args.append(f'controller:={args.controller}')
        for key in ('open_speed', 'open_lateral_accel', 'open_brake'):
            value = getattr(args, key)
            if value is not None:
                stack_args.append(f'{key}:={value}')
        stack = start('stack', stack_args)
        launched.append(stack)
        startup_deadline = time.monotonic() + 90
        deadline = None
        graph_at = None
        graph_pending = True
        reason = None
        while reason is None:
            if any(p.poll() is not None for p in launched):
                reason = 'launch exited'
                break
            if graph_pending and graph_at is not None and time.monotonic() >= graph_at:
                start('drive_graph', ['ros2', 'topic', 'info', '/drive', '-v', '--no-daemon'])
                if args.rviz:
                    start('marker_graph', ['ros2', 'topic', 'info', '/sim/obstacles/markers',
                                           '-v', '--no-daemon'])
                    start('marker_sample', ['ros2', 'topic', 'echo', '/sim/obstacles/markers',
                                            '--once', '--qos-durability', 'transient_local'])
                graph_pending = False
            for score in scores.glob('race_result_*.json'):
                try:
                    result = json.loads(score.read_text())
                except (OSError, ValueError):
                    continue
                reason = result_reason(result)
                if reason:
                    break
                if deadline is None:
                    start_epoch = timing_start(result, (directory / 'manager.log').read_text())
                    if start_epoch is not None:
                        # Allow the official scorer to flush its final JSON. Its
                        # own cutoff remains authoritative during this grace.
                        graph_at = time.monotonic()
                        grace = 2.0 if 'timing_started_epoch' in result else 0.
                        deadline = (time.monotonic() + start_epoch - time.time()
                                    + result.get('time_limit_s', 180.) + grace)
            if reason:
                break
            if deadline is None and time.monotonic() >= startup_deadline:
                reason = 'no first crossing within 90 seconds'
                break
            if deadline is not None and time.monotonic() >= deadline:
                reason = 'timing deadline reached'
                break
            time.sleep(0.2)
        (directory / 'end.txt').write_text(reason + '\n')
        print(f'{directory}: {reason}', flush=True)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in processes:
            try:
                process.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        check = directory / 'obstacle_check.json'
        if check.exists():
            print(f'{directory}: obstacle check {json.loads(check.read_text())["result"]}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('obstacles', type=int, choices=(1, 3, 5))
    parser.add_argument('seed', type=int)
    parser.add_argument('log_dir', type=Path)
    parser.add_argument('--domain', type=int, default=72)
    parser.add_argument("--stack", choices=("berlin_fast", "berlin_racer"), default="berlin_fast")
    parser.add_argument("--plot", action="store_true")
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--profile', choices=('stable', 'sprint'),
                        help='berlin_fast only; default sprint')
    parser.add_argument('--controller', choices=('mppi', 'pure_pursuit'))
    parser.add_argument('--open-speed', type=float)
    parser.add_argument('--open-lateral-accel', type=float)
    parser.add_argument('--open-brake', type=float)
    args = parser.parse_args()
    if args.stack != 'berlin_fast' and any(value is not None for value in (
            args.controller, args.open_speed, args.open_lateral_accel, args.open_brake)):
        parser.error('Controller selection and open-track tuning require berlin_fast')
    if args.profile is None:
        args.profile = 'sprint' if args.stack == 'berlin_fast' and args.controller != 'pure_pursuit' else 'stable'
    if args.profile == 'sprint' and (args.stack != 'berlin_fast' or args.controller == 'pure_pursuit'):
        parser.error('Sprint requires berlin_fast with MPPI')
    evaluate(args)
