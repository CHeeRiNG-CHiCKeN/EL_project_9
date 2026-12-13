"""Run the deployed Berlin scorer and racer on an isolated, local ROS domain."""

import argparse
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import time


def evaluate(args):
    directory = args.log_dir.resolve()
    directory.mkdir(parents=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
               ROS_HOME=str(directory / 'ros_home'), ROS_LOG_DIR=str(directory / 'ros'),
               OPENBLAS_NUM_THREADS='1')
    processes = []

    def start(name, command):
        with (directory / (name + '.log')).open('w') as log:
            log.write(shlex.join(command) + '\n')
            log.flush()
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       env=env, start_new_session=True)
        processes.append(process)
        return process

    try:
        manager = start('manager', [
            'ros2', 'launch', 'race_manager', 'race_manager_launch.xml', 'map_name:=berlin',
            f'seed:={args.seed}', f'num_obstacles:={args.obstacles}', 'plot:=false',
            f'log_dir:={directory}',
        ])
        for _ in range(120):
            if manager.poll() is not None:
                raise RuntimeError('Race manager exited before placement')
            if 'lap 0 [' in (directory / 'manager.log').read_text():
                break
            time.sleep(0.25)
        else:
            raise RuntimeError('Race manager did not report initial placement within 30 seconds')

        stack = start('stack', ['ros2', 'launch', 'berlin_racer', 'berlin.launch.py'])
        deadline = time.monotonic() + 180
        graph_at = time.monotonic() + 8
        graph_pending = True
        reason = '180-second limit'
        while time.monotonic() < deadline:
            if any(p.poll() is not None for p in (manager, stack)):
                reason = 'launch exited'
                break
            if graph_pending and time.monotonic() >= graph_at:
                start('drive_graph', ['ros2', 'topic', 'info', '/drive', '-v', '--no-daemon'])
                graph_pending = False
            for score in directory.glob('race_result_*.json'):
                try:
                    result = json.loads(score.read_text())
                except (OSError, ValueError):
                    continue
                if result['collisions']['total']:
                    reason = 'first collision'
                    break
                if result['laps_completed'] >= 10:
                    reason = '10-lap limit'
                    break
            if reason != '180-second limit':
                break
            time.sleep(0.2)
        (directory / 'end.txt').write_text(reason + '\n')
        print(f'{directory}: {reason}', flush=True)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            try:
                process.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('obstacles', type=int, choices=(1, 3, 5))
    parser.add_argument('seed', type=int)
    parser.add_argument('log_dir', type=Path)
    parser.add_argument('--domain', type=int, default=72)
    evaluate(parser.parse_args())
