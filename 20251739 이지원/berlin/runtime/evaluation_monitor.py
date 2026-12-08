"""Freeze official scores at 10 laps/180 s and stop; never alter manager logs."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import math
from statistics import median
from collections import deque


def significant_motion(previous,current,velocities):
    if previous is None:return True
    return (math.hypot(current[0]-previous[0],current[1]-previous[1])>.15
            and len(velocities)>=5 and median(abs(v) for v in velocities)>.1)


def main():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    parser = argparse.ArgumentParser()
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--obstacles', type=int, required=True)
    parser.add_argument('--not-before', type=float, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    profile_bytes = (root/'eval_profile.json').read_bytes()
    from frozen_manifest import verify
    revision = verify(root)
    rclpy.init()
    node = rclpy.create_node('evaluation_monitor')
    pub = node.create_publisher(AckermannDriveStamped, '/drive', 10)
    seen, state = {}, {}

    def drive(message):
        seen['drive'] = time.monotonic()
        if message.drive.speed < -1e-6:
            state['reverse'] = True
        if message.drive.speed > 0 and 'start' not in seen:
            seen['start'] = time.monotonic()

    def pose(message):
        seen['pf'] = time.monotonic()

    def odom(message):
        x, y = message.pose.pose.position.x, message.pose.pose.position.y
        previous = state.get('position')
        velocities=state.setdefault('velocity_window',deque(maxlen=25))
        velocities.append(float(message.twist.twist.linear.x))
        if significant_motion(previous,(x,y),velocities):
            seen['motion'] = time.monotonic()
            state['position'] = x, y

    subscriptions = [node.create_subscription(AckermannDriveStamped, '/drive', drive, 10),
                     node.create_subscription(PoseStamped, '/pf/viz/inferred_pose', pose, 10),
                     node.create_subscription(Odometry, '/car_state/odom', odom, 10)]
    score, reason, path = None, 'startup_timeout', None
    beginning = time.monotonic()
    last_integrity_check=beginning
    logs = Path('/home/misys/forza_ws/race_stack/race_result')
    try:
        while time.monotonic()-beginning < 220:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            files = [p for p in logs.glob('race_result_*.json') if p.stat().st_mtime >= args.not_before]
            if files:
                path = max(files, key=lambda p:p.stat().st_mtime)
                try:
                    candidate = json.loads(path.read_text())
                except (OSError, ValueError):
                    continue
                if candidate.get('map') != 'berlin' or candidate.get('seed') != args.seed:
                    reason = 'score_condition_mismatch'
                    break
                score = candidate
            if state.get('reverse'):
                reason = 'reverse_command_rejected'
                break
            changed=(root/'eval_profile.json').read_bytes()!=profile_bytes
            if now-last_integrity_check>=1.:
                changed=changed or verify(root)!=revision
                last_integrity_check=now
            if changed:
                reason = 'profile_changed'
                break
            if 'start' not in seen:
                if now-beginning > 45:
                    break
                continue
            if now-seen.get('pf', beginning) > 1:
                reason = 'localization_lost'
                break
            if score and (score['collisions']['total'] or score.get('teleports')):
                reason = 'conflict'
                break
            if score and len([l for l in score['laps'] if not l['partial']]) >= 10:
                reason = 'ten_laps'
                break
            if now-seen['start'] >= 180:
                reason = 'time_limit'
                break
            if now-seen.get('motion', seen['start']) > 20:
                reason = 'standstill_conflict'
                break
        if verify(root)!=revision:
            reason='profile_changed'
        evidence = root/'evidence'/time.strftime('berlin_obs'+str(args.obstacles)+'_%Y%m%d_%H%M%S')
        evidence.mkdir(parents=True, exist_ok=True)
        if score is not None:
            (evidence/'race_result.json').write_text(json.dumps(score, indent=2))
        (evidence/'status.json').write_text(json.dumps({
            'reason':reason, 'pose_source':'pf', 'seed':args.seed,
            'obstacles':args.obstacles, 'profile_sha256':hashlib.sha256(profile_bytes).hexdigest(),
            'official_log':str(path), 'stopped_or_failed':reason not in ('ten_laps', 'time_limit')}, indent=2))
        print('EVALUATION_RESULT', reason, evidence, flush=True)
    finally:
        # Brake before shutting down launch so post-stop laps are not counted.
        zero = AckermannDriveStamped()
        for _ in range(5):
            pub.publish(zero)
            rclpy.spin_once(node, timeout_sec=.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
