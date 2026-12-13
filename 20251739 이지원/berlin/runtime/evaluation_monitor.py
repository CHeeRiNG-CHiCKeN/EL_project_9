"""Observe the supplied session scorer through one continuous 180-second run."""
import argparse
import hashlib
import json
import time
import math
from pathlib import Path


def selected_session(score):
    sessions = score.get('sessions', [])
    if not sessions:
        return None
    return max(sessions, key=lambda session: (
        session['lap_count'],
        -(session['best_lap'] if session['best_lap'] is not None else float('inf')),
        -session['id']))


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    parser = argparse.ArgumentParser()
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--obstacles', type=int, required=True)
    parser.add_argument('--not-before', type=float, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    from frozen_manifest import verify
    revision = verify(root)
    rclpy.init()
    node = rclpy.create_node('evaluation_monitor')
    stop = node.create_publisher(AckermannDriveStamped, '/drive', 10)
    seen = {}

    def pose(message):
        seen['pf'] = time.monotonic()

    subscription = node.create_subscription(PoseStamped, '/pf/viz/inferred_pose', pose, 10)
    def odom(message):
        xy = (message.pose.pose.position.x,message.pose.pose.position.y)
        previous = seen.get('xy')
        if previous is None or (math.dist(xy,previous) > .15
                                and abs(message.twist.twist.linear.x) > .1):
            seen['motion'] = time.monotonic()
            seen['xy'] = xy

    odometry = node.create_subscription(Odometry,'/car_state/odom',odom,10)
    beginning = checked = time.monotonic()
    score = None
    first_failure = None
    reason = 'startup_timeout'
    log_path = None
    try:
        while time.monotonic() - beginning < 240:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            files = [p for p in Path('/home/misys/forza_ws/race_stack/race_result').glob('race_result_*.json')
                     if p.stat().st_mtime >= args.not_before]
            if files:
                log_path = max(files, key=lambda p: p.stat().st_mtime)
                try:
                    candidate = json.loads(log_path.read_bytes())
                except (OSError, ValueError):
                    continue
                if candidate.get('seed') != args.seed or candidate.get('map') != 'berlin':
                    raise RuntimeError('Official score condition mismatch')
                score = candidate
            if score and first_failure is None and score.get('collision_events'):
                event = score['collision_events'][0]
                first_failure = {'cause':event['kind']+'_collision', 'official_t':event['t']}
            if now - checked >= 5:
                if verify(root) != revision:
                    raise RuntimeError('Frozen driving files changed')
                checked = now
            if now - seen.get('pf', beginning) > 2:
                if first_failure is None:
                    first_failure = {'cause':'localization_stream_lost',
                                     'monitor_elapsed':now-beginning}
                # Retain the attempt and its first failure through the timer.
            session = selected_session(score) if score else None
            if session and session['lap_count'] >= 10:
                reason = 'ten_laps_in_one_session'
                break
            if score and score.get('finished'):
                reason = 'official_time_limit'
                break
            epoch = score.get('timing_started_epoch') if score else None
            if (epoch is not None and first_failure is None
                    and now-seen.get('motion',beginning)>20):
                first_failure = {'cause':'standstill_without_reported_collision',
                                 'official_t':round(time.time()-epoch,3)}
            if epoch is not None and time.time() - epoch > 182:
                reason = 'official_timer_watchdog'
                break
        if reason == 'startup_timeout' and score and score.get('timing_started_epoch'):
            reason = 'attempt_watchdog'
        if first_failure is None and reason != 'ten_laps_in_one_session':
            first_failure = {'cause':'time_limit' if reason=='official_time_limit' else reason}
        evidence = root/'evidence'/time.strftime('berlin_obs'+str(args.obstacles)+'_%Y%m%d_%H%M%S')
        evidence.mkdir(parents=True, exist_ok=True)
        if score is not None:
            (evidence/'race_result.json').write_text(json.dumps(score,indent=2))
        status = dict(reason=reason,seed=args.seed,obstacles=args.obstacles,
                      first_failure=first_failure,operator_resets=0,
                      profile_sha256=hashlib.sha256((root/'eval_profile.json').read_bytes()).hexdigest(),
                      official_log=str(log_path),pose_source='pf')
        (evidence/'status.json').write_text(json.dumps(status,indent=2))
        print('EVALUATION_RESULT',json.dumps(status),flush=True)
    finally:
        for _ in range(5):
            stop.publish(AckermannDriveStamped())
            rclpy.spin_once(node,timeout_sec=.02)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
