"""TEST ONLY - plays the operator's RViz "2D Pose Estimate" for a restart test.

Waits until the scorer reports --after-lap laps plus --delay seconds, reads the
car position from the ground-truth odometry (the operator can see the car;
the racer never reads this topic), and publishes /initialpose on the race line
--back metres behind it, with an optional deliberate click error.
"""

import argparse
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

ROUTE = (Path(__file__).resolve().parents[2] / 'stack_master' / 'maps' / 'berlin'
         / 'global_waypoints.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--after-lap', type=int, default=2)
    parser.add_argument('--delay', type=float, default=5.0)
    parser.add_argument('--back', type=float, default=3.0)
    parser.add_argument('--error', type=float, nargs=3, default=(0.15, -0.10, 0.08),
                        metavar=('DX', 'DY', 'DYAW'), help='simulated click error')
    parser.add_argument('--odom', default='/car_state/odom_GT')
    args = parser.parse_args()

    wp = json.loads(ROUTE.read_text())['global_traj_wpnts_iqp']['wpnts']
    s = np.array([w['s_m'] for w in wp])
    xy = np.array([(w['x_m'], w['y_m']) for w in wp])
    psi = np.array([w['psi_rad'] for w in wp])
    total = s[-1] + np.linalg.norm(xy[0] - xy[-1])

    rclpy.init()
    node = Node('send_restart')
    state = dict(lap=0, pos=None)
    node.create_subscription(Int32, '/sim/lap_count', lambda m: state.update(lap=m.data), 10)
    node.create_subscription(Odometry, args.odom, lambda m: state.update(
        pos=(m.pose.pose.position.x, m.pose.pose.position.y)), 10)
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    while rclpy.ok() and state['lap'] < args.after_lap:
        rclpy.spin_once(node, timeout_sec=0.1)
    end = time.monotonic() + args.delay
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    here = int(np.argmin(np.linalg.norm(xy - state['pos'], axis=1)))
    target_s = (s[here] - args.back) % total
    i = int(np.argmin(np.abs((s - target_s + total / 2) % total - total / 2)))
    x, y = xy[i] + args.error[:2]
    yaw = psi[i] + args.error[2]
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    for _ in range(20):   # let discovery match before the single publish
        if pub.get_subscription_count() >= 2:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    pub.publish(msg)
    print(f'lap {state["lap"]}: car at {state["pos"][0]:.2f},{state["pos"][1]:.2f} (s {s[here]:.1f}) '
          f'-> /initialpose {x:.2f},{y:.2f} yaw {yaw:.2f} (s {s[i]:.1f}, '
          f'subscribers {pub.get_subscription_count()})', flush=True)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
