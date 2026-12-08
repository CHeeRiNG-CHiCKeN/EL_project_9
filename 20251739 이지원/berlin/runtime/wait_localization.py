"""Wait for fresh, stationary PF localization without reading simulator truth."""
from collections import deque
import json
import math
import os
import time


def initialization_receivers_ready(names, sensors_fresh):
    return sensors_fresh and {'bridge','particle_filter'}.issubset(set(names))


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node = rclpy.create_node('evaluation_localization_ready')
    samples, seen, state = deque(maxlen=30), {}, {}

    def pose(message):
        q = message.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        values = message.pose.position.x, message.pose.position.y, yaw
        if all(math.isfinite(v) for v in values):
            now = time.monotonic()
            samples.append((now, *values))
            seen['pose'] = now

    def odom(message):
        seen['odom'] = time.monotonic()
        state['speed'] = math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)

    def scan(message):
        seen['scan'] = time.monotonic()

    subscriptions = [node.create_subscription(PoseStamped, '/pf/viz/inferred_pose', pose, 10),
                     node.create_subscription(Odometry, '/early_fusion/odom', odom, 10),
                     node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)]
    initial = os.environ.get('FORZA_INITIAL_POSE', '')
    initial_values = json.loads(initial) if initial else None
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    start, sent, last_send = time.monotonic(), 0, -math.inf
    try:
        while time.monotonic() - start < 100:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            # Only an explicit external starting guess is accepted. This runs
            # before scorer/controller startup, never as recovery after a lap.
            receivers = [item.node_name for item in node.get_subscriptions_info_by_topic('/initialpose')]
            sensors_fresh = all(now-seen.get(k,-math.inf)<1 for k in ('odom','scan'))
            if (initial_values is not None and sent < 5 and now-last_send >= .5
                    and initialization_receivers_ready(receivers,sensors_fresh)):
                x, y, yaw = map(float, initial_values)
                if not all(math.isfinite(v) for v in (x, y, yaw)):
                    raise ValueError('Initial localization guess must be finite')
                message = PoseWithCovarianceStamped()
                message.header.frame_id = 'map'
                message.header.stamp = node.get_clock().now().to_msg()
                message.pose.pose.position.x, message.pose.pose.position.y = x, y
                message.pose.pose.orientation.z = math.sin(yaw/2)
                message.pose.pose.orientation.w = math.cos(yaw/2)
                message.pose.covariance[0] = message.pose.covariance[7] = 0.25
                message.pose.covariance[35] = 0.1
                publisher.publish(message)
                sent += 1
                last_send = now
                samples.clear()
                continue
            if initial_values is not None and sent < 5:
                continue
            fresh = all(now-seen.get(k, -math.inf) < 1.0 for k in ('pose', 'odom', 'scan'))
            if fresh and len(samples) >= 20 and samples[-1][0]-samples[0][0] >= 0.5:
                x0, y0, yaw0 = samples[-1][1:]
                spread = max(math.hypot(x-x0, y-y0) for _, x, y, yaw in samples)
                yaw_spread = max(abs(math.atan2(math.sin(yaw-yaw0), math.cos(yaw-yaw0)))
                                 for _, x, y, yaw in samples)
                if state.get('speed', math.inf) < 0.1 and spread < 0.25 and yaw_spread < 0.25:
                    print('PF_READY: fresh scan + IMU velocity/gyro EKF + stationary PF pose; no truth comparison', flush=True)
                    return
        raise RuntimeError('PF did not stabilize; supply the official initial localization guess, not GT feedback')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
