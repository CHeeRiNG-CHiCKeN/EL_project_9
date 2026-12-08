"""IMU dead reckoning with LiDAR/PF velocity correction; no truth subscriptions."""
import math
import json
from pathlib import Path


class ImuVelocityEstimate:
    def __init__(self):
        self.speed = 0.0
        self.last_stamp = None
        self.last_pose = None

    def integrate(self, acceleration, stamp):
        if not all(math.isfinite(v) for v in (acceleration, stamp)):
            raise ValueError('Non-finite IMU sample')
        if self.last_stamp is not None:
            dt = stamp - self.last_stamp
            if 0 < dt <= 0.2:
                self.speed = max(-2.0, min(15.0, self.speed + acceleration * dt))
        self.last_stamp = stamp
        return self.speed

    def correct_from_pose(self, x, y, yaw, stamp):
        if not all(math.isfinite(v) for v in (x, y, yaw, stamp)):
            return
        if self.last_pose is not None:
            px, py, pt = self.last_pose
            dt = stamp-pt
            distance = math.hypot(x-px, y-py)
            if 0.08 <= dt <= 0.5 and distance <= max(0.25, 12.0*dt):
                measured = ((x-px)*math.cos(yaw)+(y-py)*math.sin(yaw))/dt
                if abs(measured-self.speed) < 4.0:
                    self.speed += 0.15*(measured-self.speed)
        if self.last_pose is None or stamp-self.last_pose[2] >= 0.08:
            self.last_pose = x, y, stamp


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu,LaserScan
    from scan_motion import ScanMotion
    from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped

    class SensorVelocity(Node):
        def __init__(self):
            super().__init__('sensor_velocity_estimator')
            self.estimate = ImuVelocityEstimate()
            profile=json.loads(Path(__file__).with_name('eval_profile.json').read_text())
            self.scan_mode=profile.get('velocity_source')=='scan_imu'
            self.scan_motion=ScanMotion()
            self.yaw_rate=0.
            self.publisher = self.create_publisher(TwistWithCovarianceStamped, '/sensors/imu_velocity', 10)
            self.imu_subscription = self.create_subscription(
                Imu, '/vesc/sensors/imu/raw', self.receive, qos_profile_sensor_data)
            self.pose_subscription = self.create_subscription(
                PoseStamped, '/pf/viz/inferred_pose', self.pose, 10)
            self.scan_subscription=self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)

        def scan(self,message):
            if not self.scan_mode:return
            stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
            measured=self.scan_motion.update(message.ranges,message.angle_min,
                message.angle_increment,stamp,self.estimate.speed,self.yaw_rate)
            if measured is not None:
                self.estimate.speed+=.7*(measured-self.estimate.speed)

        def pose(self, message):
            if self.scan_mode:return
            p, q = message.pose.position, message.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            stamp = message.header.stamp.sec + message.header.stamp.nanosec*1e-9
            self.estimate.correct_from_pose(p.x, p.y, yaw, stamp)

        def receive(self, message):
            self.yaw_rate=float(message.angular_velocity.z)
            stamp = message.header.stamp.sec + message.header.stamp.nanosec*1e-9
            try:
                speed = self.estimate.integrate(float(message.linear_acceleration.x), stamp)
            except ValueError:
                return
            output = TwistWithCovarianceStamped()
            output.header.stamp = message.header.stamp
            output.header.frame_id = 'car_state/base_link'
            output.twist.twist.linear.x = speed
            output.twist.covariance[0] = 0.25
            self.publisher.publish(output)

    rclpy.init()
    node = SensorVelocity()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
