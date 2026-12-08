"""PF/LiDAR pose + IMU/EKF velocity to car state and estimated TF only."""
import math


def body_pose(x, y, yaw, laser_offset, input_frame='base'):
    # The supplied ParticleFiler.update already converts its inferred pose
    # from laser to base. Applying that extrinsic twice biases tracking.
    if input_frame == 'base':
        return x, y, yaw
    if input_frame == 'laser':
        return x-laser_offset*math.cos(yaw), y-laser_offset*math.sin(yaw), yaw
    raise ValueError('Unknown localization reference frame')


def main():
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry
    from f110_msgs.msg import WpntArray
    from frenet_conversion.frenet_converter import FrenetConverter
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

    class SensorState(Node):
        def __init__(self):
            super().__init__('sensor_state')
            self.declare_parameter('pose_topic', '/pf/viz/inferred_pose')
            self.declare_parameter('laser_offset', 0.0)
            if self.get_parameter('pose_topic').value != '/pf/viz/inferred_pose':
                raise RuntimeError('Evaluation state accepts only PF pose')
            self.offset = float(self.get_parameter('laser_offset').value)
            self.pose = None
            self.converter = None
            self.odom_pub = self.create_publisher(Odometry, '/car_state/odom', 10)
            self.pose_pub = self.create_publisher(PoseStamped, '/car_state/pose', 10)
            self.fr_odom_pub = self.create_publisher(Odometry, '/car_state/frenet/odom', 10)
            self.fr_pose_pub = self.create_publisher(PoseStamped, '/car_state/frenet/pose', 10)
            self.tf = TransformBroadcaster(self)
            self.static_tf = StaticTransformBroadcaster(self)
            extrinsic = TransformStamped()
            extrinsic.header.stamp = self.get_clock().now().to_msg()
            extrinsic.header.frame_id = 'car_state/base_link'
            extrinsic.child_frame_id = 'car_state/laser'
            extrinsic.transform.translation.x = self.offset
            extrinsic.transform.rotation.w = 1.0
            self.static_tf.sendTransform(extrinsic)
            self.subscriptions_keep = [
                self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.receive_pose, 10),
                self.create_subscription(Odometry, '/early_fusion/odom', self.receive_velocity, 10),
                self.create_subscription(WpntArray, '/global_waypoints', self.receive_track, 10)]

        def receive_track(self, message):
            if len(message.wpnts) >= 3:
                self.converter = FrenetConverter(np.array([w.x_m for w in message.wpnts]),
                    np.array([w.y_m for w in message.wpnts]), np.array([w.psi_rad for w in message.wpnts]))

        def receive_pose(self, message):
            q = message.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            x, y, yaw = body_pose(message.pose.position.x, message.pose.position.y, yaw, self.offset)
            result = PoseStamped()
            result.header = message.header
            result.pose.position.x, result.pose.position.y = x, y
            result.pose.orientation = q
            self.pose = result
            self.pose_pub.publish(result)
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = 'car_state/base_link'
            transform.transform.translation.x, transform.transform.translation.y = x, y
            transform.transform.rotation = q
            self.tf.sendTransform(transform)

        def receive_velocity(self, message):
            if self.pose is None or self.converter is None:
                return
            output = Odometry()
            output.header = self.pose.header
            output.child_frame_id = 'car_state/base_link'
            output.pose.pose = self.pose.pose
            output.twist = message.twist
            self.odom_pub.publish(output)
            p, q, v = self.pose.pose.position, self.pose.pose.orientation, message.twist.twist.linear
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            fr = self.converter.get_frenet([p.x], [p.y])
            fv = self.converter.get_frenet_velocities(v.x, v.y, yaw)
            result = Odometry()
            result.header = self.pose.header
            result.child_frame_id = str(self.converter.get_closest_index([p.x], [p.y])[0])
            result.pose.pose.position.x, result.pose.pose.position.y = float(fr[0,0]), float(fr[1,0])
            result.pose.pose.orientation = q
            result.twist.twist.linear.x, result.twist.twist.linear.y = float(fv[0][0]), float(fv[1][0])
            self.fr_odom_pub.publish(result)
            pose = PoseStamped()
            pose.header, pose.pose = result.header, result.pose.pose
            self.fr_pose_pub.publish(pose)

    rclpy.init()
    node = SensorState()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
