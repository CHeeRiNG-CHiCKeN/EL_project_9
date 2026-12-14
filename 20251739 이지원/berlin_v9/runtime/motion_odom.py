"""Continuous relative odometry from filtered sensor twist, never EKF pose jumps."""
import math


class RelativeMotion:
    def __init__(self):
        self.x=self.y=self.yaw=0.0
        self.stamp=None

    def update(self,vx,vy,wz,stamp):
        if not all(math.isfinite(v) for v in (vx,vy,wz,stamp)):
            raise ValueError('Nonfinite motion sample')
        if self.stamp is not None:
            dt=stamp-self.stamp
            if 0<dt<=.2:
                heading=self.yaw+wz*dt/2
                self.x+=(vx*math.cos(heading)-vy*math.sin(heading))*dt
                self.y+=(vx*math.sin(heading)+vy*math.cos(heading))*dt
                self.yaw=math.atan2(math.sin(self.yaw+wz*dt),math.cos(self.yaw+wz*dt))
        self.stamp=stamp
        return self.x,self.y,self.yaw


def main():
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    class MotionOdom(Node):
        def __init__(self):
            super().__init__('sensor_motion_odometry')
            self.motion=RelativeMotion()
            self.pub=self.create_publisher(Odometry,'/localization/motion_odom',10)
            self.sub=self.create_subscription(Odometry,'/early_fusion/odom',self.receive,10)
        def receive(self,message):
            v=message.twist.twist
            stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
            try:x,y,yaw=self.motion.update(v.linear.x,v.linear.y,v.angular.z,stamp)
            except ValueError:return
            result=Odometry();result.header=message.header;result.header.frame_id='odom'
            result.child_frame_id='car_state/base_link'
            result.pose.pose.position.x,result.pose.pose.position.y=x,y
            result.pose.pose.orientation.z=math.sin(yaw/2)
            result.pose.pose.orientation.w=math.cos(yaw/2)
            result.twist=message.twist
            self.pub.publish(result)
    rclpy.init();node=MotionOdom()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
