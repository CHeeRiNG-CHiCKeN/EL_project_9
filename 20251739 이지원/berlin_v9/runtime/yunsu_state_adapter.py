"""Translate the team planner blocked topic into existing path invalidation."""
import rclpy
from std_msgs.msg import Float32MultiArray
from f110_msgs.msg import OTWpntArray
from static_corridor_state import CorridorStateMachine

class YunsuCorridorState(CorridorStateMachine):
    def __init__(self):
        super().__init__()
        self.blocked_subscription=self.create_subscription(
            Float32MultiArray,'/planner/avoidance/blocked',self.planner_blocked_cb,10)

    def planner_blocked_cb(self,message):
        if len(message.data)<1 or message.data[0]<.5:
            return
        invalid=OTWpntArray()
        invalid.header.stamp=self.get_clock().now().to_msg()
        invalid.header.frame_id='map'
        invalid.ot_side='blocked'
        self.avoidance_cb(invalid)

if __name__=='__main__':
    rclpy.init()
    node=YunsuCorridorState()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
