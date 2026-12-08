"""Use the perceived footprint when deciding if the global path is blocked."""
import rclpy
from forza_trial_state import StateMachine, fuse_avoidance_waypoints
from static_obstacle_corridor import overlaps_raceline


class CorridorStateMachine(StateMachine):
    def get_splini_wpts(self):
        message=getattr(self,'avoidance_wpnts',None)
        stamp=message.header.stamp if message is not None else None
        key=(id(self.glb_wpnts),stamp.sec if stamp else None,
             stamp.nanosec if stamp else None,self.last_valid_avoidance_wpnts is None)
        if getattr(self,'_fusion_cache_key',None)!=key:
            self._fusion_cache=fuse_avoidance_waypoints(self.glb_wpnts,
                self.last_valid_avoidance_wpnts,self.track_length)
            self._fusion_cache_key=key
        return self._fusion_cache

    @property
    def _check_gbfree(self):
        for obstacle in self.obstacles:
            gap = (obstacle.s_center - self.cur_s) % self.track_length
            if gap >= self.params.gb_horizon_m:
                continue
            if obstacle.is_static:
                if overlaps_raceline(obstacle, self.cur_d, self.params.gb_ego_width_m):
                    return False
            elif abs(obstacle.d_center) < self.params.lateral_width_gb_m:
                return False
        return True


if __name__ == '__main__':
    rclpy.init()
    node = CorridorStateMachine()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
