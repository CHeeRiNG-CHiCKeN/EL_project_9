"""Preserve measured footprint under occlusion; keep supplied motion classifier."""
import json
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from perception.tracking import StaticDynamic
from static_obstacle_corridor import MeasuredSizeMemory


class MeasuredTracking(StaticDynamic):
    def __init__(self):
        self.observed_sizes=MeasuredSizeMemory()
        super().__init__()
        profile=json.loads(Path(__file__).with_name('eval_profile.json').read_text())
        # Apply once during startup, before the race/controller is launched.
        results=self.set_parameters([Parameter('min_nb_meas',value=
            int(profile.get('tracking_min_measurements',10)))])
        if not all(result.successful for result in results):
            raise RuntimeError('Could not initialize fixed tracking parameters')

    def publishObstacles(self):
        sizes=self.observed_sizes.update({o.id:float(o.size) for o in self.tracked_obstacles})
        for obstacle in self.tracked_obstacles:
            if obstacle.id in sizes:obstacle.size=sizes[obstacle.id]
        if self.opponent_obstacle.isInitialised and self.opponent_obstacle.id in sizes:
            self.opponent_obstacle.size=sizes[self.opponent_obstacle.id]
        super().publishObstacles()


def main():
    rclpy.init();node=MeasuredTracking()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
