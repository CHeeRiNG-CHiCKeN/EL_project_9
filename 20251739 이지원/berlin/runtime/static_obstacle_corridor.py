"""Shared lateral overlap rule for the static-obstacle PP experiment."""
import math

# Sensor/association uncertainty, independent of any evaluation object's size.
TRACKING_MARGIN = 0.12
EGO_WIDTH = 0.40


class MeasuredSizeMemory:
    """Retain only sizes actually observed during each tracked object's life."""
    def __init__(self):
        self.sizes={}

    def update(self,observed):
        self.sizes={key:max(value,self.sizes.get(key,0.))
                    for key,value in observed.items() if math.isfinite(value) and value>=0.}
        return dict(self.sizes)


def overlaps_raceline(obstacle, ego_d, ego_width=EGO_WIDTH):
    values = obstacle.d_right, obstacle.d_left, obstacle.d_center, ego_d, ego_width
    if not all(math.isfinite(value) for value in values):
        return True
    obstacle_right = min(obstacle.d_right, obstacle.d_left)
    obstacle_left = max(obstacle.d_right, obstacle.d_left)
    padding = ego_width / 2 + TRACKING_MARGIN
    return obstacle_right <= max(0.0, ego_d) + padding and obstacle_left >= min(0.0, ego_d) - padding
