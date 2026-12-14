"""The first-lap obstacle check must PASS when the scan sees the obstacle and
FAIL when the car drives past an obstacle that is missing from the scan."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import LaserScan

TOOL = Path(__file__).resolve().parents[1] / 'tools' / 'obstacle_check.py'
spec = importlib.util.spec_from_file_location('obstacle_check', TOOL)
oc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(oc)

ARGS = SimpleNamespace(scan='/scan', odom='/odom', laser_offset=0.27, size=0.30,
                       tolerance=0.05, near=4.0, min_scans=3, output=None)


@pytest.fixture
def node():
    rclpy.init()
    n = oc.ObstacleCheck(ARGS)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def feed(node, obstacle_in_scan):
    layout = PoseArray()
    p = Pose()
    p.position.x, p.orientation.w = 3.0, 1.0
    layout.poses.append(p)
    node.on_obstacles(layout)
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    node.on_odom(odom)
    scan = LaserScan()
    scan.angle_min, scan.angle_max, scan.range_max = -2.35, 2.35, 30.
    scan.angle_increment = 4.7 / 1079
    ranges = []
    for i in range(1080):
        a = scan.angle_min + i * scan.angle_increment
        # obstacle front face at x=2.85 seen from the laser at x=0.27
        if obstacle_in_scan and abs(math.sin(a) * (2.85 - 0.27) / math.cos(a)) < 0.15 and math.cos(a) > 0:
            ranges.append((2.85 - 0.27) / math.cos(a))
        else:
            ranges.append(20.)
    scan.ranges = ranges
    for _ in range(5):
        node.on_scan(scan)


def test_pass_when_obstacle_in_scan(node):
    feed(node, True)
    assert node.verdict()[0] == 'PASS'


def test_fail_when_obstacle_missing_from_scan(node):
    feed(node, False)
    overall, rows = node.verdict()
    assert overall == 'FAIL' and rows[0]['state'] == 'MISSING'
