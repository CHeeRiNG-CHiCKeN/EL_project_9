"""DIAGNOSTIC ONLY - not used for driving, not part of the racer.

Checks during the first lap that the obstacles placed by the race manager are
really inside the simulator: every /scan beam is projected onto the map with
the ground-truth pose (allowed for diagnostics only) and counted against each
obstacle square from /sim/obstacles. An obstacle that the simulator knows about
returns beams on its faces; one that exists only as an RViz marker does not.

Writes a JSON verdict to the given path when lap 1 starts (or on Ctrl-C):
  PASS     - at least one obstacle returned scan hits and none was MISSING
  FAIL     - some obstacle was passed within --near metres, in view, with no hits
  UNKNOWN  - the car never came close enough to judge
"""

import argparse
import json
import math
from pathlib import Path
import signal

from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32


def yaw_of(q):
    return math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))


class ObstacleCheck(Node):
    def __init__(self, args):
        super().__init__('obstacle_check')
        self.args = args
        self.pose = None
        self.layouts = []          # one entry per distinct layout seen
        self.stats = {}            # (layout, index) -> dict
        self.scans = 0
        self.lap = 0
        self.done = False
        self.create_subscription(PoseArray, '/sim/obstacles', self.on_obstacles, 10)
        self.create_subscription(Odometry, args.odom, self.on_odom, 20)
        self.create_subscription(LaserScan, args.scan, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Int32, '/sim/lap_count', self.on_lap, 10)

    def on_obstacles(self, msg):
        layout = [(p.position.x, p.position.y, yaw_of(p.orientation)) for p in msg.poses]
        if not self.layouts or self.layouts[-1] != layout:
            self.layouts.append(layout)
            for i, (x, y, _) in enumerate(layout):
                self.stats[(len(self.layouts) - 1, i)] = dict(
                    x=round(x, 3), y=round(y, 3), max_hits=0, scans_with_hits=0,
                    closest_in_view=None)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_lap(self, msg):
        self.lap = msg.data
        if self.lap >= 1 and not self.done:
            self.finish('lap 1 reached')

    def on_scan(self, msg):
        if self.pose is None or not self.layouts or self.done:
            return
        self.scans += 1
        x, y, yaw = self.pose
        lx, ly = x + self.args.laser_offset * math.cos(yaw), y + self.args.laser_offset * math.sin(yaw)
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        ok = np.isfinite(ranges) & (ranges < msg.range_max - 1e-3)
        px = lx + ranges[ok] * np.cos(angles[ok] + yaw)
        py = ly + ranges[ok] * np.sin(angles[ok] + yaw)
        half = self.args.size / 2. + self.args.tolerance
        layout_id = len(self.layouts) - 1
        for i, (ox, oy, oth) in enumerate(self.layouts[-1]):
            dx, dy = px - ox, py - oy
            u = dx * math.cos(oth) + dy * math.sin(oth)
            v = -dx * math.sin(oth) + dy * math.cos(oth)
            hits = int(np.count_nonzero((np.abs(u) <= half) & (np.abs(v) <= half)))
            s = self.stats[(layout_id, i)]
            s['max_hits'] = max(s['max_hits'], hits)
            s['scans_with_hits'] += hits > 0
            bearing = math.atan2(oy - ly, ox - lx) - yaw
            bearing = math.atan2(math.sin(bearing), math.cos(bearing))
            dist = math.hypot(ox - lx, oy - ly)
            if msg.angle_min <= bearing <= msg.angle_max:
                if s['closest_in_view'] is None or dist < s['closest_in_view']:
                    s['closest_in_view'] = round(dist, 2)

    def verdict(self):
        rows = []
        for (layout, i), s in sorted(self.stats.items()):
            if s['scans_with_hits'] >= self.args.min_scans:
                state = 'SEEN'
            elif s['closest_in_view'] is not None and s['closest_in_view'] <= self.args.near:
                state = 'MISSING'
            else:
                state = 'NOT_REACHED'
            rows.append(dict(layout=layout, index=i, state=state, **s))
        if any(r['state'] == 'MISSING' for r in rows):
            overall = 'FAIL'
        elif any(r['state'] == 'SEEN' for r in rows):
            overall = 'PASS'
        else:
            overall = 'UNKNOWN'
        return overall, rows

    def finish(self, reason):
        self.done = True
        overall, rows = self.verdict()
        out = dict(result=overall, reason=reason, lap=self.lap, scans=self.scans,
                   layouts=len(self.layouts), obstacles=rows,
                   note='diagnostic only; GT pose used to project scans, never by the racer')
        self.args.output.parent.mkdir(parents=True, exist_ok=True)
        self.args.output.write_text(json.dumps(out, indent=2) + '\n')
        self.get_logger().info(f'obstacle check: {overall} ({reason}) -> {self.args.output}')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scan', default='/scan')
    parser.add_argument('--odom', default='/car_state/odom_GT')
    parser.add_argument('--laser-offset', type=float, default=0.27)
    parser.add_argument('--size', type=float, default=0.30, help='obstacle side length [m]')
    parser.add_argument('--tolerance', type=float, default=0.05)
    parser.add_argument('--near', type=float, default=4.0,
                        help='in view and closer than this with no hits means MISSING')
    parser.add_argument('--min-scans', type=int, default=3)
    args = parser.parse_args()
    rclpy.init()
    node = ObstacleCheck(args)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    if not node.done:
        node.finish('stopped before lap 1')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
