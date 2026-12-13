"""Scan localization, lateral lattice planning, and Ackermann tracking."""

import json
from collections import deque
from pathlib import Path
from time import monotonic

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMessage
import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt, gaussian_filter, map_coordinates
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan
import yaml


def direction(yaw):
    return np.stack((np.cos(yaw), np.sin(yaw)), axis=-1)


def transform(points, pose):
    forward = direction(pose[2])
    left = np.array([-forward[1], forward[0]])
    return pose[:2] + points[:, :1] * forward + points[:, 1:] * left


class TrackMap:
    def __init__(self, filename):
        path = Path(filename)
        config = yaml.safe_load(path.read_text())
        self.resolution = config['resolution']
        self.origin = np.asarray(config['origin'][:2])
        self.yaw = config['origin'][2]
        image = np.asarray(Image.open(path.parent / config['image']).convert('L'))[::-1]
        occupancy = image / 255 if config['negate'] else 1 - image / 255
        free = occupancy < config['free_thresh']
        self.clearance = distance_transform_edt(free) * self.resolution
        signed = self.clearance - distance_transform_edt(~free) * self.resolution
        # The raster boundary is between the first free and occupied cell centers.
        self.field = gaussian_filter(signed - np.sign(signed) * self.resolution / 2, 0.7)
        field = self.field
        self.gradient_y, self.gradient_x = np.gradient(field, self.resolution)

    def pixels(self, points):
        delta = points - self.origin
        forward = direction(self.yaw)
        left = np.array([-forward[1], forward[0]])
        return np.stack((delta @ left, delta @ forward)) / self.resolution - 0.5

    def distance(self, points):
        return map_coordinates(self.clearance, self.pixels(points), order=1, cval=0)


class ScanLocalization:
    def __init__(self, track_map, initial_pose):
        self.map = track_map
        self.pose = np.array(initial_pose, dtype=float)
        self.velocity = np.zeros(3)
        self.stamp = None
        self.last_recovery = -np.inf

    def fit(self, points, initial):
        pose = initial.copy()
        for _ in range(8):
            world = transform(points, pose)
            pixels = self.map.pixels(world)
            residual = map_coordinates(self.map.field, pixels, order=1, cval=-1)
            inliers = abs(residual) < 0.22
            if np.count_nonzero(inliers) < max(30, len(points) * 0.35):
                return None
            pixels = pixels[:, inliers]
            gradients = np.column_stack([
                map_coordinates(grid, pixels, order=1)
                for grid in (self.map.gradient_x, self.map.gradient_y)
            ])
            gradients = transform(gradients, np.array([0., 0., self.map.yaw]))
            arm = world[inliers] - pose[:2]
            derivative = np.column_stack((gradients, np.sum(
                gradients * np.column_stack((-arm[:, 1], arm[:, 0])), axis=1)))
            residual = residual[inliers]
            weights = np.minimum(1., 0.045 / np.maximum(abs(residual), 0.001))
            weighted = derivative.T * weights
            step = np.linalg.solve(weighted @ derivative + np.diag([0.8, 0.8, 2.]),
                                   -weighted @ residual)
            pose += np.clip(step, [-0.10, -0.10, -0.05], [0.10, 0.10, 0.05])
            if np.linalg.norm(step) < 0.001:
                break
        if self.map.distance(pose[None, :2])[0] < 0.08:
            return None
        return pose

    def recover(self, points):
        offsets = np.array([(x, y, angle)
                            for x in np.arange(-0.8, 0.81, 0.20)
                            for y in np.arange(-0.8, 0.81, 0.20)
                            for angle in np.arange(-0.35, 0.36, 0.0875)])
        hypotheses = self.pose + offsets
        hypotheses = hypotheses[self.map.distance(hypotheses[:, :2]) > 0.09]
        sample = points[::3]
        angles = direction(hypotheses[:, 2])
        left = angles[:, ::-1] * [-1., 1.]
        world = (hypotheses[:, None, :2] + sample[None, :, :1] * angles[:, None, :]
                 + sample[None, :, 1:] * left[:, None, :])
        error = abs(map_coordinates(self.map.field, self.map.pixels(world), order=1, cval=-1))
        scores = np.minimum(error, 0.23).mean(axis=1)
        scores += 0.015 * np.linalg.norm(hypotheses[:, :2] - self.pose[:2], axis=1)
        for index in np.argsort(scores)[:4]:
            if scores[index] < 0.14:
                pose = self.fit(points, hypotheses[index])
                if pose is not None:
                    return pose
        return None

    def update(self, points, stamp):
        if len(points) < 40:
            return False
        dt = 0 if self.stamp is None else stamp - self.stamp
        pose = self.fit(points, self.pose + self.velocity * np.clip(dt, 0, 0.08))
        interval = np.clip(dt, 0., 0.10)
        if pose is not None:
            if (np.linalg.norm(pose[:2] - self.pose[:2]) > 0.10 + 6.0 * interval
                    or abs(pose[2] - self.pose[2]) > 0.09 + 4.0 * interval):
                pose = None
        if pose is None:
            # The controller commands a stop while scans are unmatched.
            if dt < 0.25 or stamp - self.last_recovery < 0.15:
                return False
            self.last_recovery = stamp
            pose = self.recover(points)
            if pose is None:
                return False
            self.velocity[:] = 0.
            self.pose = pose
            self.stamp = stamp
            return True
        if 0.005 < dt < 0.20:
            measurement = (pose - self.pose) / dt
            self.velocity = 0.75 * self.velocity + 0.25 * np.clip(measurement, -7., 7.)
        else:
            self.velocity[:] = 0
        self.pose = pose
        self.stamp = stamp
        return True


class LatticePlanner:
    def __init__(self, track_map, filename, width, length):
        self.map = track_map
        route = json.loads(Path(filename).read_text())['centerline_waypoints']['wpnts']
        points = np.array([(row['x_m'], row['y_m']) for row in route])
        if np.linalg.norm(points[0] - points[-1]) < 0.001:
            points = points[:-1]
        points = np.vstack((points, points[0]))
        arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        self.route = CubicSpline(arc, points, bc_type='periodic')
        self.arc = arc[:-1]
        self.total = arc[-1]
        self.nearest = cKDTree(points[:-1])
        self.offsets = np.arange(-28, 29) * 0.08
        self.step = 0.30
        self.layers = np.arange(1, 24) * self.step
        self.body = np.linspace(-length / 2 + width / 2, length / 2 - width / 2, 5)
        self.radius = width / 2 + 0.085
        delta = abs(self.offsets[:, None] - self.offsets)
        self.transitions = np.where(delta <= 0.241, 2.0 * delta + 8 * delta**2, np.inf)
        self.previous = None

    def plan(self, pose, obstacles):
        _, nearest = self.nearest.query(pose[:2])
        s = self.arc[nearest]
        tangent = self.route(s, 1)
        tangent /= np.linalg.norm(tangent)
        s += (pose[:2] - self.route(s)) @ tangent
        s %= self.total
        origin = self.route(s)
        initial = np.cross(tangent, pose[:2] - origin)
        arc = (s + self.layers) % self.total
        centers = self.route(arc)
        tangents = self.route(arc, 1)
        tangents /= np.linalg.norm(tangents, axis=1, keepdims=True)
        normals = np.column_stack((-tangents[:, 1], tangents[:, 0]))
        grid = centers[:, None, :] + normals[:, None, :] * self.offsets[None, :, None]
        footprint = grid[:, :, None, :] + tangents[:, None, None, :] * self.body[None, None, :, None]
        clearance = self.map.distance(footprint).min(axis=-1)
        if len(obstacles):
            obstacle_clearance = cKDTree(obstacles).query(footprint)[0].min(axis=-1)
            clearance = np.minimum(clearance, obstacle_clearance)
        costs = 0.23 * self.offsets**2 + 0.065 / np.maximum(clearance - self.radius + 0.04, 0.04)
        if self.previous is not None:
            previous_arc, previous_offsets = self.previous
            delta = (previous_arc - s) % self.total
            keep = delta < self.layers[-1] + 0.5
            if np.count_nonzero(keep) > 3:
                expected = np.interp(self.layers, delta[keep], previous_offsets[keep])
                costs += 0.28 * (self.offsets[None, :] - expected[:, None])**2
        costs[clearance < self.radius] = np.inf
        lateral = self.offsets - initial
        yaw_error = np.arctan2(np.cross(tangent, direction(pose[2])), tangent @ direction(pose[2]))
        expected_step = np.clip(np.tan(np.clip(yaw_error, -0.9, 0.9)) * self.step, -0.33, 0.33)
        value = costs[0] + 12 * (lateral - expected_step)**2
        value[abs(lateral - expected_step) > 0.24] = np.inf
        parents = []
        for row in costs[1:]:
            edges = value[:, None] + self.transitions
            parent = np.argmin(edges, axis=0)
            next_value = edges[parent, np.arange(len(self.offsets))] + row
            if not np.any(np.isfinite(next_value)):
                break
            value = next_value
            parents.append(parent)
        if not np.any(np.isfinite(value)):
            self.previous = None
            return None
        indices = [int(np.argmin(value))]
        for parent in reversed(parents):
            indices.append(parent[indices[-1]])
        indices.reverse()
        rows = np.arange(len(indices))
        self.previous = (arc[rows], self.offsets[indices])
        return grid[rows, indices], clearance[rows, indices], yaw_error


class Racer(Node):
    def __init__(self):
        super().__init__('berlin_racer')
        self.declare_parameters('', [
            ('map_file', ''), ('route_file', ''), ('initial_pose', [0., 0., 0.]),
            ('scan_topic', '/scan'), ('drive_topic', '/drive'), ('laser_offset', 0.27),
            ('wheelbase', 0.33), ('width', 0.2032), ('length', 0.58),
        ])
        param = lambda name: self.get_parameter(name).value
        self.map = TrackMap(param('map_file'))
        self.localization = ScanLocalization(self.map, param('initial_pose'))
        self.planner = LatticePlanner(self.map, param('route_file'), param('width'), param('length'))
        self.laser_offset = param('laser_offset')
        self.wheelbase = param('wheelbase')
        self.drive = self.create_publisher(AckermannDriveStamped, param('drive_topic'), 1)
        self.pose_view = self.create_publisher(PoseStamped, '/berlin/pose', 1)
        self.path_view = self.create_publisher(PathMessage, '/berlin/path', 1)
        self.create_subscription(LaserScan, param('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.10, self.watchdog)
        self.obstacles = deque()
        self.last_scan = -np.inf
        self.last_command = monotonic()
        self.start = None
        self.last_log = monotonic()
        self.steer = 0.

    def command(self, speed, steer):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        self.drive.publish(msg)
        self.last_command = monotonic()

    def watchdog(self):
        if monotonic() - self.last_command > 0.18:
            self.command(0., self.steer)

    def on_scan(self, scan):
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if stamp - self.last_scan < 0.028:
            return
        self.last_scan = stamp
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > 0.03) & (ranges < min(scan.range_max - 0.1, 13.))
        rays = direction(angles[valid])
        points = ranges[valid, None] * rays + [self.laser_offset, 0.]
        if not self.localization.update(points[::4], stamp):
            self.diagnostic('localization unavailable')
            self.command(0., self.steer)
            return
        pose = self.localization.pose
        if self.start is None:
            self.start = stamp
        speed = max(0., self.localization.velocity[:2] @ direction(pose[2]))
        hits = transform(points, pose)
        foreground = self.map.distance(hits) > 0.14
        # Add a thin layer behind the visible surface and retain recent hits
        # while the sensor passes the object.
        shadow = transform(points[foreground] + 0.09 * rays[foreground], pose)
        self.obstacles.append((stamp, np.vstack((hits[foreground], shadow))))
        while stamp - self.obstacles[0][0] > 0.22:
            self.obstacles.popleft()
        cloud = np.vstack([entry[1] for entry in self.obstacles])
        if len(cloud):
            _, keep = np.unique(np.floor(cloud / 0.035).astype(int), axis=0, return_index=True)
            cloud = cloud[keep]
        plan = self.planner.plan(pose, cloud)
        if plan is None or len(plan[0]) < 3:
            self.diagnostic(f'no path x={pose[0]:.2f} y={pose[1]:.2f} hits={len(cloud)} speed={speed:.2f}')
            self.command(0., self.steer)
            self.visualize(scan.header.stamp, pose, [])
            return

        path, clearance, yaw_error = plan
        rear = pose[:2] - 0.16 * direction(pose[2])
        path = np.vstack((pose[:2], path))
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        target_distance = min(arc[-1], 0.55 + 0.16 * speed)
        target = np.array([np.interp(target_distance, arc, axis) for axis in path.T])
        delta = target - rear
        curvature = 2 * np.cross(direction(pose[2]), delta) / (delta @ delta)
        self.steer = np.clip(np.arctan(self.wheelbase * curvature), -0.418, 0.418)
        heading = np.unwrap(np.arctan2(np.diff(path[:, 1]), np.diff(path[:, 0])))
        turns = np.abs(heading[2:] - heading[:-2]) / np.maximum(arc[3:] - arc[1:-2], 0.25)
        turn_limit = np.min(np.sqrt(3.7 / np.maximum(turns, 0.04) + 6.0 * arc[1:-2]))
        near_clearance = clearance[:max(3, int(speed / 0.6))].min()
        desired = min(5.2, turn_limit, np.sqrt(3.2 / max(abs(curvature), 0.04)),
                      1.35 + 5.0 * max(0., near_clearance - self.planner.radius),
                      np.sqrt(5.0 * max(0., arc[-1] - 0.48)))
        if abs(yaw_error) > 0.45:
            desired = min(desired, 1.25)
        if stamp - self.start < 1.0:
            desired = 0.
        self.command(desired, self.steer)
        self.visualize(scan.header.stamp, pose, path)
        self.diagnostic(f'x={pose[0]:.2f} y={pose[1]:.2f} yaw={pose[2]:.2f} speed={speed:.2f} '
                        f'cmd={desired:.2f} steer={self.steer:.2f} hits={len(cloud)} '
                        f'path={arc[-1]:.2f} clearance={near_clearance:.2f}')

    def visualize(self, stamp, pose, path):
        if self.pose_view.get_subscription_count():
            estimate = PoseStamped()
            estimate.header.frame_id = 'map'
            estimate.header.stamp = stamp
            estimate.pose.position.x, estimate.pose.position.y = map(float, pose[:2])
            estimate.pose.orientation.z = float(np.sin(pose[2] / 2))
            estimate.pose.orientation.w = float(np.cos(pose[2] / 2))
            self.pose_view.publish(estimate)
        if self.path_view.get_subscription_count():
            message = PathMessage()
            message.header.frame_id = 'map'
            message.header.stamp = stamp
            for x, y in path:
                waypoint = PoseStamped()
                waypoint.header = message.header
                waypoint.pose.orientation.w = 1.
                waypoint.pose.position.x = float(x)
                waypoint.pose.position.y = float(y)
                message.poses.append(waypoint)
            self.path_view.publish(message)

    def diagnostic(self, message):
        now = monotonic()
        if now - self.last_log > 0.45:
            self.get_logger().info(message)
            self.last_log = now


def main():
    rclpy.init()
    node = Racer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
