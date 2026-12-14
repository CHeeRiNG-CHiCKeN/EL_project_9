"""Scan localization, lateral lattice planning, and Ackermann tracking."""

import json
from collections import deque
from pathlib import Path
from time import monotonic

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path as PathMessage
import numpy as np
from PIL import Image
from numba import njit
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt, gaussian_filter, gaussian_filter1d, map_coordinates
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan
import yaml

from .mppi import ResidualMPPI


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
        self.axes = direction(np.array([self.yaw + np.pi / 2, self.yaw])) / self.resolution
        image = np.asarray(Image.open(path.parent / config['image']).convert('L'))[::-1]
        occupancy = image / 255 if config['negate'] else 1 - image / 255
        free = occupancy < config['free_thresh']
        self.clearance = distance_transform_edt(free) * self.resolution
        signed = self.clearance - distance_transform_edt(~free) * self.resolution
        # The raster boundary is between the first free and occupied cell centers.
        self.field = gaussian_filter(signed - np.sign(signed) * self.resolution / 2, 0.7)
        field = self.field
        self.gradient_y, self.gradient_x = np.gradient(field, self.resolution)

        self.empty_cloud = np.empty((0, 2))
        self.body_clearance(np.zeros((1, 2)), np.array([[1., 0.]]), np.arange(5.), None)

    def body_clearance(self, positions, directions, body, obstacles):
        shape = positions.shape[:-1]
        headings = np.broadcast_to(directions, positions.shape)
        cloud = self.empty_cloud if obstacles is None else obstacles.data
        wall, obstacle = body_distances(
            np.ascontiguousarray(positions.reshape(-1, 2)),
            headings.reshape(-1, 2).copy(), body, self.origin, self.axes,
            self.clearance, cloud)
        return np.minimum(wall, obstacle).reshape(shape), obstacle.reshape(shape)

    def pixels(self, points):
        delta = points - self.origin
        pixels = self.axes @ delta.reshape(-1, 2).T
        return pixels.reshape((2,) + points.shape[:-1]) - 0.5

    def distance(self, points):
        return map_coordinates(self.clearance, self.pixels(points), order=1, cval=0)


@njit(cache=True, inline='always')
def bilinear(grid, row, col):
    i, j = int(row), int(col)
    di, dj = row - i, col - j
    u = min(i + 1, grid.shape[0] - 1)
    v = min(j + 1, grid.shape[1] - 1)
    return ((1 - di) * ((1 - dj) * grid[i, j] + dj * grid[i, v])
            + di * ((1 - dj) * grid[u, j] + dj * grid[u, v]))


@njit(cache=True)
def body_distances(points, headings, body, origin, axes, grid, cloud):
    """Minimum wall and obstacle distances for each five-disc footprint."""
    walls = np.empty(len(points))
    obstacles = np.empty(len(points))
    spacing = body[1] - body[0]
    for i in range(len(points)):
        x, y = points[i]
        dx, dy = headings[i]
        wall = np.inf
        for offset in body:
            px = x + offset * dx - origin[0]
            py = y + offset * dy - origin[1]
            row = axes[0, 0] * px + axes[0, 1] * py - 0.5
            col = axes[1, 0] * px + axes[1, 1] * py - 0.5
            if not (0 <= row <= grid.shape[0]-1 and 0 <= col <= grid.shape[1]-1):
                wall = 0.
                break
            wall = min(wall, bilinear(grid, row, col))
        walls[i] = wall
        # Project onto the body axis. For evenly spaced discs, rounding
        # the projection gives the exact nearest disc for each return.
        closest = np.inf
        for ox, oy in cloud:
            rx, ry = ox - x, oy - y
            projection = rx * dx + ry * dy
            idx = int(np.rint((projection - body[0]) / spacing)) if spacing else 0
            offset = body[max(0, min(idx, len(body) - 1))]
            closest = min(closest, (rx - dx * offset)**2 + (ry - dy * offset)**2)
        obstacles[i] = np.sqrt(closest)
    return walls, obstacles


@njit(cache=True)
def scan_equations(points, pose, origin, axes, field, gradient_x, gradient_y, yaw):
    """Accumulate weighted scan-matching equations without per-ray allocations."""
    c, s = np.cos(pose[2]), np.sin(pose[2])
    cy, sy = np.cos(yaw), np.sin(yaw)
    hessian = np.diag(np.array([0.8, 0.8, 2.]))
    rhs = np.zeros(3)
    count = 0
    for px, py in points:
        dx, dy = c * px - s * py, s * px + c * py
        x, y = pose[0] + dx - origin[0], pose[1] + dy - origin[1]
        row = axes[0, 0] * x + axes[0, 1] * y - 0.5
        col = axes[1, 0] * x + axes[1, 1] * y - 0.5
        if not (0 <= row <= field.shape[0] - 1 and 0 <= col <= field.shape[1] - 1):
            continue
        residual = bilinear(field, row, col)
        if abs(residual) >= 0.22:
            continue
        count += 1
        gx = bilinear(gradient_x, row, col)
        gy = bilinear(gradient_y, row, col)
        ax, ay = cy * gx - sy * gy, sy * gx + cy * gy
        derivative = (ax, ay, dx * ay - dy * ax)
        weight = min(1., 0.045 / max(abs(residual), 0.001))
        for i in range(3):
            w = weight * derivative[i]
            rhs[i] -= w * residual
            for j in range(3):
                hessian[i, j] += w * derivative[j]
    return hessian, rhs, count


@njit(cache=True)
def fit_scan(points, initial, origin, axes, field, gx, gy, yaw):
    pose = initial.copy()
    for _ in range(8):
        hessian, rhs, count = scan_equations(points, pose, origin, axes, field, gx, gy, yaw)
        if count < max(30, len(points) * 0.35):
            return None
        step = np.linalg.solve(hessian, rhs)
        for j in range(3):
            bound = 0.05 if j == 2 else 0.10
            pose[j] += max(-bound, min(bound, step[j]))
        if step @ step < 1e-6:
            break
    return pose


class ScanLocalization:
    def __init__(self, track_map, initial_pose):
        self.map = track_map
        self.pose = np.array(initial_pose, dtype=float)
        self.velocity = np.zeros(3)
        self.stamp = None
        self.last_recovery = -np.inf
        # Set by reset(): the next scan is matched around an operator-given
        # pose (RViz 2D Pose Estimate), which may be off by a few decimetres.
        self.relocalize = False
        # Match the strided scan view supplied by on_scan.
        self.fit(np.zeros((8, 2))[::4], self.pose)

    def fit(self, points, initial):
        pose = fit_scan(points, initial, self.map.origin, self.map.axes, self.map.field,
                        self.map.gradient_x, self.map.gradient_y, self.map.yaw)
        if pose is None:
            return None
        if self.map.distance(pose[None, :2])[0] < 0.08:
            return None
        return pose

    def recover(self, points, center):
        offsets = np.array([(x, y, angle)
                            for x in np.arange(-0.8, 0.81, 0.20)
                            for y in np.arange(-0.8, 0.81, 0.20)
                            for angle in np.arange(-0.35, 0.36, 0.0875)])
        hypotheses = center + offsets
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

    def reset(self, pose):
        """Restart tracking from an externally supplied pose (/initialpose)."""
        self.pose = np.array(pose, dtype=float)
        self.velocity[:] = 0.
        self.stamp = None
        self.last_recovery = -np.inf
        self.relocalize = True

    def relocalize_at(self, points, stamp):
        pose = self.fit(points, self.pose)
        if pose is not None and (np.linalg.norm(pose[:2] - self.pose[:2]) > 1.0
                                 or abs(np.angle(np.exp(1j * (pose[2] - self.pose[2])))) > 0.5):
            pose = None
        if pose is None:
            pose = self.recover(points, self.pose)
        if pose is None:
            return False
        self.relocalize = False
        self.velocity[:] = 0.
        self.pose = pose
        self.stamp = stamp
        return True

    def update(self, points, stamp):
        if len(points) < 40:
            return False
        if self.relocalize:
            return self.relocalize_at(points, stamp)
        dt = 0 if self.stamp is None else stamp - self.stamp
        pose = self.fit(points, self.pose + self.velocity * np.clip(dt, 0, 0.08))
        if pose is None and 0.08 < dt < 0.20:
            pose = self.fit(points, self.pose + self.velocity * dt)
        interval = np.clip(dt, 0., 0.18)
        if pose is not None:
            if (np.linalg.norm(pose[:2] - self.pose[:2]) > 0.10 + 9.0 * interval
                    or abs(pose[2] - self.pose[2]) > 0.09 + 4.0 * interval):
                pose = None
        if pose is None:
            # The controller commands a stop while scans are unmatched.
            if dt < 0.25 or stamp - self.last_recovery < 0.15:
                return False
            self.last_recovery = stamp
            pose = self.recover(points, self.pose)
            if pose is None:
                # The car coasts while braking. Search ahead of the last
                # match as well, with a bounded heading extrapolation.
                center = self.pose + self.velocity * min(dt, 0.30)
                if np.linalg.norm(center[:2] - self.pose[:2]) > 0.35:
                    pose = self.recover(points, center)
            if pose is None:
                return False
            self.velocity[:] = 0.
            self.pose = pose
            self.stamp = stamp
            return True
        if 0.005 < dt < 0.20:
            measurement = (pose - self.pose) / dt
            self.velocity = 0.75 * self.velocity + 0.25 * np.clip(measurement, -10., 10.)
        else:
            self.velocity[:] = 0
        self.pose = pose
        self.stamp = stamp
        return True


@njit(cache=True)
def lattice_indices(costs, value, transitions):
    # Only three 8 cm cells in either direction are reachable per layer.
    rows, count = costs.shape
    parents = np.empty((rows, count), np.int64)
    length = 1
    for row in range(1, rows):
        new = np.full(count, np.inf)
        reachable = False
        for j in range(count):
            if not np.isfinite(costs[row, j]):
                continue
            best = np.inf
            for i in range(max(0, j - 3), min(count, j + 4)):
                edge = value[i] + transitions[i, j]
                if edge < best:
                    best = edge
                    parents[row, j] = i
            if np.isfinite(best):
                new[j] = best + costs[row, j]
                reachable = True
        if not reachable:
            break
        value = new
        length += 1
    j = np.argmin(value)
    if not np.isfinite(value[j]):
        return np.empty(0, np.int64)
    indices = np.empty(length, np.int64)
    indices[-1] = j
    for row in range(length - 1, 0, -1):
        indices[row - 1] = parents[row, indices[row]]
    return indices


class LatticePlanner:
    def __init__(self, track_map, filename, width, length, *, sprint=False):
        self.sprint = sprint
        self.exit_preview = 3.6 if sprint else 2.7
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
        lattice_indices(np.zeros((2, 2)), np.zeros(2), np.zeros((2, 2)))

    def plan(self, pose, obstacles):
        self.exit_line = None
        self.caution = False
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
        clearance, obstacle_clearance = self.map.body_clearance(
            grid, tangents[:, None, :], self.body, obstacles)
        costs = 0.23 * self.offsets**2 + 0.065 / np.maximum(clearance - self.radius + 0.04, 0.04)
        if obstacles is not None:
            # A tight turn cannot be followed by an immediate cut to the
            # inside. Prefer the outside gap if the exit center is blocked.
            incoming = self.route((arc - 2.1) % self.total, 1)
            turn = np.arctan2(incoming[:, 0] * tangents[:, 1] - incoming[:, 1] * tangents[:, 0],
                              np.sum(incoming * tangents, axis=1))
            center = len(self.offsets) // 2
            if self.sprint:
                # Only slow the approach for an obstructed switchback.
                self.caution = np.any((np.abs(turn) > 1.65) & (self.layers <= 4.5)
                                      & (obstacle_clearance[:, center] < 0.70))
            blocked = obstacle_clearance[:, center] < self.radius + 0.08
            sharp = blocked & (np.abs(turn) > 1.15)
            # Only prefer the outside for a centered obstruction. An
            # obstacle on the outside needs room for an earlier inside turn.
            left, right = obstacle_clearance[:, center + 4], obstacle_clearance[:, center - 4]
            # A skewed LiDAR return can make the inside look wider even
            # when the car cannot turn tightly enough to reach it. Check
            # the outside lane against both walls and sensed obstacles.
            # The lattice still enforces continuity through adjacent rows.
            outside = np.sign(turn[:, None]) * self.offsets <= -0.40
            outer_open = np.any(outside & (clearance >= self.radius + 0.02), axis=1)
            bias = np.sign(turn) * (left - right)
            outer_blocked = sharp & ((bias > 0.38) | (~outer_open & (bias > 0.12)))
            inside = turn[:, None] * self.offsets > 0.
            costs += 2.0 * (inside & (sharp & ~outer_blocked)[:, None])
            if np.any(outer_blocked):
                row = np.flatnonzero(outer_blocked)[0]
                start = max(0, row - 8)
                target = np.sign(turn[row]) * 0.48
                if self.layers[row] <= self.exit_preview:
                    self.exit_line = (centers[row] + target * normals[row],
                                      normals[row], np.sign(turn[row]))
                costs[start:row + 1] += 5.0 * (self.offsets - target)**2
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
        # Retry a blocked entry with one extra lattice cell. This only
        # changes the reference, never the footprint clearance threshold.
        error = abs(lateral - expected_step)
        entry_limit = 0.24 if np.any(np.isfinite(value) & (error <= 0.24)) else 0.32
        value[error > entry_limit] = np.inf
        indices = lattice_indices(costs, value, self.transitions)
        if len(indices) == 0:
            self.previous = None
            return None
        rows = np.arange(len(indices))
        self.previous = (arc[rows], self.offsets[indices])
        return grid[rows, indices], clearance[rows, indices], yaw_error


def sprint_speed(arc, heading, clearance, radius, curvature, yaw_error,
                 speed_cap, lateral_cap, brake, caution=False):
    """Backward braking envelope for the local path, in SI units."""
    gaps = np.maximum(0., clearance - radius)
    heading_smooth = gaussian_filter1d(heading, 1.25, mode='nearest')
    bend = np.abs(np.gradient(heading_smooth, (arc[1:] + arc[:-1]) * 0.5))
    lat = np.minimum(lateral_cap, 8.2 + 12. * gaps)
    bend_limit = np.sqrt(lat / np.maximum(bend, 0.035))
    corridor = 3.05 + 8.5 * gaps
    limits = np.minimum(bend_limit, corridor)
    predicted = np.sqrt(limits[1:]**2 + 2. * brake * arc[1:-1])
    lateral = min(lateral_cap, 8.2 + 12. * gaps[:3].min())
    desired = min(speed_cap, predicted.min(), np.sqrt(lateral / max(abs(curvature), 0.035)),
                  np.sqrt(12.0 * max(0., arc[-1] - 0.55)))
    tight = np.flatnonzero(gaps < 0.30)
    if len(tight):
        room = np.maximum(0., arc[1:][tight] - 0.70)
        local = 2.7 + 6.2 * gaps[tight]
        desired = min(desired, np.sqrt(local**2 + 11.0 * room).min())
    if caution:
        desired = min(desired, 3.65, 1.55 + 5.6 * gaps[:6].min(), np.sqrt(4.0 / max(abs(curvature), 0.04)))
        lateral = min(lateral, 4.8)
    if abs(yaw_error) > 0.40:
        desired = min(desired, np.interp(abs(yaw_error), [.40,.6,.9], [4.,2.5,1.25]))
    return desired, lateral


class Racer(Node):
    def __init__(self):
        super().__init__('berlin_fast')
        self.declare_parameters('', [
            ('map_file', ''), ('route_file', ''), ('initial_pose', [0., 0., 0.]),
            ('scan_topic', '/scan'), ('drive_topic', '/drive'), ('laser_offset', 0.27),
            ('wheelbase', 0.33), ('rear_axle', 0.17145), ('width', 0.2032), ('length', 0.58),
            ('controller', 'mppi'), ('profile', 'sprint'),
            ('open_speed', 7.05), ('open_lateral_accel', 14.2), ('open_brake', 8.6),
        ])
        param = lambda name: self.get_parameter(name).value
        controller = param('controller')
        profile = param('profile')
        if profile not in ('stable', 'sprint') or (profile == 'sprint' and controller != 'mppi'):
            raise ValueError('Choose stable or sprint. Sprint requires MPPI.')
        self.sprint = profile == 'sprint'
        if controller not in ('mppi', 'pure_pursuit'):
            raise ValueError(f'Unknown controller: {controller}')
        self.map = TrackMap(param('map_file'))
        self.localization = ScanLocalization(self.map, param('initial_pose'))
        self.planner = LatticePlanner(self.map, param('route_file'), param('width'), param('length'),
                                      sprint=self.sprint)
        self.laser_offset = param('laser_offset')
        self.wheelbase = param('wheelbase')
        self.mppi = (ResidualMPPI(self.map, self.wheelbase, param('rear_axle'),
                                  param('width'), param('length'), self.laser_offset, sprint=self.sprint)
                     if controller == 'mppi' else None)
        if self.mppi is not None:
            self.mppi.warmup()
        self.get_logger().info(f'Controller: {controller}, profile={profile}')
        self.open_speed = param('open_speed')
        self.open_lateral_accel = param('open_lateral_accel')
        self.open_brake = param('open_brake')
        self.drive = self.create_publisher(AckermannDriveStamped, param('drive_topic'), 1)
        self.pose_view = self.create_publisher(PoseStamped, '/berlin/pose', 1)
        self.path_view = self.create_publisher(PathMessage, '/berlin/path', 1)
        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, param('scan_topic'), self.on_scan, scan_qos)
        # Restart after a collision: the operator moves the car with RViz
        # 2D Pose Estimate, which the simulator and this node both receive.
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.ignore_scans_before = -np.inf
        self.create_timer(0.10, self.watchdog)
        self.obstacles = deque()
        self.scan_geometry = None
        self.last_scan = -np.inf
        self.last_command = monotonic()
        self.start = None
        self.last_log = monotonic()
        self.steer = 0.

    def command(self, speed, steer):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = max(0., float(speed))
        msg.drive.steering_angle = float(steer)
        self.drive.publish(msg)
        self.last_command = monotonic()

    def watchdog(self):
        if monotonic() - self.last_command > 0.18:
            self.command(0., self.steer)

    def on_initialpose(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = np.arctan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))
        pose = (p.position.x, p.position.y, yaw)
        self.localization.reset(pose)
        if self.mppi is not None:
            self.mppi.reset()
        self.planner.previous = None
        self.obstacles.clear()
        self.steer = 0.
        self.start = None          # hold still for 1 s after the first match, as at launch
        # Scans already in flight were taken at the old position.
        now = self.get_clock().now().nanoseconds * 1e-9
        self.ignore_scans_before = now + 0.10
        self.command(0., 0.)
        self.get_logger().info(f'/initialpose: restart at x={pose[0]:.2f} y={pose[1]:.2f} '
                               f'yaw={pose[2]:.2f}')

    def on_scan(self, scan):
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if stamp < self.ignore_scans_before:
            self.command(0., 0.)
            return
        if stamp - self.last_scan < 0.028:
            return
        scan_dt = stamp - self.last_scan
        self.last_scan = stamp
        tick = monotonic()
        ranges = np.asarray(scan.ranges)
        geometry = (len(ranges), scan.angle_min, scan.angle_increment)
        if geometry != self.scan_geometry:
            self.scan_rays = direction(scan.angle_min + np.arange(len(ranges)) * scan.angle_increment)
            self.scan_geometry = geometry
        valid = np.isfinite(ranges) & (ranges > 0.03) & (ranges < min(scan.range_max - 0.1, 13.))
        rays = self.scan_rays[valid]
        points = ranges[valid, None] * rays + [self.laser_offset, 0.]
        if not self.localization.update(points[::4], stamp):
            self.diagnostic(f'localization unavailable scan_gap={stamp - (self.localization.stamp or stamp):.3f}')
            if self.mppi is not None:
                self.mppi.reset()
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
            # Treat each pair of cell indices as a single key. Keep the
            # first return in each cell, as in unique(..., axis=0).
            cells = np.ascontiguousarray(np.floor(cloud / 0.035).astype(np.int32))
            _, keep = np.unique(cells.view(np.int64), return_index=True)
            cloud = cloud[keep]
        obstacles = cKDTree(cloud) if len(cloud) else None
        plan = self.planner.plan(pose, obstacles)
        if plan is None or len(plan[0]) < 3:
            self.diagnostic(f'no path x={pose[0]:.2f} y={pose[1]:.2f} hits={len(cloud)} speed={speed:.2f}')
            if self.mppi is not None:
                self.mppi.reset()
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
        nominal = np.clip(np.arctan(self.wheelbase * curvature), -0.418, 0.418)
        heading = np.unwrap(np.arctan2(np.diff(path[:, 1]), np.diff(path[:, 0])))
        near_clearance = clearance[:max(3, int(speed / 0.6))].min()
        if self.sprint:
            desired, lateral = sprint_speed(
                arc, heading, clearance, self.planner.radius, curvature, yaw_error,
                self.open_speed, self.open_lateral_accel, self.open_brake, self.planner.caution)
        else:
            turns = np.abs(heading[2:] - heading[:-2]) / np.maximum(arc[3:] - arc[1:-2], 0.25)
            turn_limit = np.min(np.sqrt(4.4 / np.maximum(turns, 0.04) + 7.0 * arc[1:-2]))
            desired = min(5.6, turn_limit, np.sqrt(3.8 / max(abs(curvature), 0.04)),
                          1.48 + 5.6 * max(0., near_clearance - self.planner.radius),
                          np.sqrt(5.0 * max(0., arc[-1] - 0.48)))
            # Retain the shorter, slower avoidance envelope when clearance is tight.
            # In open space, filter lattice quantization out of the curvature estimate
            # and brake for the strongest upcoming turn before entering it.
            open_track = len(path) >= 8 and near_clearance > 0.50 and abs(yaw_error) < 0.29
            if open_track:
                filtered_heading = gaussian_filter1d(heading, 1.40, mode='nearest')
                signed_turn = np.gradient(filtered_heading, (arc[1:] + arc[:-1]) / 2.)
                lateral_limit = np.sqrt(self.open_lateral_accel / np.maximum(abs(signed_turn), 0.035))
                open_limit = np.minimum(lateral_limit[1:], 2.1 + 6.4 * np.maximum(
                    clearance[1:] - self.planner.radius, 0.))
                predicted = np.sqrt(open_limit**2 + 2.0 * self.open_brake * arc[1:-1])
                desired = min(self.open_speed, predicted.min(),
                              np.sqrt(self.open_lateral_accel / max(abs(curvature), 0.04)),
                              np.sqrt(6.8 * max(0., arc[-1] - 0.55)))
            if abs(yaw_error) > 0.45:
                desired = min(desired, 1.25)
            lateral = self.open_lateral_accel if open_track else 4.8
        if self.mppi is not None and self.planner.exit_line is not None:
            # The smallest rear-axle turn reaches the exit tangent after
            # R * (1 - cos(delta_yaw)) metres along the exit normal.
            point, normal, side = self.planner.exit_line
            alignment = direction(pose[2]) @ np.array([normal[1], -normal[0]])
            available = side * ((rear - point) @ normal)
            required = self.wheelbase / np.tan(0.418) * (1. - alignment)
            if alignment < 0.85 and available <= required + (0.28 if self.sprint else 0.12):
                nominal = 0.418 * side
                desired = min(desired, 1.85)
        if stamp - self.start < 1.0:
            desired = 0.
        if self.mppi is not None and desired > 0.:
            start = monotonic()
            desired, steer = self.mppi.command(pose, speed, self.steer, nominal, desired,
                                               path, arc, obstacles, stamp,
                                               lateral)
            control_status = f' mppi_ms={(monotonic() - start) * 1000:.1f} margin={self.mppi.clearance:.2f}'
        else:
            steer = nominal
            control_status = ''
        self.steer = steer
        self.command(desired, steer)
        self.visualize(scan.header.stamp, pose, path)
        self.diagnostic(f'x={pose[0]:.2f} y={pose[1]:.2f} yaw={pose[2]:.2f} speed={speed:.2f} '
                        f'cmd={desired:.2f} steer={self.steer:.2f} hits={len(cloud)} '
                        f'path={arc[-1]:.2f} clearance={near_clearance:.2f}{control_status} '
                        f'scan_dt={scan_dt:.3f} control_ms={(monotonic()-tick)*1000:.1f}')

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
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
