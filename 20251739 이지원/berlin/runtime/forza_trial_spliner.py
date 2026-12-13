import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult, ParameterType
from rclpy.parameter import Parameter

from f110_msgs.msg import Obstacle, ObstacleArray, OTWpntArray, Wpnt, WpntArray
from geometry_msgs.msg import PointStamped, Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np
import time
from copy import deepcopy
from itertools import product
from typing import List, Any, Tuple
from scipy.interpolate import InterpolatedUnivariateSpline as Spline, CubicSpline
from frenet_conversion.frenet_converter import FrenetConverter


def smooth_offset(knots, offsets, query, slopes=None):
    """Quintic joins with zero second derivatives at the control points.

    Zero endpoint slopes give monotone transitions between plateaus. A supplied
    measured entry slope may overshoot; the full candidate must still pass the
    obstacle, wall and steering-curvature checks below.
    """
    knots, offsets = np.asarray(knots), np.asarray(offsets)
    query = np.asarray(query)
    index = np.clip(np.searchsorted(knots, query, side='right') - 1, 0, len(knots)-2)
    u = np.clip((query-knots[index]) / (knots[index+1]-knots[index]), 0.0, 1.0)
    blend = u**3 * (10.0 + u * (-15.0 + 6.0*u))
    result = offsets[index] + (offsets[index+1]-offsets[index]) * blend
    if slopes is not None:
        slopes = np.asarray(slopes)
        length = knots[index+1]-knots[index]
        h10 = u-6*u**3+8*u**4-3*u**5
        h11 = -4*u**3+7*u**4-3*u**5
        result = result + length*(slopes[index]*h10+slopes[index+1]*h11)
    return result


def measured_entry(stations, offsets, cur_s, cur_d, track_length, fade=1.0):
    """Keep the baseline maneuver ahead; match its entry to measured position."""
    relative=(np.asarray(stations)-cur_s+track_length/2)%track_length-track_length/2
    order=np.argsort(relative)
    reference=np.interp(0.,relative[order],np.asarray(offsets)[order])
    u=np.clip(relative/fade,0.,1.)
    blend=1.-10.*u**3+15.*u**4-6.*u**5
    corrected=np.asarray(offsets)+(cur_d-reference)*blend
    keep=relative>=-.2
    return np.asarray(stations)[keep],corrected[keep]


def trajectory_speed_profile(xy, reference_speed, lateral_accel=5.0,
                             acceleration=3.0, braking=4.5):
    """Limit speed on the actual Cartesian path and brake before its bends.

    Limits are tuning assumptions, not measured tire/vehicle capabilities.
    Reference speed already contains speed_scaler; never increase it here.
    Three-point curvature avoids unstable derivatives of near-duplicate s nodes.
    """
    xy = np.asarray(xy, dtype=float)
    speed = np.asarray(reference_speed, dtype=float).copy()
    if (xy.shape != (2, len(speed)) or len(speed) < 3 or
            not np.all(np.isfinite(xy)) or not np.all(np.isfinite(speed)) or
            np.any(speed < 0) or min(lateral_accel, acceleration, braking) <= 0):
        raise ValueError('Invalid path or speed-profile limits')
    delta = np.diff(xy, axis=1)
    ds = np.linalg.norm(delta, axis=0)
    arc = np.r_[0.0, np.cumsum(ds)]
    if arc[-1] <= 1e-6:
        raise ValueError('Degenerate path')
    # At least 5 cm between curvature samples. The source includes close global
    # and obstacle breakpoints; directly differentiating those amplifies noise.
    sample_arc = np.linspace(0.0, arc[-1], max(3, int(arc[-1]/0.05)+1))
    distinct = np.r_[True, np.diff(arc) > 1e-8]
    sample_xy = CubicSpline(arc[distinct], xy[:, distinct], axis=1)(sample_arc)
    a, b = np.diff(sample_xy, axis=1)[:, :-1], np.diff(sample_xy, axis=1)[:, 1:]
    denominator = np.linalg.norm(a, axis=0) * np.linalg.norm(b, axis=0) * np.linalg.norm(a+b, axis=0)
    middle = 2.0*(a[0]*b[1]-a[1]*b[0])/np.maximum(denominator, 1e-10)
    sample_k = np.r_[middle[0], middle, middle[-1]]
    curvature = np.interp(arc, sample_arc, sample_k)
    # Do not interpolate away a narrow curvature peak when mapping to samples.
    sample_limit = np.sqrt(lateral_accel / np.maximum(np.abs(sample_k), 1e-4))
    for i in range(len(ds)):
        lo = max(0, np.searchsorted(sample_arc, arc[i], side='right')-1)
        hi = min(len(sample_arc), np.searchsorted(sample_arc, arc[i+1], side='left')+1)
        cap = float(np.min(sample_limit[lo:hi]))
        speed[i:i+2] = np.minimum(speed[i:i+2], cap)
    for i in range(len(speed)-2, -1, -1):
        speed[i] = min(speed[i], np.sqrt(speed[i+1]**2 + 2.0*braking*ds[i]))
    for i in range(1, len(speed)):
        speed[i] = min(speed[i], np.sqrt(speed[i-1]**2 + 2.0*acceleration*ds[i-1]))
    return speed, curvature, ds


def corridor_offsets(query, seed, track_s, track_left, track_right,
                     track_length, cur_s, cur_d, start_slope, finish,
                     selected, sides, wall_margin, padding, spacing=0.15):
    """Fit a bounded lateral corridor; geometry/dynamics are checked by caller.

    The finite-iteration fit is only a candidate, never an optimizer success
    assertion. A failed feasibility or downstream steering check rejects it.
    """
    from scipy.optimize import minimize
    grid = np.arange(0.0, np.ceil(finish / spacing) * spacing + spacing / 2, spacing)
    if len(grid) < 4:
        return None
    s = (cur_s + grid) % track_length
    # Keep a small interpolation reserve; the dense final check is unchanged.
    lower = -np.interp(s, track_s, np.abs(track_right), period=track_length) + wall_margin + 0.005
    upper = np.interp(s, track_s, np.abs(track_left), period=track_length) - wall_margin - 0.005
    # Expand by one grid cell so interpolation cannot skip obstacle faces.
    for obstacle, side in zip(selected, sides):
        active = ((grid >= obstacle['start'] - spacing)
                  & (grid <= obstacle['end'] + spacing))
        if side == 'left':
            lower[active] = np.maximum(lower[active], obstacle['left'] + padding + 0.05)
        else:
            upper[active] = np.minimum(upper[active], obstacle['right'] - padding - 0.05)
    anchors = [(0, cur_d), (1, cur_d + spacing * start_slope), (-2, 0.0), (-1, 0.0)]
    for index, value in anchors:
        if not lower[index] <= value <= upper[index]:
            return None
        lower[index] = upper[index] = value
    if np.any(lower > upper):
        return None

    def objective(offset):
        first, second = np.diff(offset), np.diff(offset, 2)
        cost = second @ second + 0.001 * (first @ first) + 0.00002 * (offset @ offset)
        gradient = 0.00004 * offset
        gradient[:-1] -= 0.002 * first
        gradient[1:] += 0.002 * first
        gradient[:-2] += 2 * second
        gradient[1:-1] -= 4 * second
        gradient[2:] += 2 * second
        return cost, gradient

    initial = np.clip(np.interp(grid, query, seed), lower, upper)
    result = minimize(objective, initial, jac=True, method='L-BFGS-B',
                      bounds=list(zip(lower, upper)),
                      options={'maxiter': 180, 'maxcor': 20, 'ftol': 1e-12, 'gtol': 1e-8})
    if not np.isfinite(result.x).all():
        return None
    fitted = CubicSpline(grid, result.x, bc_type=((1, start_slope), (1, 0.0)))(query)
    past = query < 0
    fitted[past] = cur_d + query[past] * start_slope
    return fitted


def build_avoidance_candidates(obstacles, cur_s, cur_d, track_s, track_left,
                               track_right, track_length, lookahead=10.0,
                               approach=4.0, departure=4.0, clearance=0.55,
                               lateral_band=0.85, wall_margin=0.25,
                               half_width=0.155, lateral_margin=0.05,
                               longitudinal_margin=0.35,
                               minimum_obstacle_size=0.0,
                               adaptive_clearance=False,
                               anchor_start=False, start_slope=0.0,
                               corridor_optimization=False):
    """Enumerate at most eight paths; reject collisions before selecting one.

    Obstacle s/d extents come from perception, not just the obstacle centers.
    The expanded Frenet boxes approximate the vehicle footprint. This is a
    geometric screen, not a guarantee about tracking error or vehicle dynamics.
    All nearby obstacles are checked, including ones not chosen as spline knots.
    """
    if track_length <= 0 or len(track_s) < 2:
        return []
    nearby = []
    for obs in obstacles:
        values = [obs.s_center, obs.s_start, obs.s_end, obs.d_left, obs.d_right]
        if not np.all(np.isfinite(values)):
            # Malformed obstacle data must not silently become a valid path.
            return []
        center = (obs.s_center - cur_s) % track_length
        if center > track_length / 2:
            center -= track_length
        extent = (obs.s_end - obs.s_start) % track_length
        if extent >= track_length / 2:
            return []
        extent = max(extent, minimum_obstacle_size)
        start = center - extent / 2 - longitudinal_margin
        end = center + extent / 2 + longitudinal_margin
        if end < -longitudinal_margin or start > lookahead + departure:
            continue
        lateral_center = (obs.d_left + obs.d_right) / 2
        lateral_extent = max(abs(obs.d_left-obs.d_right), minimum_obstacle_size)
        nearby.append(dict(start=start, end=end, center=center,
                           left=lateral_center+lateral_extent/2,
                           right=lateral_center-lateral_extent/2))
    padding = half_width + lateral_margin
    band = max(lateral_band, padding)
    selected = sorted(
        [o for o in nearby if o['center'] < lookahead
         and o['right'] - padding <= band and o['left'] + padding >= -band],
        key=lambda o: o['center'])[:3]
    if not selected:
        return []
    candidates = []
    for sides in product(('left', 'right'), repeat=len(selected)):
        # Merge overlapping longitudinal intervals. Overlapping obstacles must
        # admit a shared lateral corridor, rather than conflicting spline knots.
        groups = []
        for obs, side in sorted(zip(selected, sides), key=lambda item: item[0]['start']):
            # Reduce *extra* apex displacement only when the preferred offset
            # does not fit. The footprint and tracking margin remain mandatory.
            local = np.linspace(max(0.0, obs['start']), max(0.0, obs['end']), 20)
            track_local = (np.asarray(track_s)-cur_s+track_length/2) % track_length-track_length/2
            local = np.r_[local, track_local[(track_local >= obs['start']) & (track_local <= obs['end'])]]
            left_room = float(np.min(np.interp((cur_s+local) % track_length, track_s,
                                              np.abs(track_left), period=track_length))) - wall_margin
            right_room = -float(np.min(np.interp((cur_s+local) % track_length, track_s,
                                                np.abs(track_right), period=track_length))) + wall_margin
            required = padding + 0.05
            left_offset = max(0.0, obs['left']+clearance)
            right_offset = min(0.0, obs['right']-clearance)
            if adaptive_clearance:
                left_offset = max(obs['left']+required, min(left_offset, left_room-0.02))
                right_offset = min(obs['right']-required, max(right_offset, right_room+0.02))
            if anchor_start and obs['start'] < 2.0:
                # When already beside an obstacle, do not demand the preferred
                # apex offset again within a few centimetres. Keeping the
                # measured offset is a candidate only if it satisfies the same
                # inflated obstacle footprint and wall margin. The complete
                # path is still checked against every obstacle below.
                if obs['left']+required <= cur_d <= left_room-0.02:
                    left_offset = cur_d
                if right_room+0.02 <= cur_d <= obs['right']-required:
                    right_offset = cur_d
            lower = left_offset if side == 'left' else -np.inf
            upper = right_offset if side == 'right' else np.inf
            if groups and obs['start'] <= groups[-1]['end'] + 1e-6:
                group = groups[-1]
                group['end'] = max(group['end'], obs['end'])
                group['lower'] = max(group['lower'], lower)
                group['upper'] = min(group['upper'], upper)
            else:
                groups.append(dict(start=obs['start'], end=obs['end'],
                                   lower=lower, upper=upper))
        if any(g['lower'] > g['upper'] for g in groups):
            continue
        start = -0.3 if anchor_start else min(-0.5, groups[0]['start'] - max(approach, 0.5))
        finish = max(0.0, groups[-1]['end']) + max(departure, 0.5)
        if anchor_start:
            # A late detection cannot be handled by pretending that the car
            # already moved onto a spline that began several metres behind it.
            # Replan from measured lateral position and Frenet velocity ratio.
            start_slope = float(np.clip(start_slope, -1.0, 1.0))
            knot_s, knot_d = [start, 0.0], [cur_d+start*start_slope, cur_d]
            knot_slopes = [start_slope, start_slope]
        else:
            knot_s, knot_d = [start, start + 0.1], [0.0, 0.0]
            knot_slopes = [0.0, 0.0]
        for group in groups:
            offset = float(np.clip(0.0, group['lower'], group['upper']))
            for position in (group['start'], (group['start'] + group['end']) / 2,
                             group['end']):
                if position > knot_s[-1] + 1e-6:
                    knot_s.append(position)
                    knot_d.append(offset)
                    knot_slopes.append(0.0)
        knot_s.extend([finish, finish + 0.1])
        knot_d.extend([0.0, 0.0])
        knot_slopes.extend([0.0, 0.0])
        spatial_spline = lambda query: smooth_offset(knot_s, knot_d, query, knot_slopes)
        track_local = (np.asarray(track_s) - cur_s) % track_length
        # Include knot/track breakpoints so waypoint segments cannot skip a
        # lateral corridor or a boundary change between regular sample points.
        local_s = np.unique(np.round(np.concatenate([
            np.arange(start, finish, 0.05), knot_s,
            track_local, track_local - track_length]), 10))
        local_s = local_s[(local_s >= start) & (local_s <= finish)]
        # Avoid numerical spikes in gradients from almost coincident knots.
        local_s = local_s[np.r_[True, np.diff(local_s) > 1e-6]]
        d = spatial_spline(local_s)
        if corridor_optimization and anchor_start:
            fitted = corridor_offsets(
                local_s, d, track_s, track_left, track_right, track_length,
                cur_s, cur_d, start_slope, finish, selected, sides, wall_margin, padding)
            if fitted is None:
                continue
            d = fitted
        s = (cur_s + local_s) % track_length
        left = np.interp(s, track_s, np.abs(track_left), period=track_length)
        right = np.interp(s, track_s, np.abs(track_right), period=track_length)
        # Only the current/future portion will be driven. A past part of the
        # spline need not remain collision-free after the car has passed it.
        driving = local_s >= -longitudinal_margin
        reason = ''
        if np.any(driving & ((d > left - wall_margin) | (d < -right + wall_margin))):
            reason = 'track_bounds'
        for obs in nearby:
            # Clip every waypoint segment to the obstacle's longitudinal box,
            # then test its entire lateral range, not only sampled endpoints.
            a = np.maximum(local_s[:-1], max(obs['start'], -longitudinal_margin))
            b = np.minimum(local_s[1:], obs['end'])
            active = a <= b
            segment_length = np.diff(local_s)
            da = d[:-1] + np.diff(d) * (a - local_s[:-1]) / segment_length
            db = d[:-1] + np.diff(d) * (b - local_s[:-1]) / segment_length
            overlaps = (active & (np.maximum(da, db) >= obs['right'] - padding)
                        & (np.minimum(da, db) <= obs['left'] + padding))
            if np.any(overlaps):
                reason = 'obstacle'
                break
        start_error = abs(float(np.interp(0.0, local_s, d)) - cur_d)
        if start_error > 0.35:
            reason = 'discontinuous_start'
        slope = np.gradient(d, local_s)
        second = np.gradient(slope, local_s)
        energy = d * d + 0.2 * slope * slope + 0.1 * second * second
        cost = float(np.sum((energy[:-1] + energy[1:]) * np.diff(local_s) / 2)
                     + 0.5 * np.sum(np.abs(np.diff(d))) + 2.0 * start_error ** 2)
        candidates.append(dict(s=s, local_s=local_s, d=d, valid=not reason,
                               reason=reason, cost=cost, first_side=sides[0],
                               first_s=(cur_s + selected[0]['center']) % track_length))
    return candidates


class ObstacleSpliner(Node):
    """
    This class implements a ROS node that performs splining around obstacles.

    It subscribes to the following topics:
        - `/perception/obstacles`: Subscribes to the obstacle array.
        - `/car_state/odom_frenet`: Subscribes to the car state in Frenet coordinates.
        - `/global_waypoints`: Subscribes to global waypoints.
        - `/global_waypoints_scaled`: Subscribes to the scaled global waypoints.

    The node publishes the following topics:
        - `/planner/avoidance/markers`: Publishes spline markers.
        - `/planner/avoidance/otwpnts`: Publishes splined waypoints.
        - `/planner/avoidance/considered_OBS`: Publishes markers for the closest obstacle.
        - `/planner/avoidance/propagated_obs`: Publishes markers for the propagated obstacle.
        - `/planner/avoidance/latency`: Publishes the latency of the spliner node. (only if measuring is enabled)
    """

    def __init__(self):
        super().__init__('spliner_node')

        # initialize the instance variable
        self.obs = ObstacleArray()
        self.gb_wpnts = None
        self.gb_scaled_wpnts = None
        self.gb_vmax = None
        self.gb_max_idx = None
        self.gb_max_s = None
        self.cur_s = None
        self.cur_d = None
        self.cur_vs = None
        self.cur_vd = 0.0
        self.lookahead = 10  # in meters [m]
        self.last_switch_time = self.get_clock().now().to_msg()
        self.last_ot_side = ""

        # Initialize instance variables
        self.declare_parameters(
            namespace='',
            parameters=[
                ('from_bag', False),
                ('measure', False),
            ])
        self.from_bag = self.get_parameter(
            'from_bag').get_parameter_value().bool_value
        self.measuring = self.get_parameter(
            'measure').get_parameter_value().bool_value

        # Setup subscriptions
        self.create_subscription(
            ObstacleArray, '/perception/obstacles', self.obs_cb, QoSProfile(depth=10))
        self.create_subscription(
            Odometry, '/car_state/frenet/odom', self.state_cb, QoSProfile(depth=10))
        self.create_subscription(
            WpntArray, '/global_waypoints', self.gb_cb, QoSProfile(depth=10))
        self.create_subscription(
            WpntArray, '/global_waypoints_scaled', self.gb_scaled_cb, QoSProfile(depth=10))

        # Setup publishers
        self.mrks_pub = self.create_publisher(
            MarkerArray, '/planner/avoidance/markers', QoSProfile(depth=10))
        self.evasion_pub = self.create_publisher(
            OTWpntArray, '/planner/avoidance/otwpnts', QoSProfile(depth=10))
        self.closest_obs_pub = self.create_publisher(
            Marker, '/planner/avoidance/considered_OBS', QoSProfile(depth=10))
        self.pub_propagated = self.create_publisher(
            Marker, '/planner/avoidance/propagated_obs', QoSProfile(depth=10))
        self.candidates_pub = self.create_publisher(
            MarkerArray, '/planner/avoidance/candidates', QoSProfile(depth=10))

        # dyn params sub
        self.pre_apex_0 = -4.0
        self.pre_apex_1 = -3.0
        self.pre_apex_2 = -1.5
        self.post_apex_0 = 2.0
        self.post_apex_1 = 3.0
        self.post_apex_2 = 4.0
        self.evasion_dist = 0.55
        self.obs_traj_tresh = 0.3
        self.spline_bound_mindist = 0.25
        self.fixed_pred_time = 0.15
        self.kd_obs_pred = 1.0

        
        pd = ParameterDescriptor(
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(from_value=0.1, to_value=8.0, step=0.001)]
        )
        param_dicts = [
            {'name': 'pre_apex_0', 'default': abs(self.pre_apex_0), 'descriptor': pd},
            {'name': 'pre_apex_1', 'default': abs(self.pre_apex_1), 'descriptor': pd},
            {'name': 'pre_apex_2', 'default': abs(self.pre_apex_2), 'descriptor': pd},
            {'name': 'post_apex_0', 'default': self.post_apex_0, 'descriptor': pd},
            {'name': 'post_apex_1', 'default': self.post_apex_1, 'descriptor': pd},
            {'name': 'post_apex_2', 'default': self.post_apex_2, 'descriptor': pd},
            {'name': 'evasion_dist', 'default': self.evasion_dist, 'descriptor': pd},
            {'name': 'obs_traj_tresh', 'default': self.obs_traj_tresh, 'descriptor': pd},
            {'name': 'spline_bound_mindist', 'default': self.spline_bound_mindist, 'descriptor': pd},
            {'name': 'fixed_pred_time', 'default': self.fixed_pred_time, 'descriptor': pd},
            {'name': 'kd_obs_pred', 'default': self.kd_obs_pred, 'descriptor': pd}
        ]

        self.declare_all_parameters(param_dicts=param_dicts)
        self.declare_parameter('multi_obstacle_enabled', True)
        self.declare_parameter('corridor_optimization', False)
        self.declare_parameter('vehicle_half_width', 0.155)
        self.declare_parameter('obstacle_lateral_margin', 0.05)
        self.declare_parameter('obstacle_longitudinal_margin', 0.35)
        # Use measured extents. Vehicle footprint and uncertainty margins are
        # separate; no evaluation object's true dimensions are assumed.
        self.declare_parameter('minimum_obstacle_size', 0.0)
        self.declare_parameter('adaptive_clearance', True)
        self.declare_parameter('max_lateral_accel', 5.0)
        self.declare_parameter('max_longitudinal_accel', 3.0)
        self.declare_parameter('max_braking_accel', 4.5)
        self.declare_parameter('max_path_curvature', 1.35)
        # Synchronize launch overrides with the fields actually used below.
        self.dyn_param_cb([self.get_parameter(p['name']) for p in param_dicts])
        self.add_on_set_parameters_callback(self.dyn_param_cb)

        self.latency_pub = self.create_publisher(Float32, '/planner/avoidance/latency', QoSProfile(depth=10))

        # Wait for messages
        self.wait_for_messages()

        # Initialize converter, if required
        self.converter = self.initialize_converter()

        # Create timer
        self.create_timer(1/20, self.spliner_loop)

    #################### DYNAMIC PARAMS####################
    def declare_all_parameters(self, param_dicts: List[dict]):
        params = []
        for param_dict in param_dicts:
            param = self.declare_parameter(
                param_dict['name'], param_dict['default'], param_dict['descriptor'])
            params.append(param)
        return params

    def dyn_param_cb(self, params: List[Parameter]):
        """
        Notices the change in the parameters and alters the spline params accordingly
        """
        limits = {'max_lateral_accel', 'max_longitudinal_accel',
                  'max_braking_accel', 'max_path_curvature'}
        for param in params:
            if param.name in limits and (not np.isfinite(param.value) or param.value <= 0):
                return SetParametersResult(successful=False, reason=param.name + ' must be positive')
            if param.name == 'minimum_obstacle_size' and (not np.isfinite(param.value) or param.value < 0):
                return SetParametersResult(successful=False, reason='minimum_obstacle_size must be nonnegative')
        for param in params:
            param_name = param.name
            if param_name == 'pre_apex_0':
                self.pre_apex_0 = -1 * param.value
            elif param_name == 'pre_apex_1':
                self.pre_apex_1 = -1 * param.value
            elif param_name == 'pre_apex_2':
                self.pre_apex_2 = -1 * param.value
            elif param_name == 'post_apex_0':
                self.post_apex_0 = param.value
            elif param_name == 'post_apex_1':
                self.post_apex_1 = param.value
            elif param_name == 'post_apex_2':
                self.post_apex_2 = param.value
            elif param_name == 'evasion_dist':
                self.evasion_dist = param.value
            elif param_name == 'obs_traj_tresh':
                self.obs_traj_tresh = param.value
            elif param_name == 'spline_bound_mindist':
                self.spline_bound_mindist = param.value
            elif param_name == 'fixed_pred_time':
                self.fixed_pred_time = param.value
            elif param_name == 'kd_obs_pred':
                self.kd_obs_pred = param.value
        
        # Ensure ascending order for spline parameters
        if self.pre_apex_1 < self.pre_apex_0:
            self.get_logger().info("Adjusting pre_apex_1 to ensure ascending order.")
            self.pre_apex_1 = self.pre_apex_0

        if self.pre_apex_2 < self.pre_apex_1:
            self.get_logger().info("Adjusting pre_apex_2 to ensure ascending order.")
            self.pre_apex_2 = self.pre_apex_1

        if self.post_apex_0 < self.pre_apex_2:
            self.get_logger().info("Adjusting post_apex_0 to ensure ascending order.")
            self.post_apex_0 = self.pre_apex_2

        if self.post_apex_1 < self.post_apex_0:
            self.get_logger().info("Adjusting post_apex_1 to ensure ascending order.")
            self.post_apex_1 = self.post_apex_0

        if self.post_apex_2 < self.post_apex_1:
            self.get_logger().info("Adjusting post_apex_2 to ensure ascending order.")
            self.post_apex_2 = self.post_apex_1
        
        spline_params = [
            self.pre_apex_0,
            self.pre_apex_1,
            self.pre_apex_2,
            0,
            self.post_apex_0,
            self.post_apex_1,
            self.post_apex_2,
        ]
        
        self.get_logger().info(
            f" Dynamic reconf triggered new spline params: {spline_params} [m],\n"
            f" evasion apex distance: {self.evasion_dist} [m],\n"
            f" obstacle trajectory treshold: {self.obs_traj_tresh} [m]\n"
            f" obstacle prediciton k_d: {self.kd_obs_pred},    obstacle prediciton constant time: {self.fixed_pred_time} [s] "
        )
        return SetParametersResult(successful=True)

    #################### CALLBACKS####################
    def obs_cb(self, msg: ObstacleArray):
        # Callback function for obstacle data
        self.obs = msg

    def state_cb(self, msg: Odometry):
        # Callback function for car state data
        self.cur_s = msg.pose.pose.position.x
        self.cur_d = msg.pose.pose.position.y
        self.cur_vs = msg.twist.twist.linear.x
        self.cur_vd = msg.twist.twist.linear.y

    def gb_cb(self, msg: WpntArray):
        # Callback function for global waypoints
        self.gb_wpnts = msg
        if self.gb_vmax is None:
            self.gb_vmax = np.max(
                np.array([wpnt.vx_mps for wpnt in msg.wpnts]))
            self.gb_max_idx = msg.wpnts[-1].id
            self.gb_max_s = msg.wpnts[-1].s_m

    def gb_scaled_cb(self, msg: WpntArray):
        # Callback function for scaled global waypoints
        self.gb_scaled_wpnts = msg

    #################### HELPER FUNCTIONS####################
    def wait_for_messages(self):
        self.get_logger().info('Carstate Node waiting for Odometry messages...')
        state_print = False
        gb_print = False
        scaled_gb_print = False
        waitlist = [self.cur_s, self.gb_wpnts, self.gb_scaled_wpnts]
        while None in waitlist:
            rclpy.spin_once(self)
            if self.cur_s is not None and not state_print:
                self.get_logger().info('Received State message.')
                state_print = True
            if self.gb_wpnts is not None and not gb_print:
                self.get_logger().info('Received Global Waypoints message.')
                gb_print = True
            if self.gb_scaled_wpnts is not None and not scaled_gb_print:
                self.get_logger().info('Received Scaled Global Waypoints message.')
                scaled_gb_print = True
            waitlist = [self.cur_s, self.gb_wpnts, self.gb_scaled_wpnts]
        self.get_logger().info('All required messages received. Continuing...')

    def initialize_converter(self):
        # Initialize any converters or additional components
        waypoint_array = self.gb_wpnts.wpnts
        waypoints_x = [waypoint.x_m for waypoint in waypoint_array]
        waypoints_y = [waypoint.y_m for waypoint in waypoint_array]
        waypoints_psi = [waypoint.psi_rad for waypoint in waypoint_array]
        return FrenetConverter(np.array(waypoints_x), np.array(waypoints_y), np.array(waypoints_psi))

    #################### UTILS FUNCTIONS####################
    def _predict_obs_movement(self, obs: Obstacle, mode: str = "constant") -> Obstacle:
        """
        Predicts the movement of an obstacle based on the current state and mode.

        TODO: opponent prediction should be completely isolated for added modularity       

        Args:
            obs (Obstacle): The obstacle to predict the movement for.
            mode (str, optional): The mode for predicting the movement. Defaults to "constant".

        Returns:
            Obstacle: The updated obstacle with the predicted movement.
        """
        # Do not integrate predictions repeatedly into cached perception data.
        obs = deepcopy(obs)
        # propagate opponent by time dependent on distance
        if (obs.s_center - self.cur_s) % self.gb_max_s < 10:  # TODO make param
            if mode == "adaptive":
                # distance in s coordinate
                cur_s = self.cur_s
                ot_distance = (obs.s_center - cur_s) % self.gb_max_s
                rel_speed = np.clip(self.gb_scaled_wpnts.wpnts[int(
                    cur_s * 10)].vx_mps - obs.vs, 0.1, 10)
                ot_time_distance = np.clip(ot_distance / rel_speed, 0, 5) * 0.5

                delta_s = ot_time_distance * obs.vs
                delta_d = ot_time_distance * obs.vd
                delta_d = -(obs.d_center + delta_d) * \
                    np.exp(-np.abs(self.kd_obs_pred * obs.d_center))

            elif mode == "adaptive_velheuristic":
                opponent_scaler = 0.7
                cur_s = self.cur_s
                ego_speed = self.gb_scaled_wpnts.wpnts[int(cur_s * 10)].vx_mps

                # distance in s coordinate
                ot_distance = (obs.s_center - cur_s) % self.gb_max_s
                rel_speed = (1 - opponent_scaler) * ego_speed
                ot_time_distance = np.clip(ot_distance / rel_speed, 0, 5)

                delta_s = ot_time_distance * opponent_scaler * ego_speed
                delta_d = -(obs.d_center) * \
                    np.exp(-np.abs(self.kd_obs_pred * obs.d_center))

            # propagate opponent by constant time
            elif mode == "constant":
                delta_s = self.fixed_pred_time * obs.vs
                delta_d = self.fixed_pred_time * obs.vd
                # delta_d = -(obs.d_center+delta_d)*np.exp(-np.abs(self.kd_obs_pred*obs.d_center))

            elif mode == "heuristic":
                # distance in s coordinate
                ot_distance = (obs.s_center - self.cur_s) % self.gb_max_s
                rel_speed = 3
                ot_time_distance = ot_distance / rel_speed

                delta_d = ot_time_distance * obs.vd
                delta_d = -(obs.d_center + delta_d) * \
                    np.exp(-np.abs(self.kd_obs_pred * obs.d_center))

            # update
            obs.s_start += delta_s
            obs.s_center += delta_s
            obs.s_end += delta_s
            obs.s_start %= self.gb_max_s
            obs.s_center %= self.gb_max_s
            obs.s_end %= self.gb_max_s

            obs.d_left += delta_d
            obs.d_center += delta_d
            obs.d_right += delta_d

            resp = self.converter.get_cartesian([obs.s_center], [obs.d_center])

            marker = self.xy_to_point(float(np.asarray(resp[0]).ravel()[0]),
                                      float(np.asarray(resp[1]).ravel()[0]), opponent=True)
            self.pub_propagated.publish(marker)

        return obs

    def _check_ot_side_possible(self, more_space) -> bool:
        # TODO make rosparam for cur_d threshold
        if abs(self.cur_d) > 0.5 and more_space != self.last_ot_side:
            self.get_logger().info("Can't switch sides, because we are not on the raceline")
            return False
        return True

    def _more_space(self, obstacle: Obstacle, gb_wpnts: List[Any], gb_idxs: List[int]) -> Tuple[str, float]:
        left_gap = abs(gb_wpnts[gb_idxs[0]].d_left - obstacle.d_left)
        right_gap = abs(gb_wpnts[gb_idxs[0]].d_right + obstacle.d_right)
        min_space = self.evasion_dist + self.spline_bound_mindist

        if right_gap > min_space and left_gap < min_space:
            # Compute apex distance to the right of the opponent
            d_apex_right = obstacle.d_right - self.evasion_dist
            # If we overtake to the right of the opponent BUT the apex is to the left of the raceline, then we set the apex to 0
            if d_apex_right > 0:
                d_apex_right = 0
            return "right", d_apex_right

        elif left_gap > min_space and right_gap < min_space:
            # Compute apex distance to the left of the opponent
            d_apex_left = obstacle.d_left + self.evasion_dist
            # If we overtake to the left of the opponent BUT the apex is to the right of the raceline, then we set the apex to 0
            if d_apex_left < 0:
                d_apex_left = 0
            return "left", d_apex_left
        else:
            candidate_d_apex_left = obstacle.d_left + self.evasion_dist
            candidate_d_apex_right = obstacle.d_right - self.evasion_dist

            if abs(candidate_d_apex_left) <= abs(candidate_d_apex_right):
                # If we overtake to the left of the opponent BUT the apex is to the right of the raceline, then we set the apex to 0
                if candidate_d_apex_left < 0:
                    candidate_d_apex_left = 0
                return "left", candidate_d_apex_left
            else:
                # If we overtake to the right of the opponent BUT the apex is to the left of the raceline, then we set the apex to 0
                if candidate_d_apex_right > 0:
                    candidate_d_apex_right = 0
                return "right", candidate_d_apex_right

    #################### MAIN FUNCTIONS####################
    def spliner_loop(self):
        # Main loop for the spliner node
        self.measuring = self.get_parameter('measure').value
        if self.measuring:
            start = time.perf_counter()

        # Sample data
        obs = self.obs
        gb_scaled_wpnts = self.gb_scaled_wpnts.wpnts
        wpnts = OTWpntArray()
        mrks = MarkerArray()

        # If obs then do splining around it
        if len(obs.obstacles) > 0:
            wpnts, mrks = self.do_spline(
                obstacles=obs, gb_wpnts=gb_scaled_wpnts)
        # Else delete spline markers
        else:
            del_mrk = Marker()
            del_mrk.header.stamp = self.get_clock().now().to_msg()
            del_mrk.action = Marker.DELETEALL
            mrks.markers.append(del_mrk)
            if self.candidates_pub.get_subscription_count() > 0:
                self.candidates_pub.publish(mrks)

        # Publish wpnts and markers
        if self.measuring:
            end = time.perf_counter()
            latency = Float32()
            latency.data = float(end - start)
            self.latency_pub.publish(latency)
        self.evasion_pub.publish(wpnts)
        self.mrks_pub.publish(mrks)

    def do_spline(self, obstacles: ObstacleArray, gb_wpnts: WpntArray) -> Tuple[WpntArray, MarkerArray]:
        if not self.get_parameter('multi_obstacle_enabled').value:
            return self.do_spline_single(obstacles, gb_wpnts)

        wpnts, mrks = OTWpntArray(), MarkerArray()
        clear = Marker()
        clear.header.frame_id = 'map'
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.action = Marker.DELETEALL
        mrks.markers.append(clear)
        track_s = np.array([w.s_m for w in gb_wpnts])
        predicted = [self._predict_obs_movement(o) for o in obstacles.obstacles]
        speed_scale = float(np.clip(1 + max(self.cur_vs, 0.0) / max(self.gb_vmax, 0.1), 1, 1.5))
        candidates = build_avoidance_candidates(
            predicted, self.cur_s, self.cur_d, track_s,
            np.array([w.d_left for w in gb_wpnts]),
            np.array([w.d_right for w in gb_wpnts]), self.gb_max_s,
            lookahead=self.lookahead, approach=abs(self.pre_apex_0) * speed_scale,
            departure=self.post_apex_2 * speed_scale, clearance=self.evasion_dist,
            lateral_band=self.obs_traj_tresh + self.evasion_dist,
            wall_margin=self.spline_bound_mindist,
            half_width=self.get_parameter('vehicle_half_width').value,
            lateral_margin=self.get_parameter('obstacle_lateral_margin').value,
            longitudinal_margin=self.get_parameter('obstacle_longitudinal_margin').value,
            minimum_obstacle_size=self.get_parameter('minimum_obstacle_size').value,
            adaptive_clearance=self.get_parameter('adaptive_clearance').value,
            anchor_start=True,
            start_slope=getattr(self, 'cur_vd', 0.0)/self.cur_vs if self.cur_vs > 0.25 else 0.0,
            corridor_optimization=self.get_parameter('corridor_optimization').value)

        reference_speed = np.array([w.vx_mps for w in gb_wpnts])
        for candidate in candidates:
            if not candidate['valid']:
                continue
            xy = self.converter.get_cartesian(candidate['s'], candidate['d'])
            try:
                speed, curvature, ds = trajectory_speed_profile(
                    xy, np.interp(candidate['s'], track_s, reference_speed, period=self.gb_max_s),
                    lateral_accel=self.get_parameter('max_lateral_accel').value,
                    acceleration=self.get_parameter('max_longitudinal_accel').value,
                    braking=self.get_parameter('max_braking_accel').value)
            except ValueError:
                candidate.update(valid=False, reason='invalid_cartesian_path')
                continue
            future = candidate['local_s'] >= 0.0
            if np.any(np.abs(curvature[future]) > self.get_parameter('max_path_curvature').value):
                candidate.update(valid=False, reason='steering_limit')
                continue
            # Compare traversal time over the same horizon, not just lateral
            # displacement. Keep a small smoothness/side-switch preference.
            segment_time = 2.0 * ds / np.maximum(speed[:-1]+speed[1:], 0.05)
            travel_time = float(np.sum(segment_time[candidate['local_s'][1:] >= 0.0]))
            candidate.update(xy=xy, speed=speed, curvature=curvature,
                             cost=travel_time + 0.05*candidate['cost'])

        # Debug geometry is only converted when RViz is subscribed.
        if self.candidates_pub.get_subscription_count() > 0:
            debug = MarkerArray()
            debug.markers.append(deepcopy(clear))
            for index, candidate in enumerate(candidates):
                xy = self.converter.get_cartesian(candidate['s'], candidate['d'])
                marker = Marker()
                marker.header.frame_id = 'map'
                marker.header.stamp = clear.header.stamp
                marker.ns = 'multi_obstacle_candidates'
                marker.id = index
                marker.type = Marker.LINE_STRIP
                marker.action = Marker.ADD
                marker.pose.orientation.w = 1.0
                marker.scale.x = 0.025
                marker.color.a = 0.45
                marker.color.g = 1.0 if candidate['valid'] else 0.0
                marker.color.r = 0.0 if candidate['valid'] else 1.0
                for x, y in zip(xy[0], xy[1]):
                    point = Point()
                    point.x, point.y, point.z = float(x), float(y), 0.05
                    marker.points.append(point)
                debug.markers.append(marker)
            self.candidates_pub.publish(debug)

        valid = [c for c in candidates if c['valid']
                 and not (abs(self.cur_d) > 0.5 and c['first_side'] != self.last_ot_side)]
        if not valid:
            if candidates:
                reasons = ', '.join(sorted(set(c['reason'] or 'side_switch' for c in candidates)))
                self.get_logger().warning('No validated avoidance path: ' + reasons,
                                          throttle_duration_sec=2.0)
            # Distinguish an explicitly blocked maneuver from "no obstacle".
            # Otherwise the state machine can retain a stale path for its TTL
            # even though newly observed obstacles invalidate that path.
            band = self.obs_traj_tresh + self.evasion_dist
            if any((o.s_center-self.cur_s) % self.gb_max_s < self.lookahead
                   and o.d_right <= band and o.d_left >= -band for o in predicted):
                wpnts.ot_side = 'blocked'
            return wpnts, mrks

        for candidate in valid:
            if self.last_ot_side and candidate['first_side'] != self.last_ot_side:
                candidate['cost'] += 0.5
        chosen = min(valid, key=lambda c: c['cost'])
        xy = chosen['xy']
        for i, (s, d) in enumerate(zip(chosen['s'], chosen['d'])):
            speed = chosen['speed'][i]
            wpnts.wpnts.append(self.xyv_to_wpnts(
                s=s, d=d, x=xy[0, i], y=xy[1, i], v=speed, wpnts=wpnts))
            mrks.markers.append(self.xyv_to_markers(
                x=xy[0, i], y=xy[1, i], v=speed, mrks=mrks))
        wpnts.header.stamp = self.get_clock().now().to_msg()
        wpnts.header.frame_id = 'map'
        wpnts.ot_side = chosen['first_side']
        apex_index = int(np.clip(np.searchsorted(track_s, chosen['first_s']) - 1,
                                 0, len(gb_wpnts) - 1))
        curvature = sum(gb_wpnts[(apex_index + j) % len(gb_wpnts)].kappa_radpm
                        for j in range(20))
        wpnts.ot_line = 'left' if curvature < 0 else 'right'
        wpnts.side_switch = self.last_ot_side != wpnts.ot_side
        # Switching labels between two separate maneuvers is not a crossing
        # from one side of an obstacle to the other. The anchored path starts
        # at the car, and near the raceline it can be handed off immediately.
        # Retain the cooldown for a real lateral side switch during avoidance.
        if wpnts.side_switch and abs(self.cur_d) > 0.15:
            self.last_switch_time = self.get_clock().now().to_msg()
        wpnts.last_switch_time = self.last_switch_time
        self.last_ot_side = wpnts.ot_side
        return wpnts, mrks

    def do_spline_single(self, obstacles: ObstacleArray, gb_wpnts: WpntArray) -> Tuple[WpntArray, MarkerArray]:
        """
        Creates an evasion trajectory for the closest obstacle by splining between pre- and post-apex points.

        This function takes as input the obstacles to be evaded, and a list of global waypoints that describe a reference raceline.
        It only considers obstacles that are within a threshold of the raceline and generates an evasion trajectory for each of these obstacles.
        The evasion trajectory consists of a spline between pre- and post-apex points that are spaced apart from the obstacle.
        The spatial and velocity components of the spline are calculated using the `Spline` class, and the resulting waypoints and markers are returned.

        Args:
        - obstacles (ObstacleArray): An array of obstacle objects to be evaded.
        - gb_wpnts (WpntArray): A list of global waypoints that describe a reference raceline.
        - state (Odometry): The current state of the car.

        Returns:
        - wpnts (WpntArray): An array of waypoints that describe the evasion trajectory to the closest obstacle.
        - mrks (MarkerArray): An array of markers that represent the waypoints in a visualization format.

        """
        # Return wpnts and markers
        mrks = MarkerArray()
        wpnts = OTWpntArray()

        # Get spacing between wpnts for rough approximations
        wpnt_dist = gb_wpnts[1].s_m - gb_wpnts[0].s_m

        # Only use obstacles that are within a threshold of the raceline, else we don't care about them
        close_obs = self._obs_filtering(obstacles=obstacles)

        # If there are obstacles within the lookahead distance, then we need to generate an evasion trajectory considering the closest one
        if len(close_obs) > 0:
            # Get the closest obstacle handling wraparound
            half_track = self.gb_max_s / 2
            closest_obs = min(
                close_obs, key=lambda obs: max(
                    0.0, (obs.s_start - self.cur_s + half_track) % self.gb_max_s - half_track)
            )

            # Get Apex for evasion that is further away from the trackbounds
            if closest_obs.s_end < closest_obs.s_start:
                s_apex = (closest_obs.s_end + self.gb_max_s +
                          closest_obs.s_start) / 2
            else:
                s_apex = (closest_obs.s_end + closest_obs.s_start) / 2
            # Approximate next 20 indexes of global wpnts with wrapping => 2m and compute which side is the outside of the raceline
            gb_idxs = [int(s_apex / wpnt_dist + i) %
                       self.gb_max_idx for i in range(20)]
            kappas = np.array(
                [gb_wpnts[gb_idx].kappa_radpm for gb_idx in gb_idxs])
            outside = "left" if np.sum(kappas) < 0 else "right"
            # Choose the correct side and compute the distance to the apex based on left of right of the obstacle
            more_space, d_apex = self._more_space(
                closest_obs, gb_wpnts, gb_idxs)

            # Publish the point around which we are splining
            mrk = self.xy_to_point(
                x=gb_wpnts[gb_idxs[0]].x_m, y=gb_wpnts[gb_idxs[0]].y_m, opponent=False)
            self.closest_obs_pub.publish(mrk)

            # Choose wpnts from global trajectory for splining with velocity
            evasion_points = []
            spline_params = [
                self.pre_apex_0,
                self.pre_apex_1,
                self.pre_apex_2,
                0,
                self.post_apex_0,
                self.post_apex_1,
                self.post_apex_2,
            ]
            obstacle_span = (closest_obs.s_end - closest_obs.s_start) % self.gb_max_s
            # Keep the full vehicle clear before the obstacle's front face
            # until its rear face, rather than placing only one apex at center.
            if closest_obs.is_static:
                obstacle_span += 2 * self.get_parameter('obstacle_longitudinal_margin').value
            cluster_path = closest_obs.is_static or obstacle_span > 0.8
            for i, dst in enumerate(spline_params):
                if cluster_path and dst == 0:
                    evasion_points.append([s_apex - obstacle_span / 2, d_apex])
                    evasion_points.append([s_apex + obstacle_span / 2, d_apex])
                    continue
                anchor_s = s_apex
                if cluster_path:
                    anchor_s += -obstacle_span / 2 if dst < 0 else obstacle_span / 2
                # scale dst linearly between 1 and 1.5 depending on the speed normalised to the max speed
                dst = dst * np.clip(1.0 + self.cur_vs / self.gb_vmax, 1, 1.5)
                # If we overtake on the outside, we smoothen the spline
                if outside == more_space:
                    si = anchor_s + dst * 1.75  # TODO make parameter
                else:
                    si = anchor_s + dst
                di = d_apex if dst == 0 else 0
                evasion_points.append([si, di])
            # Convert to nump
            evasion_points = np.array(evasion_points)

            # Spline spatialy for d with s as base
            # TODO read from ros params to make consistent in case it changes
            spline_resolution = 0.1
            spatial_spline = Spline(
                x=evasion_points[:, 0], y=evasion_points[:, 1])
            evasion_s = np.arange(
                evasion_points[0, 0], evasion_points[-1, 0], spline_resolution)
            # Clipe the d to the apex distance
            if d_apex < 0:
                evasion_d = np.clip(spatial_spline(evasion_s), d_apex, 0)
            else:
                evasion_d = np.clip(spatial_spline(evasion_s), 0, d_apex)

            evasion_s,evasion_d=measured_entry(evasion_s,evasion_d,
                self.cur_s,self.cur_d,self.gb_max_s)

            # Handle Wrapping of s
            evasion_s = evasion_s % self.gb_max_s

            # Do frenet conversion via conversion service for spline and create markers and wpnts
            danger_flag = False
            resp = self.converter.get_cartesian(evasion_s, evasion_d)

            # Check if a side switch is possible
            if not self._check_ot_side_possible(more_space):
                danger_flag = True

            indices = ((evasion_s/wpnt_dist) % self.gb_max_idx).astype(int)
            edge = 'd_left' if more_space == 'left' else 'd_right'
            bounds = np.array([abs(getattr(gb_wpnts[k],edge)) for k in indices])
            offset = np.abs(evasion_d)
            danger_flag = (danger_flag or not np.isfinite(bounds).all()
                or not np.isfinite(resp).all()
                or np.any((offset>spline_resolution) &
                          (offset>bounds-self.spline_bound_mindist)))
            for i,gb_wpnt_i in enumerate([] if danger_flag else indices):
                # Get V from gb wpnts and go slower if we are going through the inside
                # TODO make speed scaling ros param
                vi = gb_wpnts[gb_wpnt_i].vx_mps if outside == more_space else gb_wpnts[gb_wpnt_i].vx_mps * 0.9
                wpnts.wpnts.append(
                    self.xyv_to_wpnts(
                        x=resp[0, i], y=resp[1, i], s=evasion_s[i], d=evasion_d[i], v=vi, wpnts=wpnts)
                )
                if not getattr(self,'defer_markers',False):
                    mrks.markers.append(self.xyv_to_markers(
                        x=resp[0, i], y=resp[1, i], v=vi, mrks=mrks))

            # Fill the rest of OTWpnts
            wpnts.header.stamp = self.get_clock().now().to_msg()
            wpnts.header.frame_id = "map"
            if not danger_flag:
                wpnts.ot_side = more_space
                wpnts.ot_line = outside
                wpnts.side_switch = True if self.last_ot_side != more_space else False
                wpnts.last_switch_time = self.last_switch_time

                # Update the last switch time and the last side
                if self.last_ot_side != more_space:
                    self.last_switch_time = self.get_clock().now().to_msg()
                self.last_ot_side = more_space
            else:
                wpnts.wpnts = []
                mrks.markers = []
                # This fools the statemachine to cool down
                wpnts.side_switch = True
                self.last_switch_time = self.get_clock().now().to_msg()
        return wpnts, mrks

    def _obs_filtering(self, obstacles: ObstacleArray) -> List[Obstacle]:
        # Only use obstacles that are within a threshold of the raceline, else we don't care about them
        obs_on_traj = [obs for obs in obstacles.obstacles if abs(
            obs.d_center) < self.obs_traj_tresh]

        # Only use obstacles that within self.lookahead in front of the car
        close_obs = []
        for obs in obs_on_traj:
            obs = self._predict_obs_movement(obs)
            # Handle wraparound
            dist_in_front = (obs.s_center - self.cur_s) % self.gb_max_s
            # dist_in_back = abs(dist_in_front % (-self.gb_max_s)) # distance from ego to obstacle in the back
            if dist_in_front < self.lookahead:
                close_obs.append(obs)
                # Not within lookahead
            else:
                pass
        return close_obs

    #################### VISUALIZATION FUNCTIONS####################
    def xyv_to_markers(self, x: float, y: float, v: float, mrks: MarkerArray) -> Marker:
        mrk = Marker()
        mrk.header.frame_id = "map"
        mrk.header.stamp = self.get_clock().now().to_msg()
        mrk.type = mrk.CYLINDER
        mrk.scale.x = 0.1
        mrk.scale.y = 0.1
        mrk.scale.z = float(v / self.gb_vmax)
        mrk.color.a = 1.0
        mrk.color.b = 0.75
        mrk.color.r = 0.75
        if self.from_bag:
            mrk.color.g = 0.75

        mrk.id = len(mrks.markers)
        mrk.pose.position.x = float(x)
        mrk.pose.position.y = float(y)
        mrk.pose.position.z = v / float(self.gb_vmax / 2)
        mrk.pose.orientation.w = 1.0

        return mrk

    def xy_to_point(self, x: float, y: float, opponent=True) -> Marker:
        mrk = Marker()
        mrk.header.frame_id = "map"
        mrk.header.stamp = self.get_clock().now().to_msg()
        mrk.type = mrk.SPHERE
        mrk.scale.x = 0.5
        mrk.scale.y = 0.5
        mrk.scale.z = 0.5
        mrk.color.a = 0.8
        mrk.color.b = 0.65
        mrk.color.r = 1.0 if opponent else 0.0
        mrk.color.g = 0.65

        mrk.pose.position.x = float(x)
        mrk.pose.position.y = float(y)
        mrk.pose.position.z = 0.01
        mrk.pose.orientation.w = 1.0

        return mrk

    def xyv_to_wpnts(self, s: float, d: float, x: float, y: float, v: float, wpnts: OTWpntArray) -> Wpnt:
        wpnt = Wpnt()
        wpnt.id = len(wpnts.wpnts)
        wpnt.x_m = float(x)
        wpnt.y_m = float(y)
        wpnt.s_m = float(s)
        wpnt.d_m = float(d)
        wpnt.vx_mps = float(v)
        return wpnt


def main(args=None):
    rclpy.init(args=args)
    spline_planner = ObstacleSpliner()
    rclpy.spin(spline_planner)
    spline_planner.destroy_node()
    rclpy.shutdown()
