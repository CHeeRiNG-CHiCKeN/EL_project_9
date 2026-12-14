import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult, ParameterType
from rclpy.parameter import Parameter

from f110_msgs.msg import Obstacle, ObstacleArray, OTWpntArray, Wpnt, WpntArray
from geometry_msgs.msg import PointStamped, Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float32MultiArray
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np
import time
import itertools
import copy
from typing import List, Any, Tuple, Optional
from scipy.interpolate import InterpolatedUnivariateSpline as Spline
from frenet_conversion.frenet_converter import FrenetConverter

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
        self.blocked_pub = self.create_publisher(
            Float32MultiArray, '/planner/avoidance/blocked', QoSProfile(depth=10))
        self.cand_pub = self.create_publisher(
            MarkerArray, '/planner/avoidance/candidates', QoSProfile(depth=10))

        # dyn params sub
        self.pre_apex_0 = -3.0
        self.pre_apex_1 = -2.0
        self.pre_apex_2 = -1.0
        self.post_apex_0 = 1.0
        self.post_apex_1 = 2.0
        self.post_apex_2 = 3.0
        self.evasion_dist = 0.6
        self.obs_traj_tresh = 0.8
        self.spline_bound_mindist = 0.15
        self.fixed_pred_time = 0.15
        self.kd_obs_pred = 1.0
        # [team9] multi-obstacle evasion
        self.max_obs = 5            # obstacles combined into one path (2^n side combinations)
        self.evasion_min = 0.35     # [m] evasion_dist is lowered per obstacle down to this
        self.evasion_step = 0.05    # [m] step of the lowering
        self.obs_margin = 0.20      # [m] path (car centre) to every obstacle edge, along the obstacle +-0.25 m
        self._last_choice = None
        self.viz_candidates = True  # publish every tried path on /planner/avoidance/candidates
        self._cands = []            # (s, d, status, label) of this cycle
        # [team9] path switching only where the new path overlaps the current one at the car
        self.switch_win = 0.3       # [m] window ahead of the car where both paths are compared
        self.switch_tol = 0.03      # [m] largest lateral difference in that window to allow the switch
        self._cur = None            # published path {"s" (wrapped), "d", "sides", "evs", "line", "fallback"}
        # [team9] fallback limits, curvature limit, speed limit
        self.fallback_obs_min = 0.12   # [m] fallback path (car centre) to obstacle edge at least (car half width 0.10)
        self.fallback_wall_min = 0.12  # [m] fallback path to the track bound at least
        self.fallback_hold = 0.05      # [m] keep the current fallback unless a new one violates this much less
        self.path_r_min = 0.70         # [m] smallest path radius (spline curvature over 0.5 m; 0.8 rejected too many paths in sim)
        self.evasion_alat_max = 4.0    # [m/s^2] speed on the published path <= sqrt(alat / curvature)
        self.evasion_brake = 4.0       # [m/s^2] braking before tight parts of the path
        # [team9] blocked signal for drive_mux (TLN takes over). With it, the least-violating fallback is off.
        self.use_fallback = False      # True: publish the least violating path instead of reporting "blocked"
        self._blocked = (0.0, 0.0, 0.0)  # (blocked 0/1, s_end of the blocking obstacle, its d_center)
        # [team9] obstacle memory: an obstacle the current path goes around stays in the planning even when the
        # perception drops it (beside the car, occlusion), until the car is mem_pass beyond its end
        self.obs_memory = True
        self.mem_timeout = 0.5         # [s] unseen obstacles NOT covered by the current path are dropped after this
        self.mem_pass = 1.0            # [m] forget an obstacle once the car centre is this far beyond its end
        self._mem = []                 # [{"o": obstacle (union of its observations), "t": last seen [s]}]

        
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
            {'name': 'kd_obs_pred', 'default': self.kd_obs_pred, 'descriptor': pd},
            {'name': 'evasion_min', 'default': self.evasion_min, 'descriptor': pd},
            {'name': 'evasion_step', 'default': self.evasion_step, 'descriptor': ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.01, to_value=1.0, step=0.001)])},
            {'name': 'obs_margin', 'default': self.obs_margin, 'descriptor': pd},
        ]

        self.declare_all_parameters(param_dicts=param_dicts)
        self.declare_parameter('max_obs', self.max_obs)
        self.declare_parameter('viz_candidates', self.viz_candidates)
        self.declare_parameter('use_fallback', self.use_fallback)
        self.declare_parameter('obs_memory', self.obs_memory)
        pd2 = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,
                                  floating_point_range=[FloatingPointRange(from_value=0.0, to_value=2.0, step=0.001)])
        self.declare_parameter('switch_win', self.switch_win, pd2)
        self.declare_parameter('switch_tol', self.switch_tol, pd2)
        pd10 = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,
                                   floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.001)])
        for nm in ('fallback_obs_min', 'fallback_wall_min', 'fallback_hold', 'mem_timeout', 'mem_pass'):
            self.declare_parameter(nm, getattr(self, nm), pd2)
        for nm in ('path_r_min', 'evasion_alat_max', 'evasion_brake'):
            self.declare_parameter(nm, getattr(self, nm), pd10)
        self.add_on_set_parameters_callback(self.dyn_param_cb)
        # [team9] values given by launch/yaml were declared but never copied into the attributes
        self.dyn_param_cb([self.get_parameter(p['name']) for p in param_dicts] + [self.get_parameter('max_obs'), self.get_parameter('viz_candidates'),
                                                                          self.get_parameter('switch_win'), self.get_parameter('switch_tol')]
                         + [self.get_parameter(nm) for nm in ('fallback_obs_min', 'fallback_wall_min', 'fallback_hold',
                                                              'path_r_min', 'evasion_alat_max', 'evasion_brake',
                                                              'use_fallback', 'obs_memory', 'mem_timeout', 'mem_pass')])

        if self.measuring:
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
            elif param_name in ('evasion_min', 'evasion_step', 'obs_margin'):
                setattr(self, param_name, float(param.value))
            elif param_name == 'max_obs':
                self.max_obs = max(1, int(param.value))
            elif param_name in ('switch_win', 'switch_tol', 'fallback_obs_min', 'fallback_wall_min', 'fallback_hold',
                                'path_r_min', 'evasion_alat_max', 'evasion_brake'):
                setattr(self, param_name, float(param.value))
            elif param_name == 'obs_memory':
                self.obs_memory = bool(param.value)
                if not self.obs_memory:
                    self._mem = []
            elif param_name in ('mem_timeout', 'mem_pass'):
                setattr(self, param_name, float(param.value))
            elif param_name == 'use_fallback':
                self.use_fallback = bool(param.value)
            elif param_name == 'viz_candidates':
                self.viz_candidates = bool(param.value)
        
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

            marker = self.xy_to_point(resp[0], resp[1], opponent=True)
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
        """[team9] an exception in one cycle must not kill the node (the topic would disappear)"""
        try:
            self._spliner_loop_impl()
        except Exception:
            import traceback
            self.get_logger().error("[spliner] exception in cycle (node keeps running):\n" + traceback.format_exc())

    def _spliner_loop_impl(self):
        # Main loop for the spliner node
        if self.measuring:
            start = time.perf_counter()

        # Sample data
        obs = self._update_memory(self.obs)  # [team9] perception + remembered obstacles of the current path
        gb_scaled_wpnts = self.gb_scaled_wpnts.wpnts
        wpnts = OTWpntArray()
        mrks = MarkerArray()

        # If obs then do splining around it
        if len(obs.obstacles) > 0 or self._cur is not None:
            wpnts, mrks = self.do_spline(
                obstacles=obs, gb_wpnts=gb_scaled_wpnts)
        # Else delete spline markers
        else:
            del_mrk = Marker()
            del_mrk.header.stamp = self.get_clock().now().to_msg()
            del_mrk.action = Marker.DELETEALL
            mrks.markers.append(del_mrk)
            self._cands = []
            self.publish_candidates()

        # Publish wpnts and markers
        if self.measuring:
            end = time.perf_counter()
            self.latency_pub.publish(Float32(data=float(end - start)))
        self.evasion_pub.publish(wpnts)
        self.mrks_pub.publish(mrks)
        # [team9] blocked signal every cycle: [blocked 0/1, s_end of blocking obstacle, its d, track length]
        b = self._blocked
        self.blocked_pub.publish(Float32MultiArray(data=[b[0], b[1], b[2], float(self.gb_max_s or 0.0)]))
        self._blocked = (0.0, 0.0, 0.0)

    def _update_memory(self, obs: ObstacleArray) -> ObstacleArray:
        """[team9] merge the perceived obstacles into the memory and return the obstacles to plan with.
        - a perceived obstacle matching a remembered one (centre within 0.5 m in s and 0.3 m in d) widens it to the
          union of both views (perception sees only part of a box; capped at 0.45 m, else replaced)
        - an unseen obstacle stays while the current path covers it, otherwise for mem_timeout
        - an obstacle is forgotten once the car centre is mem_pass beyond its end"""
        if not self.obs_memory or self.gb_max_s is None or self.cur_s is None:
            return obs
        L = self.gb_max_s
        now = self.get_clock().now().nanoseconds * 1e-9
        rel = lambda x: ((x - self.cur_s + L / 2) % L) - L / 2
        self._mem = [e for e in self._mem if rel(e["o"].s_end) > -self.mem_pass]
        for o in obs.obstacles:
            hit = None
            for e in self._mem:
                if abs(rel(e["o"].s_center) - rel(o.s_center)) < 0.5 and abs(e["o"].d_center - o.d_center) < 0.3:
                    hit = e
                    break
            if hit is None:
                self._mem.append({"o": copy.deepcopy(o), "t": now})
                continue
            u = hit["o"]
            a0, a1 = min(rel(u.s_start), rel(o.s_start)), max(rel(u.s_end), rel(o.s_end))
            dl, dr = max(u.d_left, o.d_left), min(u.d_right, o.d_right)
            if dl - dr > 0.45 or a1 - a0 > 0.45:
                hit["o"] = copy.deepcopy(o)  # not one box any more: restart from this view
            else:
                u.d_left, u.d_right, u.d_center = float(dl), float(dr), float((dl + dr) / 2.0)
                u.s_start, u.s_end = float((self.cur_s + a0) % L), float((self.cur_s + a1) % L)
                u.s_center = float((self.cur_s + (a0 + a1) / 2.0) % L)
            hit["t"] = now
        cur = self._current_path() if self._cur is not None else None
        keep = []
        for e in self._mem:
            if now - e["t"] <= self.mem_timeout:
                keep.append(e)
            elif cur is not None and cur[0][0] - 0.5 <= self.cur_s + rel(e["o"].s_center) <= cur[0][-1] + 0.5:
                keep.append(e)  # the path we are on goes around it: keep it until we are past it
        self._mem = keep
        out = ObstacleArray()
        out.obstacles = [e["o"] for e in self._mem]
        return out

    #################### [team9] MULTI-OBSTACLE SPLINE ####################
    def do_spline(self, obstacles: ObstacleArray, gb_wpnts) -> Tuple[OTWpntArray, MarkerArray]:
        """
        One spline around the closest max_obs obstacles near the raceline.
        - every left/right combination is tried
        - per combination, evasion_dist starts at evasion_dist for every obstacle and is lowered by evasion_step
          (down to evasion_min) ONLY for the obstacles whose part of the path hits the track bounds,
          so obstacle 1 can end up at 0.35 and obstacle 2 at 0.45
        - a path must keep spline_bound_mindist to the track bounds and obs_margin to EVERY obstacle ahead
        - among the feasible combinations the one with the smallest maximum curvature is published
        """
        mrks = MarkerArray()
        wpnts = OTWpntArray()
        L = self.gb_max_s
        wpnt_dist = gb_wpnts[1].s_m - gb_wpnts[0].s_m
        obstacles = copy.deepcopy(obstacles)  # _predict_obs_movement() changes obstacles in place
        close_obs = sorted(self._obs_filtering(obstacles=obstacles),
                           key=lambda o: (o.s_center - self.cur_s) % L)[:self.max_obs]
        self._cands = []
        # [team9] also obstacles the car is passing right now (centre up to 1 m behind the car centre):
        # with "% L" an obstacle 1 cm behind counted as 48 m ahead and was left out of every check
        ahead = [o for o in obstacles.obstacles
                 if -1.0 < ((o.s_center - self.cur_s + L / 2) % L) - L / 2 < 2 * self.lookahead]
        checks = [self._obs_info(o, gb_wpnts, wpnt_dist) for o in ahead]
        if len(close_obs) == 0:
            # no obstacle to plan around (passed / flickered out): finish the current path if it is still clear
            cur = self._current_path()
            if cur is not None and self._path_ok(cur[0], cur[1], checks, gb_wpnts, wpnt_dist):
                self._cands.append((cur[0], cur[1], "current", "current"))
                self.publish_candidates()
                return self._publish(cur[0], cur[1], self._cur["sides"], self._cur["line"], gb_wpnts, wpnt_dist)
            self._cur = None
            self.publish_candidates()
            return wpnts, mrks
        group = [self._obs_info(o, gb_wpnts, wpnt_dist) for o in close_obs]

        mrk = self.xy_to_point(x=gb_wpnts[group[0]["idx"]].x_m, y=gb_wpnts[group[0]["idx"]].y_m, opponent=False)
        self.closest_obs_pub.publish(mrk)

        levels = [self.evasion_dist]
        while levels[-1] - self.evasion_step > self.evasion_min + 1e-6:
            levels.append(round(levels[-1] - self.evasion_step, 3))
        if self.evasion_min < self.evasion_dist:
            levels.append(self.evasion_min)

        n = len(group)
        best = None  # (kmax, -sum ev, sides, evs, s, d)
        fallback = None  # (violation [m], kmax, sides, evs, s, d): least violating path when nothing is feasible
        for sides in itertools.product(("left", "right"), repeat=n):
            lvl = [0] * n
            while True:
                evs = [levels[i] for i in lvl]
                apex = [self._apex(g, side, ev) for g, side, ev in zip(group, sides, evs)]
                path = self._build_path(group, sides, apex)
                if path is None:
                    break  # anchors out of order (obstacles too close in s)
                s, d = path
                label = " ".join("%s%.2f" % (sd[0].upper(), ev) for sd, ev in zip(sides, evs))
                if not self._clear_of_obstacles(s, d, checks):
                    self._cands.append((s, d, "obstacle", label + " OBS"))
                    fallback = self._keep_least_bad(fallback, s, d, sides, evs, checks, gb_wpnts, wpnt_dist)
                    break  # a smaller evasion_dist only gets closer to the obstacles
                bad = self._bound_violations(s, d, gb_wpnts, wpnt_dist)
                kp = self._curv_profile(s, d)
                bad_k = np.where(kp > 1.0 / max(self.path_r_min, 0.1))[0]  # tighter than the car can follow
                if len(bad) == 0 and len(bad_k) == 0:
                    kmax = float(np.max(kp)) if len(kp) else 0.0
                    self._cands.append((s, d, "ok", label + " k%.2f" % kmax))
                    cand = (kmax, -sum(evs), sides, evs, s, d)
                    if best is None or cand[:2] < best[:2]:
                        best = cand
                    break
                # lower evasion_dist only for the obstacles next to the violating points
                # lower evasion_dist only for the obstacles next to the violating points (bound or curvature)
                culprits = {int(np.argmin([abs(s[j] - g["s_apex"]) for g in group]))
                            for j in np.concatenate([bad, bad_k]).astype(int)}
                culprits = [i for i in culprits if lvl[i] < len(levels) - 1]
                if not culprits:
                    if len(bad):
                        self._cands.append((s, d, "bound", label + " WALL"))
                    else:
                        self._cands.append((s, d, "curv", label + " R%.2f" % (1.0 / max(float(np.max(kp)), 1e-6))))
                    fallback = self._keep_least_bad(fallback, s, d, sides, evs, checks, gb_wpnts, wpnt_dist)
                    break
                for i in culprits:
                    lvl[i] += 1

        # [team9] switch only where the new path and the current one overlap at the car
        cur = self._current_path()
        new = None
        if best is not None:
            new = {"s": best[4], "d": best[5], "sides": best[2], "evs": best[3], "line": group[0]["outside"]}
        elif fallback is not None and self.use_fallback:
            # [team9] never stop for lack of a path: publish the least violating one (react steering/slow-down in
            # the controller handles the rest)
            new = {"s": fallback[4], "d": fallback[5], "sides": fallback[2], "evs": fallback[3],
                   "line": group[0]["outside"], "fallback": fallback[0]}
        chosen, why = None, ""
        if new is not None and "fallback" in new:
            if cur is not None and self._path_ok(cur[0], cur[1], checks, gb_wpnts, wpnt_dist):
                chosen, why = "cur", "keep current"
            elif (cur is not None and self._cur.get("fallback") is not None
                  and self._relaxed_ok(cur[0], cur[1], checks, gb_wpnts, wpnt_dist)
                  and self._violation(cur[0], cur[1], checks, gb_wpnts, wpnt_dist) <= new["fallback"] + self.fallback_hold):
                chosen, why = "cur", "keep current FALLBACK"  # no flip-flop between two similar fallbacks
            else:
                chosen, why = new, "FALLBACK (violates by %.2f m)" % new["fallback"]
        elif cur is None:
            chosen, why = new, "new"
        else:
            cur_ok = self._path_ok(cur[0], cur[1], checks, gb_wpnts, wpnt_dist)
            if new is not None and self._overlaps(cur, (new["s"], new["d"])):
                same = list(new["sides"]) == list(self._cur["sides"]) and list(new["evs"]) == list(self._cur["evs"])
                chosen, why = new, ("update" if same else "switch at overlap")
            elif cur_ok:
                chosen, why = "cur", "keep current"
            elif new is not None:
                chosen, why = new, "FORCED switch: current path blocked"
            else:
                why = "current path blocked, nothing feasible"

        for i, c in enumerate(self._cands):
            if new is not None and chosen is new and c[0] is new["s"]:
                self._cands[i] = (c[0], c[1], "fallback" if "fallback" in new else "chosen",
                                  c[3] + (" FALLBACK" if "fallback" in new else ""))
        if chosen == "cur":
            self._cands.append((cur[0], cur[1], "current",
                                "current " + " ".join("%s%.2f" % (sd[0].upper(), ev)
                                                      for sd, ev in zip(self._cur["sides"], self._cur["evs"]))))
        self.publish_candidates()

        if chosen is None:
            # [team9] tell drive_mux: no path around the closest obstacle near the raceline
            o0 = group[0]["obs"]
            self._blocked = (1.0, float(o0.s_end % L), float(o0.d_center))
            self._cur = None
            msg = "no feasible path for %d obstacle(s)" % n + (" (" + why + ")" if why else "")
            if msg != self._last_choice:
                self.get_logger().info("[spliner] " + msg)
                self._last_choice = msg
            # same as the original on danger: no path, and make the state machine cool down
            wpnts.header.stamp = self.get_clock().now().to_msg()
            wpnts.header.frame_id = "map"
            wpnts.side_switch = True
            self.last_switch_time = self.get_clock().now().to_msg()
            return wpnts, mrks

        if chosen != "cur":
            self._cur = {"s": chosen["s"] % L, "d": chosen["d"], "sides": chosen["sides"], "evs": chosen["evs"],
                         "line": chosen["line"], "fallback": chosen.get("fallback")}
            s, d = chosen["s"], chosen["d"]
        else:
            s, d = cur
        c = self._cur
        msg = "%s: sides=%s ev=%s" % (why, list(c["sides"]), list(c["evs"]))
        if best is not None and why == "keep current":
            msg += " | best %s %s waits for an overlap" % (list(best[2]), list(best[3]))
        if msg != self._last_choice:
            self.get_logger().info("[spliner] " + msg)
            self._last_choice = msg
        return self._publish(s, d, c["sides"], c["line"], gb_wpnts, wpnt_dist)

    def _publish(self, s, d, sides, line, gb_wpnts, wpnt_dist) -> Tuple[OTWpntArray, MarkerArray]:
        wpnts = OTWpntArray()
        mrks = MarkerArray()
        s_w = np.asarray(s) % self.gb_max_s
        d = np.asarray(d)
        resp = self.converter.get_cartesian(s_w, d)
        vs = []
        for i in range(len(s_w)):
            gi = int(s_w[i] / wpnt_dist) % self.gb_max_idx
            outside_i = "left" if gb_wpnts[gi].kappa_radpm < 0 else "right"
            side_i = "left" if d[i] > 0 else "right"
            vi = gb_wpnts[gi].vx_mps
            if abs(d[i]) > 0.1 and side_i != outside_i:
                vi *= 0.9  # inside of the curve: same slow-down as the original
            vs.append(vi)
        # [team9] speed <= sqrt(alat / curvature), braking (evasion_brake) before tight parts
        vs = np.minimum(np.array(vs), np.sqrt(self.evasion_alat_max / np.maximum(self._curv_profile(s_w, d), 1e-3)))
        ds = 0.1
        for i in range(len(vs) - 2, -1, -1):
            vs[i] = min(vs[i], np.sqrt(vs[i + 1] ** 2 + 2.0 * self.evasion_brake * ds))
        for i in range(len(s_w)):
            vi = float(vs[i])
            wpnts.wpnts.append(self.xyv_to_wpnts(x=resp[0, i], y=resp[1, i], s=s_w[i], d=d[i], v=vi, wpnts=wpnts))
            mrks.markers.append(self.xyv_to_markers(x=resp[0, i], y=resp[1, i], v=vi, mrks=mrks))

        first_side = sides[0]
        wpnts.header.stamp = self.get_clock().now().to_msg()
        wpnts.header.frame_id = "map"
        wpnts.ot_side = first_side
        wpnts.ot_line = line
        wpnts.side_switch = True if self.last_ot_side != first_side else False
        wpnts.last_switch_time = self.last_switch_time
        if self.last_ot_side != first_side:
            self.last_switch_time = self.get_clock().now().to_msg()
        self.last_ot_side = first_side
        return wpnts, mrks

    def _violation(self, s, d, checks, gb_wpnts, wpnt_dist) -> float:
        """[team9] how far [m] a path breaks the rules at its worst point: closer to the track bound than
        spline_bound_mindist, or closer to an obstacle edge than obs_margin (inside the obstacle counts in full)."""
        worst = 0.0
        for j in range(len(s)):
            if abs(d[j]) > 0.1:
                w = gb_wpnts[int((s[j] % self.gb_max_s) / wpnt_dist) % self.gb_max_idx]
                bound = abs(w.d_left) if d[j] > 0 else abs(w.d_right)
                worst = max(worst, abs(d[j]) - (bound - self.spline_bound_mindist))
        for g in checks:
            o = g["obs"]
            m = (s >= g["s0"] - 0.25) & (s <= g["s1"] + 0.25)
            if np.any(m):
                clear = np.maximum(d[m] - o.d_left, o.d_right - d[m])  # < 0: inside the obstacle
                worst = max(worst, float(np.max(self.obs_margin - clear)))
        return worst

    def _relaxed_ok(self, s, d, checks, gb_wpnts, wpnt_dist) -> bool:
        """[team9] a fallback may break obs_margin / spline_bound_mindist, but never come closer than
        fallback_obs_min to an obstacle edge (no path through an obstacle) or fallback_wall_min to the bound,
        and never be tighter than path_r_min."""
        for j in range(len(s)):
            if abs(d[j]) > 0.1:
                w = gb_wpnts[int((s[j] % self.gb_max_s) / wpnt_dist) % self.gb_max_idx]
                bound = abs(w.d_left) if d[j] > 0 else abs(w.d_right)
                if abs(d[j]) > bound - self.fallback_wall_min:
                    return False
        for g in checks:
            o = g["obs"]
            m = (s >= g["s0"] - 0.25) & (s <= g["s1"] + 0.25)
            if np.any(m) and np.min(np.maximum(d[m] - o.d_left, o.d_right - d[m])) < self.fallback_obs_min:
                return False
        kp = self._curv_profile(s, d)
        if len(kp) and np.max(kp) > 1.0 / max(self.path_r_min, 0.1):
            return False
        return len(self._unreachable(s, d)) == 0

    def _unreachable(self, s, d) -> np.ndarray:
        """[team9] indices of path points within 1.5 m ahead that the car cannot reach from where it is now:
        driving parallel to the raceline and turning at path_r_min, it moves sideways at most x^2 / (2 R) after
        x metres (+10 cm). E.g. stopped 0.8 m behind an obstacle, a path 0.4 m to the side is out of reach.
        Only used for FALLBACK paths (seed 11: fallback from a standstill right behind the obstacle); normal paths
        are not checked, since the car mid-manoeuvre is not parallel to the raceline."""
        if self.cur_d is None:
            return np.array([], dtype=int)
        x = np.asarray(s) - self.cur_s
        m = (x > 0.0) & (x <= 1.5)
        reach = 0.10 + x ** 2 / (2.0 * max(self.path_r_min, 0.1))
        return np.where(m & (np.abs(np.asarray(d) - self.cur_d) > reach))[0]

    def _keep_least_bad(self, fb, s, d, sides, evs, checks, gb_wpnts, wpnt_dist):
        if not self._relaxed_ok(s, d, checks, gb_wpnts, wpnt_dist):
            return fb  # through an obstacle / at the bound / too tight: not even a fallback
        v = self._violation(s, d, checks, gb_wpnts, wpnt_dist)
        k = self._max_curvature(s, d)
        if fb is None or (v, k) < fb[:2]:
            return (v, k, sides, evs, s, d)
        return fb

    def _current_path(self):
        """published path with s unwrapped around the car, or None (no path / the car is past its end)."""
        if self._cur is None:
            return None
        L = self.gb_max_s
        s = self._cur["s"]
        rel0 = ((s[0] - self.cur_s + L / 2) % L) - L / 2
        step = (np.diff(s) + L / 2) % L - L / 2
        s_unw = self.cur_s + rel0 + np.concatenate([[0.0], np.cumsum(step)])
        if s_unw[-1] <= self.cur_s:
            self._cur = None
            return None
        return s_unw, self._cur["d"]

    def _path_ok(self, s, d, checks, gb_wpnts, wpnt_dist) -> bool:
        return self._clear_of_obstacles(s, d, checks) and len(self._bound_violations(s, d, gb_wpnts, wpnt_dist)) == 0

    def _overlaps(self, a, b) -> bool:
        """True if both paths (s unwrapped around the car) are within switch_tol laterally over
        [car, car + switch_win] (off a path = on the raceline, d = 0)."""
        ss = np.linspace(self.cur_s, self.cur_s + self.switch_win, 7)
        da = np.interp(ss, a[0], a[1], left=0.0, right=0.0)
        db = np.interp(ss, b[0], b[1], left=0.0, right=0.0)
        return bool(np.max(np.abs(da - db)) <= self.switch_tol)

    def publish_candidates(self):
        """[team9] every side combination with its last tried evasion_dist on /planner/avoidance/candidates.
        green: published (chosen now, or the current path that is kept), magenta: published FALLBACK (nothing
        feasible, least violating path), pink: tighter than path_r_min even at evasion_min, blue: feasible (more curvature), red: track bound even at evasion_min, orange: hits an obstacle.
        Label: side + evasion_dist per obstacle (L0.45 R0.55), k = max curvature [1/m]."""
        if not self.viz_candidates:
            return
        colors = {"chosen": (0.0, 1.0, 0.0), "current": (0.0, 1.0, 0.0), "fallback": (1.0, 0.0, 1.0), "curv": (1.0, 0.6, 0.8), "ok": (0.2, 0.4, 1.0), "bound": (1.0, 0.0, 0.0), "obstacle": (1.0, 0.5, 0.0)}
        arr = MarkerArray()
        clr = Marker()
        clr.header.frame_id = "map"
        clr.header.stamp = self.get_clock().now().to_msg()
        clr.action = Marker.DELETEALL
        arr.markers.append(clr)
        for i, (s, d, status, label) in enumerate(self._cands):
            xy = self.converter.get_cartesian(np.asarray(s) % self.gb_max_s, np.asarray(d))
            line = Marker()
            line.header.frame_id = "map"
            line.header.stamp = clr.header.stamp
            line.ns = "cand"
            line.id = i
            line.type = Marker.LINE_STRIP
            line.scale.x = 0.05 if status in ("chosen", "current", "fallback") else 0.02
            line.color.r, line.color.g, line.color.b = colors[status]
            line.color.a = 1.0 if status in ("chosen", "current", "fallback") else 0.7
            line.pose.orientation.w = 1.0
            line.points = [Point(x=float(x), y=float(y), z=0.05) for x, y in zip(xy[0], xy[1])]
            arr.markers.append(line)
            txt = Marker()
            txt.header = line.header
            txt.ns = "cand_label"
            txt.id = i
            txt.type = Marker.TEXT_VIEW_FACING
            txt.scale.z = 0.12
            txt.color = copy.copy(line.color)  # own object: changing alpha must not touch the line
            txt.color.a = 1.0
            j = int(np.argmax(np.abs(d)))
            txt.pose.position.x = float(xy[0][j])
            txt.pose.position.y = float(xy[1][j])
            txt.pose.position.z = 0.2
            txt.pose.orientation.w = 1.0
            txt.text = label
            arr.markers.append(txt)
        self.cand_pub.publish(arr)

    def _obs_info(self, o: Obstacle, gb_wpnts, wpnt_dist: float) -> dict:
        """s unwrapped around the car (no lap wrap inside a path), outside of the curve, raceline index."""
        L = self.gb_max_s
        rel = ((o.s_center - self.cur_s + L / 2) % L) - L / 2
        s_c = self.cur_s + rel
        half = ((o.s_end - o.s_start) % L) / 2.0
        idx = int((s_c % L) / wpnt_dist) % self.gb_max_idx
        kappas = [gb_wpnts[(idx + i) % self.gb_max_idx].kappa_radpm for i in range(20)]
        outside = "left" if np.sum(kappas) < 0 else "right"
        return {"obs": o, "s_apex": s_c, "s0": s_c - half, "s1": s_c + half, "idx": idx, "outside": outside}

    @staticmethod
    def _apex(g: dict, side: str, ev: float) -> float:
        o = g["obs"]
        if side == "left":
            return max(o.d_left + ev, 0.0)    # raceline already clear on that side -> stay on it (original rule)
        return min(o.d_right - ev, 0.0)

    def _build_path(self, group: List[dict], sides, apex) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """Original anchors (pre 4/3/1.5, post 2/3/4, x speed scale, x1.75 when passing on the outside) before the
        first and after the last obstacle; between two obstacles back to the raceline only if there is room."""
        scale = np.clip(1.0 + self.cur_vs / self.gb_vmax, 1, 1.5)
        k = lambda g, side: scale * (1.75 if g["outside"] == side else 1.0)
        n = len(group)
        pts = [(group[0]["s_apex"] + dst * k(group[0], sides[0]), 0.0)
               for dst in (self.pre_apex_0, self.pre_apex_1, self.pre_apex_2)]
        for i in range(n):
            pts.append((group[i]["s_apex"], apex[i]))
            if i < n - 1:
                a = group[i]["s_apex"] + self.post_apex_0 * k(group[i], sides[i])
                b = group[i + 1]["s_apex"] + self.pre_apex_2 * k(group[i + 1], sides[i + 1])
                if b - a >= 0.3:
                    pts += [(a, 0.0), (b, 0.0)]
        pts += [(group[-1]["s_apex"] + dst * k(group[-1], sides[-1]), 0.0)
                for dst in (self.post_apex_0, self.post_apex_1, self.post_apex_2)]
        pts = np.array(pts)
        if np.any(np.diff(pts[:, 0]) < 0.05):
            return None
        s = np.arange(pts[0, 0], pts[-1, 0], 0.1)
        d = np.clip(Spline(x=pts[:, 0], y=pts[:, 1])(s), min(0.0, min(apex)), max(0.0, max(apex)))
        return s, d

    def _bound_violations(self, s, d, gb_wpnts, wpnt_dist) -> np.ndarray:
        """indices of points closer than spline_bound_mindist to the track bound (original rule, only off the raceline,
        only from the car's rear onwards)"""
        bad = []
        for j in range(len(s)):
            if abs(d[j]) > 0.1 and s[j] >= self.cur_s - 0.3:
                w = gb_wpnts[int((s[j] % self.gb_max_s) / wpnt_dist) % self.gb_max_idx]
                bound = abs(w.d_left) if d[j] > 0 else abs(w.d_right)
                if abs(d[j]) > bound - self.spline_bound_mindist:
                    bad.append(j)
        return np.array(bad, dtype=int)

    def _clear_of_obstacles(self, s, d, checks: List[dict]) -> bool:
        """along every obstacle (+-0.25 m in s) the path stays obs_margin outside its left or right edge"""
        for g in checks:
            o = g["obs"]
            # [team9] only the part of the path from the car's rear (0.3 m behind its centre) onwards matters
            m = (s >= g["s0"] - 0.25) & (s <= g["s1"] + 0.25) & (s >= self.cur_s - 0.3)
            if np.any(m):
                dm = d[m]
                if not np.all((dm >= o.d_left + self.obs_margin) | (dm <= o.d_right - self.obs_margin)):
                    return False
        return True

    def _curv_profile(self, s, d) -> np.ndarray:
        """curvature [1/m] of the real (x, y) path per point, averaged over 0.5 m (spline clip kinks)"""
        xy = self.converter.get_cartesian(np.asarray(s) % self.gb_max_s, np.asarray(d))
        x, y = np.asarray(xy[0], float), np.asarray(xy[1], float)
        if len(x) < 5:
            return np.zeros(len(x))
        dx, dy = np.gradient(x), np.gradient(y)
        ddx, ddy = np.gradient(dx), np.gradient(dy)
        k = np.abs(dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-9)
        k = np.convolve(k, np.ones(5) / 5, mode="same")
        k[:2], k[-2:] = k[2], k[-3]  # zero padding at the ends
        return k

    def _max_curvature(self, s, d) -> float:
        kp = self._curv_profile(s, d)
        return float(np.max(kp)) if len(kp) else 0.0

    def do_spline_original(self, obstacles: ObstacleArray, gb_wpnts: WpntArray) -> Tuple[WpntArray, MarkerArray]:
        """
        (original ForzaETH single-obstacle spline, kept for reference, not used)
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
            closest_obs = min(
                close_obs, key=lambda obs: (
                    obs.s_center - self.cur_s) % self.gb_max_s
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
            for i, dst in enumerate(spline_params):
                # scale dst linearly between 1 and 1.5 depending on the speed normalised to the max speed
                dst = dst * np.clip(1.0 + self.cur_vs / self.gb_vmax, 1, 1.5)
                # If we overtake on the outside, we smoothen the spline
                if outside == more_space:
                    si = s_apex + dst * 1.75  # TODO make parameter
                else:
                    si = s_apex + dst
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

            # Handle Wrapping of s
            evasion_s = evasion_s % self.gb_max_s

            # Do frenet conversion via conversion service for spline and create markers and wpnts
            danger_flag = False
            resp = self.converter.get_cartesian(evasion_s, evasion_d)

            # Check if a side switch is possible
            if not self._check_ot_side_possible(more_space):
                danger_flag = True

            for i in range(evasion_s.shape[0]):
                gb_wpnt_i = int((evasion_s[i] / wpnt_dist) % self.gb_max_idx)
                # Check if wpnt is too close to the trackbounds but only if spline is actually off the raceline
                if abs(evasion_d[i]) > spline_resolution:
                    tb_dist = gb_wpnts[gb_wpnt_i].d_left if more_space == "left" else gb_wpnts[gb_wpnt_i].d_right
                    if abs(evasion_d[i]) > abs(tb_dist) - self.spline_bound_mindist:
                        self.get_logger().info(
                            "Evasion trajectory too close to TRACKBOUNDS, aborting evasion"
                        )
                        danger_flag = True
                        break
                # Get V from gb wpnts and go slower if we are going through the inside
                # TODO make speed scaling ros param
                vi = gb_wpnts[gb_wpnt_i].vx_mps if outside == more_space else gb_wpnts[gb_wpnt_i].vx_mps * 0.9
                wpnts.wpnts.append(
                    self.xyv_to_wpnts(
                        x=resp[0, i], y=resp[1, i], s=evasion_s[i], d=evasion_d[i], v=vi, wpnts=wpnts)
                )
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
