"""Single Pure Pursuit controller with frozen profile and path speed preview."""
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from controller.controller_manager import Controller
from path_speed_preview import preview_speed_limit, pursuit_target, passing_limit, visibility_speed_limit
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data


class EvaluationPP(Controller):
    def __init__(self):
        self.profile = json.loads(Path(__file__).with_name('eval_profile.json').read_text())
        if self.profile['pose_source'] != 'pf':
            raise RuntimeError('Evaluation requires sensor-based localization')
        super().__init__()
        self.visibility_scan=None
        self.visibility_scan_time=0.
        if self.profile.get('visibility_braking'):
            self.visibility_subscription=self.create_subscription(
                LaserScan,'/scan',self.visibility_scan_cb,qos_profile_sensor_data)

    def init_pp_controller(self):
        super().init_pp_controller()
        gap = float(self.profile['trailing_gap'])
        self.l1_params['trailing_gap'] = gap
        self.pp_controller.trailing_gap = gap
        for name,value in self.profile.get('pp_parameters',{}).items():
            self.l1_params[name] = float(value)
            setattr(self.pp_controller,name,float(value))
        # The stock PP measures distance from the global raceline. During
        # avoidance that is intentional displacement, not tracking error.
        if self.profile.get('path_relative_error',False):
            self.pp_controller.calc_lateral_error_norm = self.path_lateral_error_norm
        self.stock_target = self.pp_controller.calc_L1_point
        self.pp_controller.calc_L1_point = self.metric_target

    def visibility_scan_cb(self,message):
        self.visibility_scan=message
        self.visibility_scan_time=time.monotonic()

    def metric_target(self, error):
        # Keep the stock nearest-index and speed-controller curvature updates.
        _, distance = self.stock_target(error)
        path = self.pp_controller.waypoint_array_in_map
        i = self.pp_controller.idx_nearest_waypoint
        # Keep fine steering for speed-limited gaps but avoid very short
        # lookahead while accelerating out of a stop on open road.
        if np.min(path[i:i+10,2]) > 1.5:
            distance = max(distance,self.profile.get('open_min',.95))
        return pursuit_target(self.pp_controller.waypoint_array_in_map[:,:2],
                              self.pp_controller.position_in_map, distance)

    def path_lateral_error_norm(self):
        xy = np.asarray(self.waypoint_array_in_map)[:,:2]
        point = np.asarray(self.position_in_map).reshape(-1)[:2]
        if len(xy)<2:
            return .5,1.0
        segment = np.diff(xy,axis=0)
        fraction = np.clip(np.sum((point-xy[:-1])*segment,axis=1)/
                           np.maximum(np.sum(segment*segment,axis=1),1e-12),0.,1.)
        projection = xy[:-1]+fraction[:,None]*segment
        error = float(np.min(np.linalg.norm(projection-point,axis=1)))
        return min(error,.5),error

    def state_cb(self, message):
        self.state = message.data.rsplit('.',1)[-1]

    def odom_cb(self, message):
        super().odom_cb(message)
        self.filtered_yaw_rate = message.twist.twist.angular.z

    def obstacle_cb(self, message):
        super().obstacle_cb(message)
        self.observed = message.obstacles

    def local_waypoint_cb(self, message):
        super().local_waypoint_cb(message)
        path = self.waypoint_array_in_map
        if len(path) >= 2:
            if hasattr(message,'wpnts'):
                self.path_sd = (path[:,4],np.array([w.d_m for w in message.wpnts]))
            tangent = np.gradient(path[:,:2],axis=0)
            valid = np.hypot(tangent[:,0],tangent[:,1]) > 1e-6
            path[valid,6] = np.arctan2(tangent[valid,1],tangent[valid,0])

    def pp_cycle(self):
        original = self.position_in_map
        if original is None or self.waypoint_array_in_map is None or len(self.waypoint_array_in_map)<2:
            return 0.,0.
        rate = getattr(self,'filtered_yaw_rate',0.)
        if not math.isfinite(rate) or not math.isfinite(self.speed_now):
            return 0.,0.
        # Approximate sensor-to-actuator latency. Never integrate predictions
        # back into the estimator or use them to reduce braking distance.
        dt = self.profile.get('prediction_time',0.)
        if dt and original.size == 3:
            yaw = original.reshape(-1)[2]
            turn = dt*float(np.clip(rate,-5.,5.))
            travel = dt*max(0.,self.speed_now)
            self.position_in_map = original + np.array([
                travel*math.cos(yaw+turn*.5),travel*math.sin(yaw+turn*.5),turn])
        try:
            speed, steer = super().pp_cycle()
        finally:
            self.position_in_map = original
        if not math.isfinite(speed) or not math.isfinite(steer):
            return 0.0, 0.0
        if self.waypoint_array_in_map is None or self.position_in_map is None:
            return 0.0, 0.0
        cap = preview_speed_limit(self.waypoint_array_in_map,self.position_in_map,
                                  self.speed_now,self.profile['preview_lateral_accel'],
                                  self.profile['preview_braking'],
                                  self.profile.get('reaction_time', .15),
                                  self.profile.get('front_reserve', .35))
        if getattr(self,'observed',None):
            cap=min(cap,passing_limit(self.observed,self.position_in_map_frenet,
                getattr(self,'path_sd',None),self.track_length,self.speed_now))
        if self.profile.get('visibility_braking'):
            scan=self.visibility_scan
            if scan is None or time.monotonic()-self.visibility_scan_time>.6:
                return 0.,float(steer)
            cap=min(cap,visibility_speed_limit(
                self.waypoint_array_in_map,self.position_in_map,scan.ranges,
                scan.angle_min,scan.angle_increment,scan.range_max,
                braking=self.profile['visibility_braking']))
        # PP may request more curvature than the reference path while
        # correcting a lateral error. Apply the bicycle-model speed bound
        # to the actual steering demand as well as the previewed path.
        accel=self.profile.get('steering_accel')
        if accel and abs(steer) > .01:
            kappa=math.tan(min(abs(steer),1.0))/self.pp_controller.wheelbase
            cap=min(cap,math.sqrt(accel/kappa))
        # The stock stale-path stop returns integer zeros. Ackermann's
        # generated ROS message rejects integers even for a stop command.
        return float(max(0.0,min(speed,cap,self.profile.get('top_speed',8.)))), float(steer)


def main():
    rclpy.init()
    node = EvaluationPP()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
