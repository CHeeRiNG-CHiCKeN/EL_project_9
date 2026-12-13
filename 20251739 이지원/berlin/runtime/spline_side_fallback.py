"""Try both avoidance sides and retain the accepted side for each obstacle."""
from copy import deepcopy
import os

import rclpy
from forza_trial_spliner import ObstacleSpliner
from static_obstacle_corridor import overlaps_raceline


class SideFallbackSpliner(ObstacleSpliner):
    def __init__(self):
        self.adaptive_approach = os.environ.get('FORZA_SPLINE_ADAPTIVE_APPROACH', 'false') == 'true'
        self.joint_obstacles = os.environ.get('FORZA_SPLINE_JOINT_OBSTACLES', 'false') == 'true'
        self.merge_distance=float(os.environ.get('FORZA_SPLINE_GROUP_DISTANCE','2.0'))
        self.narrow_passage=os.environ.get('FORZA_NARROW_PASSAGE','false')=='true'
        self.rank_candidates=os.environ.get('FORZA_RANK_CLEARANCE','false')=='true'
        self.planned_obstacle = None
        self.planned_bounds = None
        self.planned_interval = None
        self.committed_obstacle = None
        self.committed_bounds = None
        self.committed_interval = None
        self.side_committed = False
        self.try_other_side = False
        super().__init__()

    def _obs_filtering(self, obstacles):
        selected = []
        for obstacle in obstacles.obstacles:
            if obstacle.is_static:
                # Include objects in an adjacent avoidance lane before moving
                # there; filtering solely by current/global lane discovers
                # the second half of a chicane too late.
                if min(obstacle.d_right,obstacle.d_left)>max(0.,self.cur_d)+1.2 or max(obstacle.d_right,obstacle.d_left)<min(0.,self.cur_d)-1.2:
                    continue
            elif abs(obstacle.d_center) >= self.obs_traj_tresh:
                continue
            # Prediction updates its argument in place. Preserve the sensor
            # message so retries do not repeatedly move a static obstacle.
            predicted = self._predict_obs_movement(deepcopy(obstacle))
            half_track = self.gb_max_s / 2
            gap = (predicted.s_center - self.cur_s + half_track) % self.gb_max_s - half_track
            behind_limit = -max(1.0, self.post_apex_2) - 0.5 if predicted.is_static else 0.0
            if behind_limit <= gap < self.lookahead:
                selected.append(predicted)
        half_track = self.gb_max_s / 2
        selected.sort(key=lambda obstacle: (
            obstacle.s_center - self.cur_s + half_track) % self.gb_max_s - half_track)
        grouped = []
        for obstacle in selected:
            half_track = self.gb_max_s / 2
            center = (obstacle.s_center - self.cur_s + half_track) % self.gb_max_s - half_track
            half_length = (obstacle.s_end - obstacle.s_start) % self.gb_max_s / 2
            lower, upper = center - half_length, center + half_length
            # Do not return to the race line in the short space between close
            # static obstacles. Plan one side around their shared interval.
            merge_distance = max(1.0, self.post_apex_2,getattr(self,'merge_distance',2.0))
            if (grouped and obstacle.is_static and grouped[-1][0].is_static
                    and lower <= grouped[-1][2] + merge_distance):
                merged, start, end = grouped[-1]
                start, end = min(start, lower), max(end, upper)
                merged.s_start = float((self.cur_s + start) % self.gb_max_s)
                merged.s_end = float((self.cur_s + end) % self.gb_max_s)
                merged.s_center = float((self.cur_s + (start + end) / 2) % self.gb_max_s)
                merged.d_right = float(min(merged.d_right, obstacle.d_right))
                merged.d_left = float(max(merged.d_left, obstacle.d_left))
                merged.d_center = float((merged.d_right + merged.d_left) / 2)
                grouped[-1] = merged, start, end
            else:
                grouped.append((obstacle, lower, upper))
        return [obstacle for obstacle, start, end in grouped if end > -0.35]

    def _more_space(self, obstacle, gb_wpnts, gb_idxs):
        self.planned_obstacle = obstacle.s_center
        self.planned_bounds = obstacle.d_right, obstacle.d_left
        self.planned_interval = obstacle.s_start, obstacle.s_end
        if self.committed_obstacle is not None:
            half_track = self.gb_max_s / 2
            separation = (self.planned_obstacle - self.committed_obstacle + half_track) % self.gb_max_s
            self.side_committed = abs(separation - half_track) < 0.75
            if self.committed_interval is not None:
                start, end = self.committed_interval
                span = (end - start) % self.gb_max_s
                local = (self.planned_obstacle - start + half_track) % self.gb_max_s - half_track
                self.side_committed = self.side_committed or -0.35 <= local <= span + 0.35
            if self.side_committed and self.committed_bounds is not None:
                edge_change = max(abs(obstacle.d_right - self.committed_bounds[0]),
                                  abs(obstacle.d_left - self.committed_bounds[1]))
                # A new observation can expose another face or another object.
                # Reconsider an old decision while lateral switching remains
                # allowed by the stock planner.
                if edge_change > 0.15 and abs(self.cur_d) < 0.20:
                    self.side_committed = False
        if self.side_committed:
            side = self.last_ot_side
        else:
            side, apex = super()._more_space(obstacle, gb_wpnts, gb_idxs)
            if not self.try_other_side:
                return side, apex
            side = 'right' if side == 'left' else 'left'
        if side == 'right':
            return side, min(0., obstacle.d_right - self.evasion_dist)
        return side, max(0., obstacle.d_left + self.evasion_dist)

    def do_spline(self, obstacles, gb_wpnts):
        if getattr(self,'joint_obstacles',False):
            return self._validated_spline(obstacles,gb_wpnts)
        switch_time = self.last_switch_time
        if self.committed_obstacle is not None:
            end = (self.committed_interval[1] if self.committed_interval is not None
                   else self.committed_obstacle)
            distance_since_end = (self.cur_s - end) % self.gb_max_s
            if 0.35 < distance_since_end < self.gb_max_s / 2:
                self.committed_obstacle = None
                self.committed_bounds = None
                self.committed_interval = None
        signature=tuple(sorted((o.id,round(o.d_right,1),round(o.d_left,1),o.is_static)
                               for o in obstacles.obstacles))
        reconsider=(abs(self.cur_d)<.20 and signature!=getattr(self,'ranked_signature',None))
        if getattr(self,'rank_candidates',False) and (self.committed_obstacle is None or reconsider):
            self.ranked_signature=signature
            if reconsider:self.committed_obstacle=self.committed_bounds=self.committed_interval=None
            return self._ranked_spline(obstacles,gb_wpnts)
        self.planned_obstacle = None
        self.side_committed = False
        preferred_clearance = self.evasion_dist
        clearances = [preferred_clearance]
        clearances.extend(value for value in (0.45, 0.40) if value < preferred_clearance)
        if getattr(self,'narrow_passage',False):
            clearances.extend(value for value in (.30,.25,.22,.20,.185) if value<preferred_clearance)
        approach = self.pre_apex_0, self.pre_apex_1, self.pre_apex_2
        departure = self.post_apex_0, self.post_apex_1, self.post_apex_2
        approach_scales = (1.0, 0.75, 0.5) if self.adaptive_approach else (1.0,)
        try:
            for approach_scale,departure_scale in ((a,d) for a in approach_scales for d in (1.,.75,.5)):
                # Retry the same spline with shorter entry knots when its long
                # transition intersects a narrow corridor. Wall checks and the
                # obstacle clearance remain in force for every candidate.
                self.pre_apex_0, self.pre_apex_1, self.pre_apex_2 = (
                    value * approach_scale for value in approach)
                self.post_apex_0,self.post_apex_1,self.post_apex_2 = (value*departure_scale for value in departure)
                for clearance in clearances:
                    self.evasion_dist = clearance
                    self.last_switch_time = switch_time
                    waypoints, markers = super().do_spline_single(obstacles, gb_wpnts)
                    if not waypoints.wpnts and not self.side_committed and self.planned_obstacle is not None:
                        self.last_switch_time = switch_time
                        self.try_other_side = True
                        try:
                            waypoints, markers = super().do_spline_single(obstacles, gb_wpnts)
                        finally:
                            self.try_other_side = False
                    if waypoints.wpnts or self.planned_obstacle is None:
                        break
                if waypoints.wpnts or self.planned_obstacle is None:
                    break
        finally:
            self.evasion_dist = preferred_clearance
            self.pre_apex_0, self.pre_apex_1, self.pre_apex_2 = approach
            self.post_apex_0, self.post_apex_1, self.post_apex_2 = departure
        if waypoints.wpnts and approach_scale < 1.0:
            self.get_logger().info(
                f'Validated shorter spline approach scale={approach_scale:.2f}',
                throttle_duration_sec=2.0)
        if waypoints.wpnts and clearance < preferred_clearance:
            self.get_logger().info(
                f'Validated narrower avoidance clearance={clearance:.2f} m',
                throttle_duration_sec=2.0)
        if waypoints.wpnts and getattr(self,'narrow_passage',False) and clearance<.40:
            # Slow only the tighter candidate. Distances are measured obstacle
            # edge to vehicle center; 0.155 m is the configured half width.
            speed_cap=max(.35,min(1.5,8.*(clearance-.155)+.35))
            for waypoint in waypoints.wpnts:
                waypoint.vx_mps=min(waypoint.vx_mps,speed_cap)
        if waypoints.wpnts and not self.side_committed:
            self.committed_obstacle = self.planned_obstacle
            self.committed_bounds = self.planned_bounds
        if waypoints.wpnts:
            self.committed_interval = self.planned_interval
        elif self.planned_obstacle is not None:
            # A currently observed maneuver was rejected, unlike a temporary
            # detection dropout. Invalidate cached geometry immediately.
            waypoints.ot_side='blocked'
            self.last_switch_time=switch_time
        return waypoints, markers

    def _path_margin(self,path,obstacles,track,occlusion_aware=False):
        margin=float('inf');spacing=track[1].s_m-track[0].s_m
        # A nominally clear path can require an unreachable last-moment lane
        # change. Screen its entry using current lateral state and turn bound.
        if path.wpnts:
            slope=float(max(-.75,min(.75,getattr(self,'cur_vd',0.)/max(abs(self.cur_vs),.3))))
            turn_bound=float(self.get_parameter('max_path_curvature').value)
            for obj in obstacles.obstacles:
                front=(obj.s_start-self.cur_s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
                if not obj.is_static or not -.35<front<2.5:continue
                point=min(path.wpnts,key=lambda w:abs((w.s_m-obj.s_start+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2))
                room=max(0.,front-.25)
                change=abs(point.d_m-self.cur_d-slope*room)
                if change>.5*turn_bound*room*room+.04:return -float('inf')
        for point in path.wpnts:
            ahead=(point.s_m-self.cur_s+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
            if ahead<-.35:continue
            bound=track[int(point.s_m/spacing)%self.gb_max_idx]
            margin=min(margin,abs(bound.d_left)-point.d_m-.155,
                       abs(bound.d_right)+point.d_m-.155)
            for obj in obstacles.obstacles:
                delta=(point.s_m-obj.s_center+self.gb_max_s/2)%self.gb_max_s-self.gb_max_s/2
                extent=(obj.s_end-obj.s_start)%self.gb_max_s/2+.35
                if abs(delta)<=extent:
                    gap=max(obj.d_right-point.d_m,point.d_m-obj.d_left)-.155
                    if occlusion_aware and (self.cur_d-obj.d_center)*(point.d_m-obj.d_center)<0:
                        # Penalize passing the unseen side by a radius derived
                        # from observed extent. This ranks candidates only;
                        # it never assumes an evaluation object's true size.
                        gap-=abs(obj.d_left-obj.d_right)/2
                    margin=min(margin,gap)
        return margin

    def _ranked_spline(self,obstacles,track):
        # Compare both sides before commitment, including wall clearance.
        # A large obstacle offset can still be a poor choice near a wall.
        fields=('planned_obstacle','planned_bounds','planned_interval','committed_obstacle',
                'committed_bounds','committed_interval','side_committed','try_other_side',
                'last_ot_side','last_switch_time','evasion_dist')
        original={key:deepcopy(getattr(self,key)) for key in fields}
        best=None;self.rank_candidates=False
        self.defer_markers=True
        try:
            for clearance in (original['evasion_dist'],.30,.22,.185):
                for other in (False,True):
                    for key,value in original.items():setattr(self,key,deepcopy(value))
                    self.evasion_dist=clearance;self.try_other_side=other
                    path,markers=self.do_spline(deepcopy(obstacles),track)
                    if not path.wpnts:continue
                    margin=self._path_margin(path,obstacles,track)
                    if not .005<margin<float('inf'):continue
                    score=(self._path_margin(path,obstacles,track,True),margin,
                           -sum(abs(w.d_m) for w in path.wpnts)/len(path.wpnts))
                    if best is None or score>best[0]:
                        best=(score,path,markers,{key:deepcopy(getattr(self,key)) for key in fields})
            for key,value in original.items():setattr(self,key,value)
            if best is not None:
                _,path,markers,state=best
                for key,value in state.items():setattr(self,key,value)
                self.evasion_dist=original['evasion_dist'];self.try_other_side=False
                if not markers.markers:
                    for w in path.wpnts:
                        markers.markers.append(self.xyv_to_markers(
                            x=w.x_m,y=w.y_m,v=w.vx_mps,mrks=markers))
                return path,markers
            path.wpnts=[];path.ot_side='blocked';markers.markers=[]
            return path,markers
        except BaseException:
            for key,value in original.items():setattr(self,key,value)
            raise
        finally:
            self.defer_markers=False
            self.rank_candidates=True

    def _validated_spline(self,obstacles,gb_wpnts):
        # One planner with multiple geometric candidates. Every candidate is
        # checked against all observed objects and unchanged footprint bounds.
        preferred=self.evasion_dist
        side,stamp=self.last_ot_side,self.last_switch_time
        try:
            for clearance in (preferred,.45,.40,.35):
                if clearance>preferred:continue
                self.evasion_dist=clearance
                self.last_ot_side,self.last_switch_time=side,stamp
                waypoints,markers=super().do_spline(deepcopy(obstacles),gb_wpnts)
                if waypoints.wpnts or waypoints.ot_side!='blocked':break
            return waypoints,markers
        finally:
            self.evasion_dist=preferred


if __name__ == '__main__':
    rclpy.init()
    node = SideFallbackSpliner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
