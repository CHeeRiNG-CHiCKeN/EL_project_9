#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[team9] drive_mux: PP (path following) normally, TLN (lidar end-to-end) only where the spline planner is blocked.

  /drive_pp  (controller_manager_cpp, remapped) --+
  /drive_tln (tln_inference, drive_topic param) --+--> [drive_mux] --> /drive (simulator / VESC)
  /planner/avoidance/blocked (spline_planner)  ----+
  /car_state/frenet/odom (s = pose.x, d = pose.y) -+

PP -> TLN : the planner reports "blocked" for `blocked_cycles` messages in a row and the blocking obstacle ends
            less than `trigger_dist` ahead of the car.
TLN -> PP : BOTH (1) the obstacle that caused the switch has gone behind the car (its end `pass_margin` behind the
            car centre: it came closer, then moved behind) AND (2) the planner has a path again ("not blocked" for
            `unblocked_cycles` messages in a row). After `tln_timeout` the car goes back to PP anyway.
Always    : only ONE source reaches /drive; speed and steering are blended over `blend_time` at a switch;
            TLN speed is capped at `tln_speed_max`; if the active source is silent for `stale_timeout` the speed
            is set to 0 (steering kept).
Status    : /drive_mux/mode (std_msgs/String "PP" | "TLN"), and a log line at every switch.
"""
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass
class MuxParams:
    enabled: bool = True          # False: always PP (TLN never takes over)
    trigger_dist: float = 10.0    # [m] blocking obstacle end at most this far ahead to switch to TLN (planner sees 10 m)
    blocked_cycles: int = 2       # consecutive "blocked" planner messages needed (planner ~20 Hz)
    pass_margin: float = 0.3      # [m] obstacle end this far behind the car centre = passed (car rear ~0.29 m)
    unblocked_cycles: int = 2     # consecutive "not blocked" planner messages needed to return to PP
    min_tln_time: float = 0.3     # [s] stay in TLN at least this long
    tln_timeout: float = 10.0     # [s] give the car back to PP after this long in TLN
    tln_speed_max: float = 2.0    # [m/s] TLN speed cap (TLN itself never goes below its v_min 3.0)
    blend_time: float = 0.2       # [s] linear blend from the last command to the new source
    stale_timeout: float = 0.1    # [s] active source silent this long -> speed 0


class MuxLogic:
    """ROS-free decision logic (unit testable). Times in seconds."""

    def __init__(self, p: MuxParams):
        self.p = p
        self.mode = "PP"
        self.t_switch = -1e9
        self.blocked_count = 0
        self.unblocked_count = 0
        self.passed = False                                       # switch obstacle is behind the car
        self.target_s_end: Optional[float] = None
        self.track_len = 0.0
        self.s: Optional[float] = None
        self.d: Optional[float] = None
        self.last_out: Optional[Tuple[float, float]] = None      # (steer, speed) last published
        self.blend_from: Optional[Tuple[float, float]] = None
        self.last_msg_t = {"PP": None, "TLN": None}
        self.events = []                                          # (t, text) for logging

    # ---------------- helpers ----------------
    def _rel(self, a: float, b: float) -> float:
        """a - b along the track, wrapped to [-L/2, L/2) (plain difference if the length is unknown)"""
        L = self.track_len
        if L <= 0.0:
            return a - b
        return ((a - b + L / 2.0) % L) - L / 2.0

    def _switch(self, t: float, mode: str, why: str):
        if mode == self.mode:
            return
        self.mode = mode
        self.t_switch = t
        self.blend_from = self.last_out
        self.events.append((t, f"-> {mode}: {why}"))
        self.passed = False
        self.unblocked_count = 0
        if mode == "PP":
            self.target_s_end = None
            self.blocked_count = 0

    # ---------------- inputs ----------------
    def on_frenet(self, s: float, d: float):
        self.s, self.d = s, d

    def on_blocked(self, t: float, data):
        """data = [blocked 0/1, s_end of the blocking obstacle, its d, track length]"""
        if len(data) >= 4 and data[3] > 0.0:
            self.track_len = float(data[3])
        blocked = len(data) >= 2 and data[0] > 0.5
        self.blocked_count = self.blocked_count + 1 if blocked else 0
        self.unblocked_count = 0 if blocked else self.unblocked_count + 1
        if self.mode == "TLN":
            self.check_exit(t)
            return
        if not self.p.enabled or self.mode != "PP" or not blocked or self.s is None:
            return
        ahead = self._rel(float(data[1]), self.s)
        if self.blocked_count >= self.p.blocked_cycles and 0.0 < ahead <= self.p.trigger_dist:
            self.target_s_end = float(data[1])
            self._switch(t, "TLN", f"planner blocked, obstacle ends {ahead:.2f} m ahead")

    def check_exit(self, t: float):
        if self.mode != "TLN":
            return
        if not self.p.enabled:
            self._switch(t, "PP", "mux disabled")
            return
        if t - self.t_switch > self.p.tln_timeout:
            self._switch(t, "PP", f"TLN timeout {self.p.tln_timeout:.1f} s")
            return
        if self.s is None or self.target_s_end is None:
            return
        past = self._rel(self.s, self.target_s_end)          # > 0: obstacle end is behind the car centre
        if not self.passed and past >= self.p.pass_margin:
            self.passed = True
            self.events.append((t, f"obstacle passed (its end {past:.2f} m behind the car centre)"))
        if (self.passed and self.unblocked_count >= self.p.unblocked_cycles
                and t - self.t_switch >= self.p.min_tln_time):
            self._switch(t, "PP", f"obstacle passed and the planner has a path again ({past:.2f} m past it)")

    def on_drive(self, t: float, source: str, steer: float, speed: float) -> Optional[Tuple[float, float]]:
        """a command from PP or TLN arrived: returns the (steer, speed) to publish, or None"""
        self.last_msg_t[source] = t
        self.check_exit(t)
        if source != self.mode:
            return None
        if source == "TLN":
            speed = min(speed, self.p.tln_speed_max)
        if self.blend_from is not None and self.p.blend_time > 0.0 and t - self.t_switch < self.p.blend_time:
            a = (t - self.t_switch) / self.p.blend_time
            steer = (1.0 - a) * self.blend_from[0] + a * steer
            speed = (1.0 - a) * self.blend_from[1] + a * speed
        self.last_out = (steer, speed)
        return self.last_out

    def stale(self, t: float) -> Optional[Tuple[float, float]]:
        """timer: the active source went silent -> (last steer, 0 speed), else None"""
        lt = self.last_msg_t.get(self.mode)
        if self.last_out is None or lt is None or t - lt <= self.p.stale_timeout:
            return None
        self.last_out = (self.last_out[0], 0.0)
        return self.last_out


# ======================= ROS 2 node =======================
def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rcl_interfaces.msg import SetParametersResult
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32MultiArray, String

    class DriveMux(Node):
        def __init__(self):
            super().__init__('drive_mux')
            defaults = MuxParams()
            for k, v in vars(defaults).items():
                self.declare_parameter(k, v)
            for k, v in (('pp_topic', '/drive_pp'), ('tln_topic', '/drive_tln'), ('out_topic', '/drive'),
                         ('blocked_topic', '/planner/avoidance/blocked'),
                         ('frenet_topic', '/car_state/frenet/odom')):
                self.declare_parameter(k, v)
            self.logic = MuxLogic(MuxParams(**{k: self.get_parameter(k).value for k in vars(defaults)}))
            self.add_on_set_parameters_callback(self._on_params)
            g = lambda k: str(self.get_parameter(k).value)
            self.pub = self.create_publisher(AckermannDriveStamped, g('out_topic'), 10)
            self.mode_pub = self.create_publisher(String, '/drive_mux/mode', 10)
            self.create_subscription(AckermannDriveStamped, g('pp_topic'), lambda m: self._drive(m, "PP"), 10)
            self.create_subscription(AckermannDriveStamped, g('tln_topic'), lambda m: self._drive(m, "TLN"), 10)
            self.create_subscription(Float32MultiArray, g('blocked_topic'), self._blocked, 10)
            self.create_subscription(Odometry, g('frenet_topic'), self._frenet, 10)
            self.create_timer(0.02, self._timer)
            self._n_events = 0
            self.get_logger().info(f"[drive_mux] {g('pp_topic')} / {g('tln_topic')} -> {g('out_topic')}, "
                                   f"params {vars(self.logic.p)}")

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_params(self, params):
            for prm in params:
                if hasattr(self.logic.p, prm.name):
                    cur = getattr(self.logic.p, prm.name)
                    setattr(self.logic.p, prm.name, type(cur)(prm.value))
            return SetParametersResult(successful=True)

        def _publish(self, out, stamp=None):
            msg = AckermannDriveStamped()
            if stamp is not None:
                msg.header = stamp
            msg.drive.steering_angle = float(out[0])
            msg.drive.speed = float(out[1])
            self.pub.publish(msg)

        def _flush_events(self):
            ev = self.logic.events
            while self._n_events < len(ev):
                self.get_logger().info("[drive_mux] " + ev[self._n_events][1])
                self.mode_pub.publish(String(data=self.logic.mode))
                self._n_events += 1

        def _drive(self, m, source):
            out = self.logic.on_drive(self._now(), source, m.drive.steering_angle, m.drive.speed)
            if out is not None:
                self._publish(out, m.header)
            self._flush_events()

        def _blocked(self, m):
            self.logic.on_blocked(self._now(), list(m.data))
            self._flush_events()

        def _frenet(self, m):
            self.logic.on_frenet(m.pose.pose.position.x, m.pose.pose.position.y)

        def _timer(self):
            t = self._now()
            self.logic.check_exit(t)
            out = self.logic.stale(t)
            if out is not None:
                self._publish(out)
            self._flush_events()

    rclpy.init(args=args)
    node = DriveMux()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
