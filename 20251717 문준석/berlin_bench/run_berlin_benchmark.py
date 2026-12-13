#!/usr/bin/env python3
"""Berlin benchmark matrix runner for the shield_mppi stack.

For each (seed, num_obstacles) cell:
  1. ros2 launch race_manager race_manager_launch.xml (plot:=false) spawns obstacles
     and scores the run into its own race_result JSON.
  2. A small in-process rclpy node watches /sim/collision. On a collision it
     waits RECOVERY_DELAY_S for the car to settle, then publishes /initialpose
     back to the start line -- the same thing README.md says a human operator
     does with RViz's "2D Pose Estimate" -- so laps keep accumulating toward
     the 10-lap cap instead of the run permanently stalling after one hit.
  3. The cell ends at ATTEMPT_TIMEOUT_S wall-clock or MAX_LAPS laps_completed,
     whichever comes first. The race_manager launch is sent SIGINT (="Ctrl-C")
     exactly like manual use, then the resulting JSON is read back.

Assumes base_system_launch.xml (map_name:=berlin, sim:=true) and the three
shield_mppi launch files (r3.c / r3.oo / r3.ss) are already running -- this
script only cycles the obstacle/scoring layer and the car's position between
cells, it does not restart the simulator or the controller stack.

If a cell's race_manager process dies within STARTUP_GRACE_S with zero laps
and zero collisions logged (a crash, not a driving outcome), it is retried
up to MAX_SESSION_RETRIES times. "first session" in the report is always
attempt #1; "scored session" is whichever attempt's JSON is kept (the last
one run for that cell -- identical to the first unless a retry happened).
"""
import itertools
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped

RACE_STACK = Path.home() / "forza_ws" / "race_stack"
MAP_NAME = "berlin"
WPNTS_FILE = RACE_STACK / "stack_master" / "maps" / MAP_NAME / "global_waypoints.json"
RESULT_ROOT = RACE_STACK / "race_result" / "berlin_bench"

SEEDS = [6259, 7919, 3571, 5179, 8623]
OBSTACLE_COUNTS = [1, 3, 5]

ATTEMPT_TIMEOUT_S = float(os.environ.get("BENCH_TIMEOUT_S", 180.0))
MAX_LAPS = int(os.environ.get("BENCH_MAX_LAPS", 10))
RECOVERY_DELAY_S = 1.0
STARTUP_GRACE_S = 5.0
MAX_SESSION_RETRIES = 3
POLL_S = 0.5


def start_pose():
    data = json.loads(WPNTS_FILE.read_text())
    w0 = data["global_traj_wpnts_iqp"]["wpnts"][0]
    return w0["x_m"], w0["y_m"], w0["psi_rad"]


def launch_race_manager(seed, num_obstacles, log_dir, logfile_path):
    log_dir.mkdir(parents=True, exist_ok=True)
    cmd = [
        "ros2", "launch", "race_manager", "race_manager_launch.xml",
        f"map_name:={MAP_NAME}",
        f"seed:={seed}",
        f"num_obstacles:={num_obstacles}",
        f"log_dir:={log_dir}",
        "plot:=false",
    ]
    logfile = open(logfile_path, "w")
    proc = subprocess.Popen(
        cmd, stdout=logfile, stderr=subprocess.STDOUT,
        preexec_fn=os.setsid, cwd=str(RACE_STACK),
    )
    return proc, logfile


def stop_process(proc, timeout=10):
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=timeout)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=5)
        except Exception:
            pass


def latest_json(log_dir):
    files = sorted(log_dir.glob("race_result_*.json"))
    return files[-1] if files else None


class RecoverySupervisor(Node):
    """Auto-recovery: teleport the car back to the start line after a
    collision, same effect as an operator's /initialpose in RViz."""

    def __init__(self, pose0, node_name):
        super().__init__(node_name)
        self.x0, self.y0, self.psi0 = pose0
        self.collision_state = "none"
        self.first_collision_t = None
        self.t0 = time.monotonic()
        self._pending_recover_at = None
        qos = QoSProfile(depth=10)
        self.create_subscription(String, "/sim/collision", self._on_collision, qos)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.create_timer(0.2, self._tick)

    def _on_collision(self, msg):
        if msg.data in ("obstacle", "wall") and self.collision_state == "none":
            if self.first_collision_t is None:
                self.first_collision_t = time.monotonic() - self.t0
            self._pending_recover_at = time.monotonic() + RECOVERY_DELAY_S
        self.collision_state = msg.data

    def _tick(self):
        if self._pending_recover_at is not None and time.monotonic() >= self._pending_recover_at:
            self._pending_recover_at = None
            self._recover()

    def _recover(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = self.x0
        msg.pose.pose.position.y = self.y0
        msg.pose.pose.orientation.z = math.sin(self.psi0 / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.psi0 / 2.0)
        self.pub.publish(msg)
        self.get_logger().info("auto-recovery: teleported car back to the start line")


def run_one_attempt(seed, num_obstacles, cell_dir, attempt_idx, pose0):
    attempt_dir = cell_dir / f"attempt_{attempt_idx}"
    logfile_path = attempt_dir / "race_manager_stdout.log"
    attempt_dir.mkdir(parents=True, exist_ok=True)
    proc, logfile = launch_race_manager(seed, num_obstacles, attempt_dir, logfile_path)

    rclpy.init(args=None)
    node = RecoverySupervisor(pose0, node_name=f"bench_recovery_{seed}_{num_obstacles}_{attempt_idx}")

    start = time.monotonic()
    json_path = None
    laps_completed = 0
    crashed_early = False
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=POLL_S)
            elapsed = time.monotonic() - start

            if proc.poll() is not None and elapsed < STARTUP_GRACE_S:
                crashed_early = True
                break

            json_path = latest_json(attempt_dir)
            if json_path is not None:
                try:
                    data = json.loads(json_path.read_text())
                    laps_completed = data.get("laps_completed", 0)
                except (json.JSONDecodeError, OSError):
                    pass

            if laps_completed >= MAX_LAPS:
                break
            if elapsed >= ATTEMPT_TIMEOUT_S:
                break
    finally:
        stop_process(proc)
        logfile.close()
        node.destroy_node()
        rclpy.shutdown()

    # Give the scorer's atomic os.replace a moment in case we raced the final write
    time.sleep(0.5)
    json_path = latest_json(attempt_dir)
    data = json.loads(json_path.read_text()) if json_path else None

    produced_signal = (data is not None) and (
        data.get("laps_completed", 0) > 0 or data.get("collisions", {}).get("total", 0) > 0
    )
    is_crash = crashed_early and not produced_signal

    return {
        "data": data,
        "json_path": str(json_path) if json_path else None,
        "elapsed_s": round(time.monotonic() - start, 1),
        "is_crash": is_crash,
        "stdout_log": str(logfile_path),
    }


def classify_first_failure(result):
    data = result["data"]
    if data is None:
        return "crash (no log produced)"
    events = data.get("collision_events", [])
    if events:
        return f"충돌:{events[0]['kind']} (t={events[0]['t']}s, lap {events[0]['lap']})"
    if data.get("laps_completed", 0) >= MAX_LAPS:
        return "없음 (10랩 완료)"
    return f"시간초과 ({ATTEMPT_TIMEOUT_S:.0f}s, 충돌 0건)"


def run_cell(seed, num_obstacles, pose0):
    cell_dir = RESULT_ROOT / f"seed_{seed}_obs_{num_obstacles}"
    first_result = None
    result = None
    for attempt_idx in range(1, MAX_SESSION_RETRIES + 1):
        result = run_one_attempt(seed, num_obstacles, cell_dir, attempt_idx, pose0)
        if first_result is None:
            first_result = result
        if not result["is_crash"]:
            break
        print(f"  [retry] attempt {attempt_idx} crashed with no progress, retrying...",
              file=sys.stderr)

    data = result["data"] or {}
    laps = data.get("laps", [])
    avg_lap = round(sum(l["time"] for l in laps) / len(laps), 3) if laps else None

    return {
        "seed": seed,
        "num_obstacles": num_obstacles,
        "first_session_laps_completed": first_result["data"].get("laps_completed", 0)
            if first_result["data"] else 0,
        "scored_session_laps_completed": data.get("laps_completed", 0),
        "scored_session_best_lap_s": data.get("best_lap"),
        "scored_session_avg_lap_s": avg_lap,
        "first_failure_cause": classify_first_failure(result),
        "json_path": result["json_path"],
    }


def main():
    RESULT_ROOT.mkdir(parents=True, exist_ok=True)
    pose0 = start_pose()
    print(f"start pose (x,y,psi) = {pose0}")

    rows = []
    for seed, n in itertools.product(SEEDS, OBSTACLE_COUNTS):
        print(f"=== seed {seed}  obstacles {n} ===", flush=True)
        row = run_cell(seed, n, pose0)
        rows.append(row)
        print(json.dumps(row, ensure_ascii=False, indent=2), flush=True)

    out_path = RESULT_ROOT / "summary.json"
    out_path.write_text(json.dumps(rows, ensure_ascii=False, indent=2))
    print(f"\nwrote {out_path}")


if __name__ == "__main__":
    main()
