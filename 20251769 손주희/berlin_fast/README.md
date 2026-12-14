# Berlin fast racer

This package is installed alongside `berlin_racer`. It runs the deployed
Berlin map, Gym bridge, and race manager using ROS 2 Humble. The racer estimates
pose and speed from `/scan` and the static map. Its only actuator interface is
`ackermann_msgs/msg/AckermannDriveStamped` on `/drive`.

## Speed profiles

The default profile is `sprint` with the MPPI controller (final submission
setting). The slower `stable` profile is kept for comparison only:

```bash
ros2 launch berlin_fast racer.launch.py                  # sprint (default)
ros2 launch berlin_fast racer.launch.py profile:=stable  # comparison only
```

For a standalone evaluation with the manager included, use a fresh output
directory and a free ROS domain.

```bash
python3 berlin_fast/tools/evaluate.py 5 3571 race_result/sprint_3571_5 --domain 90
```

Sprint plans braking from the curvature and free width ahead. It looks for
a blocked outside line up to 3.6 m ahead and slows for tight obstructed turns.
The launch defaults for open_speed, open_lateral_accel and open_brake are
7.05 m/s, 14.2 m/s² and 8.6 m/s² respectively. These are planning limits.
The MPPI rollout still checks clearance and can issue a stop.

## Build and run

From the workspace root, build the package and source the same ROS
environment in each terminal.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --packages-select berlin_fast
source install/local_setup.bash
export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
export ROS_HOME=/tmp/berlin_fast_ros
```

Launch order matters: **simulator → race manager → racer**. The unmodified
Gym bridge only takes obstacles from `/sim/obstacles` messages it receives
while running, so it must be up before the spawner places the first layout.

1. Terminal 1: start the simulator (Gym bridge, map server; `rviz:=true` optional).
   Wait for `Using simulator map` and a few seconds more.
2. Terminal 2: start the race manager. Wait for `lap 0 [...]: N obstacles`.
3. Terminal 3: start the racer.

```bash
# Terminal 1
ros2 launch berlin_fast sim.launch.py rviz:=true

# Terminal 2
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=2026 num_obstacles:=5 plot:=true

# Terminal 3
ros2 launch berlin_fast racer.launch.py
```

### First-lap obstacle check (diagnostic only)

`evaluate.py` also runs `tools/obstacle_check.py` during lap 0→1 and writes
`obstacle_check.json` in the log directory: `PASS` means every obstacle the car
passed returned LiDAR hits in `/scan`, i.e. the simulator really contains
them; `FAIL` means an obstacle was in view within 4 m with no hits. It can be
run by hand in a 4th terminal before starting the racer:

```bash
python3 berlin_fast/tools/obstacle_check.py /tmp/obstacle_check.json
```

It projects the scan with the ground-truth pose, so it is a diagnostic tool
only and never feeds the racer.

To record an isolated run, use a fresh log directory. The helper shuts down the
processes at the first collision, one complete clean session, or the scorer's
time limit. The default target is 10 clean laps in strictly less than 180 s
from the first forward crossing. A separate 90 s startup watchdog covers
initialization and the drive to the line. Run one evaluation at a time.

For session-aware scores, the scorer owns session membership and the finish
decision. A two-second watchdog allowance lets the final JSON reach disk.
Legacy runs use the crossing timestamp in manager.log and infer clean streaks
from whole laps. Their elapsed times are estimates from rounded lap durations
and cannot account for time lost during manual resets. The summary omits
layout counts after manual repositioning because the layout can be reused
or reshuffled. Without resets, credited lap N uses layout N−1.

```bash
python3 berlin_fast/tools/evaluate.py 5 2026 race_result/berlin_fast/replay_2026 --domain 90 --plot
python3 berlin_fast/tools/summarize.py race_result/berlin_fast/replay_2026
```

Pass `--stack berlin_racer` to compare the preserved stack. The same helper
supports obstacle counts 1 and 3. The manager's placement messages and scorer's
JSON provide the lap records for each run.

## Restart after a collision (/initialpose)

After a collision the car stays stopped. Per the rules, move it at least 3 m
back along the track with RViz **2D Pose Estimate** (publishes `/initialpose`,
`geometry_msgs/PoseWithCovarianceStamped`). The simulator moves the car there,
and the racer receives the same message: it resets its scan localization to
that pose (matching within 1 m / 0.5 rad of the click), clears velocity, MPPI
warm start, previous lattice path and obstacle buffer, waits 1 s and drives on.
Scans taken before the move are dropped. No ground-truth topic is used.
The same works if the racer ever stops with `localization unavailable`.

`tools/send_restart.py` is a TEST ONLY helper that plays the operator in an
automated run (it uses ground truth to pick a race-line pose 3 m back):

```bash
ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 python3 berlin_fast/tools/send_restart.py --after-lap 2 --delay 5
```

## Controller

The default controller is residual MPPI with a feedback tracking prior. It
retains the lattice planner's local path and clearance-dependent speed bounds.
The Numba-compiled CPU rollouts predict a bicycle model with bounded steering
rate and acceleration. Predicted steering also constrains speed through a
lateral acceleration bound. Below 2.5 m/s the controller also checks the path direction between 1.2 and
1.6 m ahead. When the heading change exceeds 1.05 radians and agrees with
the tracking direction, it adds a 0.20 to 0.36 radian steering bias before
sampling. If the near target steers against a turn exceeding 1.50 radians,
the preview biases the first steering target toward the exit before the
rollout checks. For sharp bends with a blocked exit center, the lattice cost favors
the outside gap. When the normal entry is blocked, the planner can use one
additional 0.08 m lateral cell subject to the same clearance check.
Each update shifts the previous residual sequence, samples
correlated steering and speed perturbations, and weights the feasible
rollouts exponentially by cost. The first command of the weighted sequence is
published after a separate footprint check. An infeasible search evaluates
braking commands. Once stopped, it can sample forward escape commands capped
at 0.55 m/s.
The initial escape search requires a gain in clearance. A second search
checks 15 constant steering targets over 1.5 s. It allows a temporary loss
of up to 0.04 m with a minimum predicted margin of 0.025 m and requires
at least 0.018 m more clearance at the end.

The drive publisher clamps negative speed requests to zero. Recovery is forward only.
Rollout clearance uses the map and the LiDAR foreground cloud.

The horizon is 0.75 s (15 steps of 0.05 s). The update uses 36 antithetic samples
and includes the warm start and zero-residual sequence. Pure pursuit remains
available for comparison with `controller:=pure_pursuit` or the evaluation
helper's `--controller pure_pursuit`. The open-track command speed ceiling is
9.8 m/s, the lateral acceleration bound is 9.0 m/s², and the braking bound is
7.0 m/s².

The cost-weighted update is based on the importance-sampling formulation in
[Model Predictive Path Integral Control](https://doi.org/10.2514/1.G001921).

## Live obstacle locations

The race manager timing report (`plot:=true`) marks collision events on its
track panel. Live obstacle boxes and labels appear in RViz under
**Race manager obstacles** on `/sim/obstacles/markers`. Run RViz on the same
ROS domain as the race manager. The Berlin view opens centered on the map.

```bash
ros2 launch berlin_fast sim.launch.py rviz:=true
# Or open both viewers with the evaluation helper.
python3 berlin_fast/tools/evaluate.py 5 2026 race_result/berlin_fast/with_viewers --domain 90 --plot --rviz
```

Open-track speed trials can override `--open-speed`, `--open-lateral-accel`,
and `--open-brake` for the full run. These correspond to the speed ceiling,
lateral acceleration bound, and braking bound used in the speed profile.

## Preflight checks

> **진단용, 주행에 미사용.** `race_result/berlin_mppi/preflight/` 의
> `exit_check.py`, `dry_run.py` 는 Gym을 직접 띄워 자기 프로세스 안에서만
> `RaceCar.static_obstacles` 를 채우는 오프라인 진단 스크립트입니다. 레이스
> 스택과 평가 실행에서는 쓰지 않으며 제출 스택에 포함되지 않습니다
> (`race_result/` 는 git 제외 대상). `tools/obstacle_check.py` 도 진단 전용입니다.

Run from the workspace root after sourcing ROS and the workspace.

```bash
PYTHONPATH="$PWD/berlin_fast:$PYTHONPATH" python3 -m pytest -q berlin_fast/test
```

The Berlin start test uses synthetic Gym scans at the proposed Berlin start
and checks the estimated path against the finish segment. It does not edit
the deployed simulator configuration. Separate tests cover clean sessions,
the strict 180 s deadline and nonnegative drive commands.

The controller warms up the compiled routines before subscribing to the
latest scan. In stack.log, scan_dt is the time between processed scans in
seconds. control_ms covers the scan callback through command publication.
Neither value measures the raw simulator rate. The scorer measures elapsed
wall time, so fixed-step Gym results cannot establish a scored lap time.

## CPU placement and clearance calculations

On Linux with taskset and multiple allowed CPUs, the launch file pins only
the Gym bridge process to the last allowed logical CPU. The controller and
scorer keep the inherited CPU mask. To compare with unrestricted scheduling,
run `ros2 launch berlin_fast sim.launch.py pin_bridge:=false`. On systems
without taskset or CPU affinity support, launch uses the inherited mask.
This option leaves the simulator integration step and the scoring clock unchanged.

The planner and MPPI use the same five equally spaced body discs as before.
For each LiDAR return, its projection on the vehicle axis selects the nearest
disc. Map clearance is still evaluated separately at every disc. Numba compiles
this calculation and the scan matching iteration before the first drive command.
