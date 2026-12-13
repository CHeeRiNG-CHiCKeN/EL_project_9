# Berlin racer

Run from the workspace root in the ROS 2 Humble container. The stack uses the
deployed Gym bridge and Berlin map. Its sole driving input is the bridge's
`sensor_msgs/msg/LaserScan` on `/scan`. The startup prior comes from the static
Gym spawn configuration. After initialization, the scan matcher estimates the
pose and derives forward speed from successive timestamped pose estimates.

The planner rejects obstacle returns that match the static map, keeps a short
history of foreground returns, and searches a lattice around the map
centerline. It checks the vehicle footprint against the map and scan returns
at each candidate pose. The controller uses pure pursuit with a speed bound
from curvature, footprint clearance, and remaining path length.

## Build and run

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --packages-select berlin_racer
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=72 OPENBLAS_NUM_THREADS=1
export ROS_HOME=/tmp/berlin_ros_manual
```

In the first terminal start the race manager and wait for its `lap 0` placement
message. In the second terminal source the same environment and start the stack.

```bash
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=42 num_obstacles:=5 plot:=false log_dir:="$PWD/race_result/berlin_manual"
ros2 launch berlin_racer berlin.launch.py
```

Open RViz in a third terminal with the same ROS environment and a working
display, or use `rviz:=true` on the stack launch instead.

```bash
rviz2 -d "$PWD/berlin_racer/config/berlin.rviz"
ros2 topic info /drive -v --no-daemon
```

The evaluation helper starts both launches, records their console output, and
stops at the first collision, 10 credited laps, or 180 seconds after launching
the stack. It creates a new log directory for each run.

```bash
python3 berlin_racer/tools/evaluate.py 5 42 race_result/berlin_replay_5_42 --domain 72
```

The scorer writes `race_result_*.json` in the chosen log directory. The Gym
ground-truth topics and manager messages are available to the deployed scorer
and to visualization. The racer has no subscriptions to those topics.
