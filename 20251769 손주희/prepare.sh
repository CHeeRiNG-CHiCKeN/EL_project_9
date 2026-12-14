#!/usr/bin/env bash
# Run from the official race_stack root, with ROS Humble sourced.
set -eo pipefail
src="$(cd "$(dirname "$0")" && pwd)"
test -f stack_master/setup.py || { echo "Run from race_stack" >&2; exit 1; }
sha256sum -c "$src/final_setting.sha256"
export PIP_NO_INDEX=1 OPENBLAS_NUM_THREADS=1
python3 -c 'import ackermann_msgs, f110_gym, gymnasium, numba, numpy, PIL, rclpy, scipy, yaml'
for dir in berlin_fast berlin_racer stack_master/maps/berlin; do
    if [[ -e "$dir" ]]; then
        diff -qr --exclude=__pycache__ --exclude=.pytest_cache "$src/$dir" "$dir" || {
            echo "Existing $dir differs. Use a clean workspace." >&2
            exit 1
        }
    fi
done
for dir in berlin_fast berlin_racer stack_master/maps/berlin; do
    if [[ ! -e "$dir" ]]; then cp -R "$src/$dir" "$dir"; fi
done
colcon build --packages-select stack_master race_manager berlin_racer berlin_fast
echo
echo "Done. Start in this order (each terminal: source /opt/ros/humble/setup.bash && source install/local_setup.bash):"
echo "  1) ros2 launch berlin_fast sim.launch.py rviz:=true"
echo "  2) ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=<seed> num_obstacles:=<1|3|5> plot:=true"
echo "  3) ros2 launch berlin_fast racer.launch.py"
