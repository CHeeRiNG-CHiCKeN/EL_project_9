#!/usr/bin/env bash
# Run inside the submitted container. Only evaluator conditions are arguments.
set -euo pipefail
eval_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
obstacles="${1:?Usage: bash run_final_demo.sh OBSTACLES EVALUATOR_SEED [INITIAL_POSE_JSON] [true|false]}"
seed="${2:?Evaluator seed is required}"
initial_pose="${3:-}"
plot="${4:-true}"
case "$obstacles" in 1|3|5) ;; *) echo 'Obstacle count must be 1, 3 or 5' >&2; exit 2;; esac
# ROS setup scripts legitimately reference optional unset environment variables.
set +u
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
set -u
cd /home/misys/forza_ws/race_stack
exec ros2 launch "$eval_dir/final_eval.launch.py" "obstacles:=$obstacles" "seed:=$seed" \
  "initial_pose:=$initial_pose" "plot:=$plot"
