#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
D=$(command -v docker || echo /snap/bin/docker)
for i in {1..45}; do "$D" info >/dev/null 2>&1 && break; sleep 1; done
cid=$("$D" create --network none -u root --entrypoint bash misys:forza_full -lc '
set -e
source /opt/ros/humble/setup.bash
cd /home/misys/forza_ws/race_stack
source install/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --packages-select controller_cpp ofc --executor sequential')
trap '"$D" rm -f "$cid" >/dev/null' EXIT
stack=/home/misys/forza_ws/race_stack
for name in controller_cpp ofc; do
  "$D" cp "native_overlay/$name/." "$cid:$stack/$name/"
done
"$D" start -a "$cid"
test "$("$D" inspect --format '{{.State.ExitCode}}' "$cid")" = 0
python3 rebuild.py "$D" "$cid" "$stack"
