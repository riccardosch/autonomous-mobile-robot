#!/bin/bash
# Explorer against the fake house, on ROS domain 77 (never meets the real robot).
#   test/sim/run_sim.sh [out_dir]          FAIL_FIRST=2 test/sim/run_sim.sh   (retries)
# Prints the explorer's decisions and the share of the house it saw.
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${1:-/tmp/agv_explore_sim}
mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
source "$HERE/../../../../install/setup.bash"
export ROS_DOMAIN_ID=77
python3 "$HERE/fake_world.py" 200 > "$OUT/world.out" 2>&1 &
WORLD=$!
sleep 2
"$(ros2 pkg prefix agv_explore)/lib/agv_explore/explorer" --ros-args \
  --params-file "$(ros2 pkg prefix agv_explore)/share/agv_explore/config/explorer.yaml" \
  -p map_dir:="$OUT/maps" > "$OUT/explorer.out" 2>&1 &
EXPLORER=$!
sleep 2
# The mission's job: ask for an exploration and wait for the result.
timeout 190 ros2 action send_goal /explore agv_interfaces/action/Explore "{map_name: sim}" > "$OUT/goal.out" 2>&1
kill -INT $EXPLORER 2>/dev/null; wait $EXPLORER 2>/dev/null
kill $WORLD 2>/dev/null; wait $WORLD 2>/dev/null
sed 's/^\[[A-Z]*\] \[[0-9.]*\] \[explorer\]: //' "$OUT/explorer.out"
grep -A6 "^Result" "$OUT/goal.out"
cat "$OUT/world.out"
