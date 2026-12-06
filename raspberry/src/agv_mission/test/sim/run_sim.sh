#!/bin/bash
# Mission + explorer against the fake house of agv_explore, on ROS domain 77.
#   test/sim/run_sim.sh [out_dir]
# 1st run: the mission has no map, asks /explore, records the result in mission.yaml.
# 2nd run: the mission reads mission.yaml and does not explore again.
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${1:-/tmp/agv_mission_sim}
rm -rf "$OUT"; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
source "$HERE/../../../../install/setup.bash"
export ROS_DOMAIN_ID=77
WORLD_PY=$HERE/../../../agv_explore/test/sim/fake_world.py

python3 "$WORLD_PY" 200 > "$OUT/world.out" 2>&1 &
WORLD=$!
"$(ros2 pkg prefix agv_explore)/lib/agv_explore/explorer" --ros-args \
  --params-file "$(ros2 pkg prefix agv_explore)/share/agv_explore/config/explorer.yaml" \
  -p map_dir:="$OUT" > "$OUT/explorer.out" 2>&1 &
EXPLORER=$!
mission() {   # $1: log file; runs until the mission has nothing left to do
  "$(ros2 pkg prefix agv_mission)/lib/agv_mission/mission" --ros-args -p home_dir:="$OUT" -p map_name:=sim > "$1" 2>&1 &
  local pid=$!
  for _ in $(seq 1 180); do
    sleep 1
    grep -qE "2D map ready|stopped," "$1" && break
  done
  kill -INT $pid 2>/dev/null; wait $pid 2>/dev/null
}
mission "$OUT/mission1.out"
mission "$OUT/mission2.out"
kill -INT $EXPLORER 2>/dev/null; wait $EXPLORER 2>/dev/null
kill $WORLD 2>/dev/null; wait $WORLD 2>/dev/null

strip() { sed 's/^\[[A-Z]*\] \[[0-9.]*\] \[[a-z]*\]: //' "$1"; }
echo "=== mission, 1st run"; strip "$OUT/mission1.out"
echo "=== mission.yaml"; cat "$OUT/mission.yaml"
echo "=== mission, 2nd run"; strip "$OUT/mission2.out"
echo "=== explorer: $(grep -c 'going to' "$OUT/explorer.out") goals"; grep -E "finished|map saved" "$OUT/explorer.out" | sed 's/^.*\]: //'
tail -1 "$OUT/world.out"
