#!/bin/bash
# Build the whole workspace the right way:
#   ./build.sh                 every package
#   ./build.sh agv_explore     only these packages (still rebuilds kinect_v1_perception in the venv if listed)
# kinect_v1_perception must be built inside ~/agv_venv (python -m colcon), so that its
# nodes start with the venv's Python (YOLO, YAMNet); a plain `colcon build` would put
# /usr/bin/python3 back in them.
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ~/kinect/install/setup.bash
source ~/microros_ws/install/setup.bash
PERCEPTION=kinect_v1_perception
if [ $# -eq 0 ]; then
  colcon build --packages-skip $PERCEPTION
  build_perception=true
else
  others=$(printf '%s\n' "$@" | grep -vx $PERCEPTION || true)
  [ -n "$others" ] && colcon build --packages-select $others
  printf '%s\n' "$@" | grep -qx $PERCEPTION && build_perception=true || build_perception=false
fi
if $build_perception; then
  (source ~/agv_venv/bin/activate && python -m colcon build --symlink-install --packages-select $PERCEPTION)
fi
echo "done: source install/setup.bash"
