# agv_navigation

Navigation layer: Nav2 with costmaps fed by the LiDAR and the Kinect, and our recovery behavior tree. You (or a skill such as [agv_explore](../agv_explore/)) give a goal on the map and the robot plans a path and drives there, around obstacles.

It runs on top of the hardware layer ([agv_bringup](../agv_bringup/) `robot.launch.py`); normally both are started by `agv_mission/agv.launch.py`.

```bash
source /opt/ros/jazzy/setup.bash
source ~/kinect/install/setup.bash          # Kinect driver workspace
source ~/microros_ws/install/setup.bash     # micro_ros_agent
source ~/agv/autonomous-mobile-robot/raspberry/install/setup.bash   # last
ros2 launch agv_bringup robot.launch.py                   # terminal 1: hardware + 2D SLAM
ros2 launch agv_navigation navigation.launch.py           # terminal 2: Nav2 + Kinect obstacles
ros2 launch agv_navigation navigation.launch.py kinect:=false   # LiDAR obstacles only
```

Needs `sudo apt install ros-jazzy-navigation2`. With `kinect:=true` (default) it also starts [agv_perception_depth](../agv_perception_depth/) (the Kinect driver comes from `robot.launch.py`). Do **not** run `teleop_twist_keyboard` at the same time: both publish `/cmd_vel`.

| Started | Does |
|---|---|
| `planner_server` (Smac 2D) | Path from the robot to the goal on the global costmap, kept away from obstacles; replanned every second |
| `controller_server` (Regulated Pure Pursuit) | Follows the path: `/cmd_vel`, at most 0.20 m/s and 0.8 rad/s; turns on the spot first, slows near obstacles, stops if its outline would hit an obstacle within the next 1.0 s (`collision ahead`) |
| `behavior_server` | Recoveries: back up, spin, wait |
| `bt_navigator` | The `/navigate_to_pose` action: plan → follow → recover ([behavior_trees/navigate_to_pose_agv.xml](behavior_trees/navigate_to_pose_agv.xml)) |
| `lifecycle_manager_navigation` | Configures and activates the four servers; prints `Managed nodes are active` |

Wait for `Managed nodes are active` before sending goals. At start-up `odom` exists only once the wheel ESP32 has opened its micro-ROS session (a few seconds: reset + gyro calibration); until then Nav2 and SLAM print `Timed out waiting for transform` / `queue is full`.

## Costmaps

[config/nav2.yaml](config/nav2.yaml):
- **global** (frame `map`, for planning): the SLAM map + live obstacles + inflation. Unknown space can be planned through.
- **local** (frame `odom`, 3 × 3 m around the robot, 2.5 cm cells, for following the path): live obstacles + inflation.

Live obstacles, in both, are forgotten once they are gone:
- `/scan` (ObstacleLayer): marks what the LiDAR hits, clears every cell a beam passes through.
- `/kinect/depth_obstacles/points` (Spatio-Temporal Voxel Layer, `sudo apt install ros-jazzy-spatio-temporal-voxel-layer`): obstacles 5-15 cm high, below the LiDAR plane, 0.5-1.5 m ahead. A mark fades within ~2 s when the camera looks at the place and it is empty (people, pets), otherwise after 30 s (local) or 60 s (global), so a low obstacle is remembered while the robot passes it in the Kinect's blind zone (closer than 0.5 m).

Both costmaps use the real radius, 0.17 m + 1 cm padding. Past it the cost falls off up to 0.55 m; the planner adds the cost to every step, so paths keep to the middle of passages, go around obstacles when there is room, and still take gaps with a few cm per side. On the 5 cm SLAM map a path through a very narrow gap can be one cell off centre; there the local costmap, with live sensors, decides.

## Recoveries

When the robot is stuck, in turn, up to 6 times per goal:
1. **Look again**: clear both costmaps (Kinect marks left behind the robot cannot be erased by the camera), wait 1 s for what the LiDAR sees now, back up 35 cm or, if something is behind, turn 90° on the spot, wait 1.5 s so the Kinect looks at the stuck place again from more than 0.5 m.
2. Spin 90°.
3. Clear both costmaps and wait 2 s.

Send a goal by hand: **2D Goal Pose** in RViz ([agv_bringup/rviz/agv.rviz](../agv_bringup/rviz/agv.rviz)), click and drag on the map for position and heading.

## Status

Checked on the robot (details and dates in [docs/devlog.md](../../../docs/devlog.md)): goals reached; boxes the LiDAR sees are avoided; the Kinect marks low obstacles (floor seen flat, no false marks).

Not yet verified on the robot: Smac 2D paths among chair legs, the current recovery sequence, the Kinect marks fading when the camera sees the place empty (checked only with synthetic images), the Kinect obstacles from the `registered` depth.

Known limit: thin, dark obstacles below the LiDAR plane (office chair legs) can still be hit; there is no bumper yet. A hit makes the wheels slip and the SLAM can lose its place on the map.
