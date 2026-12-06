# agv_bringup

Hardware layer of the robot: wheels and IMU, LiDAR, Kinect, robot model, odometry and 2D SLAM, with one command. Navigation is in [agv_navigation](../agv_navigation/); normally everything is started by `agv_mission/agv.launch.py`.

```bash
source /opt/ros/jazzy/setup.bash
source ~/kinect/install/setup.bash                                    # Kinect driver
source ~/microros_ws/install/setup.bash                               # micro_ros_agent
source ~/agv/autonomous-mobile-robot/raspberry/install/setup.bash     # last
ros2 launch agv_bringup robot.launch.py
```

Keep the robot still while it starts: opening the serial port resets the wheel ESP32, which calibrates the gyro.

| Argument | Default | |
|---|---|---|
| `slam` | `true` | Build a map with `slam_toolbox`; `false` to test odometry and the LiDAR alone |
| `wheels_port` | `/dev/ttyUSB0` | Wheel ESP32 (micro-ROS, `wheels_baud` 921600) |
| `lidar_port` | `/dev/ttyACM0` | LiDAR ESP32-C3 |
| `kinect` | `true` | Start the Kinect driver |

| Started | Gives |
|---|---|
| `micro_ros_agent` | `/wheel_states`, `/imu/data_raw`, `/wheel_cmd` (wheel ESP32 with the `microros` firmware) |
| [lidar_bridge](../lidar_bridge/) | `/scan` |
| [kinect.launch.py](launch/kinect.launch.py) | the Kinect driver, `/kinect/*`: colour, depth aligned to colour (`depth_registered`), audio, LED. **The only place the Kinect is started**: Nav2 obstacles, RTAB-Map and the perception nodes all subscribe to it |
| [agv_description](../agv_description/) | TF `base_footprint` → `base_link` → wheels, `imu_link`, `laser`, `kinect_link` |
| [agv_odometry](../agv_odometry/) | `/odom`, TF `odom` → `base_footprint`; `/cmd_vel` → `/wheel_cmd` |
| `slam_toolbox` ([config/slam.yaml](config/slam.yaml)) | `/map`, TF `map` → `odom` |

Needs `sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server`.

## Drive by hand

For tests, in a second terminal on the Pi (the keys are read from that terminal):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.4
```

The map is normally built and saved by [agv_explore](../agv_explore/) by itself.

## RViz

[rviz/agv.rviz](rviz/agv.rviz) has every display already set up (topics, QoS, colours): the 2D map, both costmaps, the robot, the LiDAR, the Kinect obstacles, the planned path, the 3D map from RTAB-Map, and (off by default) the Kinect colour image and the YOLO detections. Displays whose topic is not running just stay empty. On the PC:

```bash
scp riccardo@agv:~/agv/autonomous-mobile-robot/raspberry/src/agv_bringup/rviz/agv.rviz ~/
rviz2 -d ~/agv.rviz
```

**2D Goal Pose** in the toolbar sends a goal to Nav2: click and drag on the map for position and heading.

## Status

Checked on the robot (details and dates in [docs/devlog.md](../../../docs/devlog.md)):
- `robot.launch.py`: wheel directions, LiDAR zero (`angle_offset_deg: -180.0`), left/right of the scan; maps of a room built while driving, also with slipping wheels.

Not yet verified on the robot: the Kinect in `registered` mode started from here (it used to be started by each user).

Known limits:
- Wheel radius (0.035 m) and separation (0.235 m) are not checked against a tape measure; the SLAM corrects the drift.

Faults to look for if the map goes wrong:

| Symptom on the map | Cause | Fix |
|---|---|---|
| Room mirrored; map breaks at every turn | `clockwise` | `lidar_bridge.yaml` |
| Walls doubled along the driving direction | wheel radius | `odometry.yaml` + Xacro |
| Walls fan out when turning on the spot | wheel separation | `odometry.yaml` + Xacro |

**Start only one instance.** Two launches running at the same time fight over the wheel and LiDAR serial ports: the LiDAR keeps "reconnecting" and the micro-ROS session keeps being recreated. Before launching: `pgrep -af "agv_bringup|micro_ros_agent|lidar_bridge_node"` must print nothing.

`config/slam.yaml` is the Jazzy default for online asynchronous mapping; the changed lines are marked `AGV`.
