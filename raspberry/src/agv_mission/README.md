# agv_mission

The whole robot with **one command**, and the mission that decides what it does.

```bash
source /opt/ros/jazzy/setup.bash && source ~/kinect/install/setup.bash && source ~/microros_ws/install/setup.bash
source ~/agv/autonomous-mobile-robot/raspberry/install/setup.bash
ros2 launch agv_mission agv.launch.py                    # map_name:=casa kinect:=false
```

Keep the robot still while it starts (the wheel ESP32 calibrates its gyro). Ctrl+C stops everything.

## Layers

```
agv.launch.py
├─ 1. hardware     agv_bringup/robot.launch.py         wheels+IMU, LiDAR, Kinect, model, odometry, 2D SLAM
├─ 2. navigation   agv_navigation/navigation.launch.py Nav2, costmaps, Kinect obstacles
├─ 3. skills       agv_explore/explore.launch.py       exploration, idle until asked (/explore action)
└─ 4. mission      mission (this package)              which skill works, and the progress
```

Layers 1-3 stay on; the mission asks the skills through actions ([agv_interfaces](../agv_interfaces/)), so a phase does not restart the robot.

## The mission

Progress is kept in `~/maps/mission.yaml` (parameter `home_dir`), so the robot remembers it after a restart:

| Phase in the file | Next step |
|---|---|
| `new` (no file) | explore → 2D map `~/maps/<map_name>` |
| `explored_2d` | nothing yet: the 3D map (block B1) and the rooms come next |

If the exploration fails twice (`max_explore_failures`), the mission stops and says so. To build the house from scratch, delete `~/maps/mission.yaml`.

What it does is in its log lines and on `/mission/state` (latched): `ros2 topic echo /mission/state`.

Parameters: [config/mission.yaml](config/mission.yaml). Code: [mission_state.py](agv_mission/mission_state.py) (phases and state file, no ROS, tested in [test/](test/test_mission_state.py)) and [mission_node.py](agv_mission/mission_node.py) (ROS only).

## Simulation

```bash
cd ~/agv/autonomous-mobile-robot/raspberry && source install/setup.bash
src/agv_mission/test/sim/run_sim.sh
```
Mission + explorer against the fake house of [agv_explore](../agv_explore/test/sim/), on ROS domain 77: the first run explores and writes `mission.yaml`, the second reads it and does not explore again (~50 s).

## Status

Unit tests and the simulation pass. Not yet run on the robot.
