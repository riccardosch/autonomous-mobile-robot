# agv_map3d

3D map of the house (mission mode 2) with [RTAB-Map](https://github.com/introlab/rtabmap_ros): the Kinect v1 gives colour and depth, the LiDAR and the 2D SLAM give the robot pose. The result is a database with every view, from which the coloured 3D point cloud is exported.

## Run (manual drive)

Terminal 1, the robot with the 2D SLAM:
```bash
ros2 launch agv_bringup robot.launch.py
```
Terminal 2, the 3D mapper (the Kinect driver comes from `robot.launch.py`):
```bash
ros2 launch agv_map3d rtabmap.launch.py name:=casa3d
```
Terminal 3, drive slowly, facing walls and furniture from about 1 m:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.4
```
Ctrl+C in terminal 2 closes the database `~/maps/casa3d.db`.

| Argument | Default | |
|---|---|---|
| `name` | `map3d` | database `~/maps/<name>.db` |
| `keep` | `false` | `true`: continue that database instead of replacing it |

The Kinect driver is started once, by `agv_bringup` (`robot.launch.py`); this launch only subscribes to it, so it runs together with Nav2, the Kinect obstacles and `kinect_v1_perception`.

## How it works

| Node (namespace `/rtabmap`) | Does |
|---|---|
| Kinect driver | `depth_mode: registered`: the depth image aligned pixel by pixel to the colour image (`/kinect/depth_registered/image_raw`, `/kinect/rgb/image_raw`) |
| `rgbd_sync` | pairs colour, depth and camera_info taken at the same moment into one RGB-D message |
| `rtabmap` | once a second, if the robot moved 10 cm or turned 6°, stores a view (colour, depth, scan, pose); finds places seen before from image features and corrects the graph (loop closure) |

Frames: the robot pose comes from the 2D SLAM (TF `map → base_footprint`, already corrected), so RTAB-Map uses `map` as its odometry frame and publishes only `map3d → map`. The 3D model is aligned with the 2D map and `map → odom` keeps a single owner (`slam_toolbox`).

Parameters: [config/rtabmap.yaml](config/rtabmap.yaml), with the values that differ from RTAB-Map's defaults commented.

## Automatic coverage (in progress)

[coverage.hpp](include/agv_map3d/coverage.hpp), no ROS, tested in [test/](test/test_coverage.cpp): what the Kinect has seen and where to look next, on the 2D map.

- **Targets**: surfaces of walls and furniture (occupied cells facing free space) and the floor (free cells, every 2nd row and column).
- **Seen** from a view (position + heading): inside the 57° field of view, in range (surfaces 0.5-3 m; floor 1.3-3.5 m, closer it is too grazing for the Kinect), nothing occupied or unknown in between. Remembered by world position, so it survives the map growing.
- **Next view**: free spots on a 25 cm lattice (cost ≤ 85 on the global costmap), 8 headings each; best `new targets / (1 + 0.5 × distance)`, floor targets counting half; none if no view gains at least 10.

On the saved map of a room (`casa`, 93 × 82 cells) it picks a view in ~0.08 s on the Pi and, looking from 14 views, covers 81% of the surfaces and 96% of the floor. The node that drives the robot through the views (block B1b) comes next.

## Look at the result

![First 3D map of a room in RViz (night, so almost no colour)](../../../docs/3d_map.png)


In RViz on the PC, with [agv_bringup/rviz/agv.rviz](../agv_bringup/rviz/agv.rviz): **3D map, dense** (`rtabmap_rviz_plugins/MapCloud` on `/rtabmap/mapData`: the PC builds the dense cloud from the views; `sudo apt install ros-jazzy-rtabmap-rviz-plugins` on the PC) or **3D map, light** (`/rtabmap/cloud_map`, 5 cm voxels, sent whole by the Pi).

Afterwards, files for any 3D viewer (CloudCompare, MeshLab), with [scripts/export_map3d.sh](scripts/export_map3d.sh):
```bash
ros2 run agv_map3d export_map3d.sh casa3d          # dense coloured cloud -> ~/maps/casa3d_cloud.ply (~10 s)
ros2 run agv_map3d export_map3d.sh casa3d --mesh   # + textured mesh -> ~/maps/casa3d_mesh.obj/.mtl/.jpg (~30 s)
rtabmap-info ~/maps/casa3d.db                      # views, links, loop closures
```
`rtabmap-databaseViewer ~/maps/casa3d.db` (a window application: on the PC, with RTAB-Map installed) shows every view and the graph.

## Status

- Without the robot (synthetic colour, depth, scan and motion): one view a second, ~40 ms each.
- On the robot, driven by hand around a room for 9 min (4.6 m): 501 views, 20 loop closures, ~70-80 ms per view, low CPU. The exported cloud (445k points) has straight, single walls and a consistent room shape.
- Colours were almost black: the room was dimly lit at night and the Kinect v1 colour camera needs light (the depth uses its own infrared light and works in the dark). To redo with the room lit.
- Not checked yet: the floor height in the cloud.
