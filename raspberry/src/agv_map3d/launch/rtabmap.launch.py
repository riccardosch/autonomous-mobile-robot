"""3D mapping with RTAB-Map: Kinect (colour + aligned depth), LiDAR, 2D SLAM pose.

    ros2 launch agv_map3d rtabmap.launch.py name:=casa3d

Runs on top of agv_bringup robot.launch.py (hardware layer): it gives the TF
map -> odom -> base_footprint, /scan and the Kinect (registered mode, colour on).

Starts, in the /rtabmap namespace:
  rgbd_sync       pairs colour, depth and camera_info into one RGB-D message
  rtabmap         3D map; database ~/maps/<name>.db; TF map3d -> map

Database: ~/maps/<name>.db (replaced at start unless keep:=true).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    name = LaunchConfiguration('name').perform(context)
    keep = LaunchConfiguration('keep').perform(context).lower() == 'true'
    database = os.path.join(os.path.expanduser('~/maps'), name + '.db')
    os.makedirs(os.path.dirname(database), exist_ok=True)
    config = PathJoinSubstitution([FindPackageShare('agv_map3d'), 'config', 'rtabmap.yaml'])

    sync = Node(
        package='rtabmap_sync', executable='rgbd_sync', name='rgbd_sync', namespace='rtabmap',
        output='screen',
        # Colour and depth frames come 10-20 ms apart: pair them within 20 ms.
        parameters=[{'approx_sync': True, 'approx_sync_max_interval': 0.02,
                     'qos': 2, 'qos_camera_info': 1}],
        remappings=[('rgb/image', '/kinect/rgb/image_raw'),
                    ('depth/image', '/kinect/depth_registered/image_raw'),
                    ('rgb/camera_info', '/kinect/rgb/camera_info')])

    rtabmap = Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap',
        output='screen',
        parameters=[config, {'database_path': database}],
        remappings=[('scan', '/scan')],
        arguments=[] if keep else ['--delete_db_on_start'])

    return [sync, rtabmap]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='map3d',
                              description='Database name in ~/maps (without .db)'),
        DeclareLaunchArgument('keep', default_value='false',
                              description='true: continue the existing database instead of replacing it'),
        OpaqueFunction(function=nodes),
    ])
