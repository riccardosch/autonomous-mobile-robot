"""The whole robot with one command.

    ros2 launch agv_mission agv.launch.py
    ros2 launch agv_mission agv.launch.py map_name:=casa kinect:=false

Layers:
  1. hardware     agv_bringup robot.launch.py: wheels and IMU, LiDAR, Kinect, model, odometry, 2D SLAM
  2. navigation   agv_navigation navigation.launch.py: Nav2, costmaps, Kinect obstacles
  3. skills       agv_explore explore.launch.py: exploration (idle until asked)
  4. mission      agv_mission mission: decides which skill works, remembers the progress
                  in ~/maps/mission.yaml (delete it to start the house from scratch)

Keep the robot still while it starts: opening the serial port resets the wheel ESP32,
which calibrates the gyro. Ctrl+C stops everything; the wheels stop 0.5 s later at most.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=arguments.items())


def generate_launch_description():
    kinect = LaunchConfiguration('kinect')
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='house', description='Name of the 2D map to build'),
        DeclareLaunchArgument('kinect', default_value='true', description='Kinect driver and obstacles'),
        DeclareLaunchArgument('wheels_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyACM0'),

        include('agv_bringup', 'robot.launch.py', {
            'wheels_port': LaunchConfiguration('wheels_port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
            'kinect': kinect,
            'slam': 'true',
        }),
        include('agv_navigation', 'navigation.launch.py', {'kinect': kinect}),
        include('agv_explore', 'explore.launch.py', {}),
        Node(package='agv_mission', executable='mission', name='mission', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('agv_mission'), 'config', 'mission.yaml']),
                         {'map_name': ParameterValue(LaunchConfiguration('map_name'), value_type=str)}]),
    ])
