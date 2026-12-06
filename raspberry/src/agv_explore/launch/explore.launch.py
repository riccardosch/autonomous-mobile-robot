"""The exploration skill: the explorer node, idle until a goal arrives on /explore.

    ros2 launch agv_explore explore.launch.py

Needs the hardware and navigation layers running (agv_bringup robot.launch.py and
agv_navigation navigation.launch.py); normally all are started by agv_mission/agv.launch.py,
whose mission sends the goal. By hand:

    ros2 action send_goal /explore agv_interfaces/action/Explore "{map_name: casa, time_limit_min: 10}" --feedback
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(package='agv_explore', executable='explorer', name='explorer', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('agv_explore'), 'config', 'explorer.yaml'])]),
    ])
