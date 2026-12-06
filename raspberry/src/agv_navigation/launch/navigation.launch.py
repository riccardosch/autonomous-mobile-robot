"""Navigation layer: Nav2 and the Kinect obstacles, on top of the hardware layer.

    ros2 launch agv_bringup robot.launch.py              # terminal 1: hardware + 2D SLAM
    ros2 launch agv_navigation navigation.launch.py      # terminal 2: send goals from RViz
    ros2 launch agv_navigation navigation.launch.py kinect:=false   # LiDAR obstacles only

Normally started by agv_mission/agv.launch.py together with the other layers.

What it starts:
  depth_obstacles       (kinect:=true) Kinect depth -> obstacle and floor clouds for the costmaps
  planner_server        path from the robot to the goal on the global costmap (Smac 2D)
  controller_server     follows the path, publishes /cmd_vel (Regulated Pure Pursuit)
  behavior_server       recoveries: back up, wait, spin
  bt_navigator          the /navigate_to_pose action: plan, follow, recover
                        (behavior_trees/navigate_to_pose_agv.xml)
  lifecycle_manager     configures and activates the four servers in order

Only the Nav2 servers we need are started (no smoother, velocity smoother,
collision monitor, waypoint follower, docking): agv_odometry already ramps
the wheel speeds. Parameters: config/nav2.yaml.

Do not run teleop_twist_keyboard at the same time: both publish /cmd_vel.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# (package, executable); the node name is the executable, as in nav2.yaml.
SERVERS = [
    ('nav2_controller', 'controller_server'),
    ('nav2_planner', 'planner_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
]


def generate_launch_description():
    share = FindPackageShare('agv_navigation')
    params = PathJoinSubstitution([share, 'config', 'nav2.yaml'])
    # Our behavior tree (recovery: back up and look again with the Kinect).
    bt_xml = PathJoinSubstitution([share, 'behavior_trees', 'navigate_to_pose_agv.xml'])

    depth_obstacles = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('agv_perception_depth'), 'launch',
                                  'depth_obstacles.launch.py'])),
        condition=IfCondition(LaunchConfiguration('kinect')))
    nav2 = [Node(package=package, executable=name, name=name, output='screen',
                 parameters=[params] + ([{'default_nav_to_pose_bt_xml': bt_xml}]
                                        if name == 'bt_navigator' else []))
            for package, name in SERVERS]
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                   name='lifecycle_manager_navigation', output='screen', parameters=[params])

    return LaunchDescription([
        DeclareLaunchArgument('kinect', default_value='true',
                              description='Kinect obstacles in the costmaps (the driver comes from robot.launch.py)'),
        depth_obstacles,
        *nav2,
        manager,
    ])
