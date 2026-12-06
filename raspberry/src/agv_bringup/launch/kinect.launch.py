"""The Kinect v1 driver, set up once for every use on the robot.

    ros2 launch agv_bringup kinect.launch.py        # normally started by robot.launch.py

Only one process can own the Kinect, so this is the single place that starts it;
everything else (Nav2 obstacles, RTAB-Map 3D, YOLO, sounds) subscribes to its topics.

Mode `registered`: the depth image is aligned pixel by pixel to the colour image,
which is what RTAB-Map needs and what agv_perception_depth reads. Colour, audio
(sound direction and type) and the LED are on.

Topics, namespace /kinect: rgb/image_raw, rgb/camera_info,
depth_registered/image_raw, depth_registered/camera_info, audio and LED topics.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('kinect_v1_bringup'), 'launch', 'kinect.launch.py'])),
            launch_arguments={'depth_mode': 'registered', 'enable_rgb': 'true'}.items()),
    ])
