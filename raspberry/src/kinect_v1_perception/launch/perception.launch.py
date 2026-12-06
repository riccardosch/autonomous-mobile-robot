# Copyright 2026 Riccardo Schiavo
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The perception nodes, on top of the Kinect driver started by agv_bringup
(robot.launch.py, or kinect.launch.py alone): only one process can own the Kinect.

  ros2 launch kinect_v1_perception perception.launch.py
  ros2 launch kinect_v1_perception perception.launch.py yolo:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')

    def node(executable, condition):
        return Node(package='kinect_v1_perception', executable=executable,
                    namespace=namespace, output='screen', condition=IfCondition(condition))

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='kinect'),
        DeclareLaunchArgument('sound', default_value='true',
                              description='Sound detection, direction and LED'),
        DeclareLaunchArgument('sound_type', default_value='true',
                              description='Kind of sound (YAMNet); needs sound:=true'),
        DeclareLaunchArgument('yolo', default_value='true',
                              description='Object detection on the RGB image (YOLO26)'),
        node('sound_localizer', LaunchConfiguration('sound')),
        node('sound_classifier', AndSubstitution(LaunchConfiguration('sound'),
                                                 LaunchConfiguration('sound_type'))),
        node('yolo_detector', LaunchConfiguration('yolo')),
    ])
