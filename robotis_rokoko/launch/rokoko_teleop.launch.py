# Copyright 2026 ROBOTIS CO., LTD.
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
#
# Author: Dayeon Woo

"""Launch the Rokoko teleoperation and the watchdog that stops the robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start vr_watchdog and rokoko_teleop."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'host', default_value='127.0.0.1',
            description='Computer that runs the Rokoko hand solver'),
        DeclareLaunchArgument(
            'speed', default_value='1.0',
            description='Arm speed scale (0 < speed <= 1.0)'),
        DeclareLaunchArgument(
            'turn_base', default_value='false',
            description='Turn the base with the chest (tested in simulation only)'),
        DeclareLaunchArgument(
            'reactivate_topic', default_value='/reactivate',
            description='Cyclo Control activation topic'),
        Node(
            package='robotis_vuer',
            executable='vr_watchdog',
            parameters=[{'reactivate_topic': LaunchConfiguration('reactivate_topic')}],
            output='screen',
            respawn=True,
            respawn_delay=0.25,
        ),
        Node(
            package='robotis_rokoko',
            executable='rokoko_teleop',
            parameters=[{
                'host': LaunchConfiguration('host'),
                'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
                'turn_base': LaunchConfiguration('turn_base'),
            }],
            output='screen',
        ),
    ])
