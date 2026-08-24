"""Phase 1 of the autonomy loop: fly the field grid while detecting and
GPS-tagging crop-stress zones, aggregating them into a health map as they
come in. Includes the shared obstacle-avoidance layer.

    ros2 launch drone_control survey.launch.py

Follow up with replan.launch.py once this has landed and health_mapper has
written flagged zones to disk.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    obstacle_avoidance_launch = os.path.join(
        get_package_share_directory('drone_control'),
        'launch', 'obstacle_avoidance.launch.py',
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(obstacle_avoidance_launch),
        ),
        Node(
            package='drone_control',
            executable='grid_mission',
            name='grid_mission',
            output='screen',
        ),
        Node(
            package='drone_control',
            executable='vision_detector',
            name='vision_detector',
            output='screen',
        ),
        Node(
            package='drone_control',
            executable='health_mapper',
            name='health_mapper',
            output='screen',
        ),
    ])
