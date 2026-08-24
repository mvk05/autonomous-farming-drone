"""Shared obstacle-avoidance safety layer: both the Position-mode Collision
Prevention feed (obstacle_bridge) and the AUTO-mission pause/resume guard
(mission_guard). Included by survey.launch.py and replan.launch.py rather
than run standalone, since it's meant to run alongside whichever flight is
active, not on its own.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='drone_control',
            executable='obstacle_bridge',
            name='obstacle_bridge',
            output='screen',
        ),
        Node(
            package='drone_control',
            executable='mission_guard',
            name='mission_guard',
            output='screen',
        ),
    ])
