"""Shared safety layer, run alongside whichever flight is active (included by
survey.launch.py and replan.launch.py rather than run standalone):

- obstacle_bridge: feeds the Position-mode Collision Prevention system
- mission_guard: pauses/resumes the active AUTO mission on a close obstacle
  (Collision Prevention alone does not cover AUTO missions -- see that
  module's docstring)
- battery_guard: returns to launch if the battery drops below a critical
  reserve mid-flight, independent of whichever mission is running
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
        Node(
            package='drone_control',
            executable='battery_guard',
            name='battery_guard',
            output='screen',
        ),
    ])
