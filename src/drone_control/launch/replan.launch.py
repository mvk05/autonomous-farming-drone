"""Phase 3 of the autonomy loop: fly a closer-inspection pass over whatever
health_mapper flagged during the last survey.launch.py run. Includes the
shared obstacle-avoidance layer. Exits without arming if nothing was flagged
(see mission_replanner.load_flagged_cells()).

    ros2 launch drone_control replan.launch.py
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
            executable='mission_replanner',
            name='mission_replanner',
            output='screen',
        ),
    ])
