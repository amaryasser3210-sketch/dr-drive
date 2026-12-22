"""Full stack bringup (perception + localization + control).

Always skips amr_description and amr_simulation (no Gazebo or URDF spawn).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_share = get_package_share_directory('amr_bringup')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='two_lane',
        description='Unused (amr_simulation is skipped); kept for launch compatibility',
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='false',
        description='Unused (amr_simulation is skipped); kept for launch compatibility',
    )

    core_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'core.launch.py')
        ),
    )

    return LaunchDescription([
        world_arg,
        gui_arg,
        core_launch,
    ])
