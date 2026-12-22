"""Real-vehicle bringup: amr_hardware drivers + core stack (perception, localization, control).

Always skips amr_description and amr_simulation.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _default_config_dir() -> str:
    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(current, 'config')
        if os.path.isfile(os.path.join(candidate, 'sensor_params.yaml')):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    return ''


def generate_launch_description():
    bringup_share = get_package_share_directory('amr_bringup')
    hw_share = get_package_share_directory('amr_hardware')

    config_dir_arg = DeclareLaunchArgument(
        'config_dir',
        default_value=_default_config_dir(),
        description='Path to repository SSOT config/ directory',
    )

    hw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(hw_share, 'launch', 'hardware_drivers.launch.py')
        ),
        launch_arguments={'config_dir': LaunchConfiguration('config_dir')}.items(),
    )

    core_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'core.launch.py')
        ),
        launch_arguments={'config_dir': LaunchConfiguration('config_dir')}.items(),
    )

    return LaunchDescription([
        config_dir_arg,
        hw_launch,
        core_launch,
    ])
