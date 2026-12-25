"""Real-vehicle bringup: amr_hardware drivers + core stack (perception, localization, control).

Always skips amr_description and amr_simulation.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    web_viewer_arg = DeclareLaunchArgument(
        'web_viewer',
        default_value='true',
        description='Start lightweight MJPEG web viewer on port 8080',
    )
    task_arg = DeclareLaunchArgument(
        'task',
        default_value='2',
        description='Mission task: 1 = lane-follow only (no lane changes), 2 = full obstacle avoidance',
    )
    record_run_arg = DeclareLaunchArgument(
        'record_run',
        default_value='true',
        description='Automatically record telemetry CSV + camera/debug videos into data/runs/',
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
        launch_arguments={
            'config_dir': LaunchConfiguration('config_dir'),
            'task': LaunchConfiguration('task'),
        }.items(),
    )

    web_viewer_node = Node(
        package='amr_hardware',
        executable='web_image_viewer',
        name='web_image_viewer',
        output='screen',
        condition=IfCondition(LaunchConfiguration('web_viewer')),
    )

    run_logger_node = Node(
        package='amr_control',
        executable='run_logger',
        name='run_logger',
        output='screen',
        condition=IfCondition(LaunchConfiguration('record_run')),
    )

    return LaunchDescription([
        config_dir_arg,
        web_viewer_arg,
        task_arg,
        record_run_arg,
        hw_launch,
        core_launch,
        web_viewer_node,
        run_logger_node,
    ])
