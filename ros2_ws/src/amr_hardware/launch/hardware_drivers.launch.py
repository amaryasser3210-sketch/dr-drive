"""Launch all enabled amr_hardware sensor drivers using SSOT config/."""

import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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


def _launch_setup(context, *_args, **_kwargs):
    config_dir = LaunchConfiguration('config_dir').perform(context)
    sensor_yaml = os.path.join(config_dir, 'sensor_params.yaml')
    with open(sensor_yaml, 'r', encoding='utf-8') as f:
        sensors = yaml.safe_load(f)['sensors']

    node_params = [{'config_dir': config_dir}]
    nodes = []

    def add_if_enabled(section_key: str, executable: str):
        section = sensors.get(section_key, {})
        if section.get('enabled', False):
            nodes.append(
                Node(
                    package='amr_hardware',
                    executable=executable,
                    name=executable,
                    output='screen',
                    parameters=node_params,
                )
            )

    add_if_enabled('esp32_bridge', 'esp32_bridge')
    add_if_enabled('motors', 'motor_driver')
    add_if_enabled('camera', 'camera_driver')
    add_if_enabled('imu', 'imu_driver')
    add_if_enabled('ultrasonic', 'range_driver')
    add_if_enabled('wheel_encoders', 'wheel_encoder_driver')

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_dir',
            default_value=_default_config_dir(),
            description='Path to repository SSOT config/ directory',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
