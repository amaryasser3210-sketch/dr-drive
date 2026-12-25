"""Starts every software node (perception, localization, control).

Simulation or hardware drivers are started separately; sim.launch.py and
hardware.launch.py will include this file.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_config_dir() -> str:
    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(current, 'config')
        if os.path.isfile(os.path.join(candidate, 'lane_detection.yaml')):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    return ''


def _node(pkg: str, exe: str, params_file: str = '', name: str = '') -> Node:
    kwargs = {
        'package': pkg,
        'executable': exe,
        'name': name or exe,
        'output': 'screen',
    }
    if params_file:
        kwargs['parameters'] = [params_file]
    return Node(**kwargs)


def _control_node(exe: str, config_dir: str, extra_params=None) -> Node:
    # amr_control reads config/*.yaml itself (config_loader.py), so it only needs the folder
    params = {'config_dir': config_dir}
    if extra_params:
        params.update(extra_params)
    return Node(package='amr_control', executable=exe, name=exe, output='screen',
                parameters=[params])


def _launch_setup(context, *_args, **_kwargs):
    config_dir = LaunchConfiguration('config_dir').perform(context)
    task = int(LaunchConfiguration('task').perform(context))
    lane_params = os.path.join(config_dir, 'lane_detection.yaml')
    obstacle_params = os.path.join(config_dir, 'obstacle_detection.yaml')
    localization_params = os.path.join(config_dir, 'localization.yaml')
    return [
        _node('amr_perception', 'lane_detection_node', lane_params),
        # The executable is `lane_logic`, but the node name must stay `lane_logic_node`
        # so ROS 2 matches the lane_logic_node: ros__parameters group in lane_detection.yaml.
        _node(
            'amr_perception',
            'lane_logic',
            lane_params,
            name='lane_logic_node',
        ),
        _node('amr_perception', 'obstacle_detection_node', obstacle_params),
        _node('amr_localization', 'localization_node', localization_params),
        _control_node('mission_fsm_node', config_dir, {'task': task}),
        _control_node('motion_controller_node', config_dir, {'task': task}),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_dir',
            default_value=_default_config_dir(),
            description='Path to repository SSOT config/ directory',
        ),
        DeclareLaunchArgument(
            'task',
            default_value='2',
            description=(
                'Mission task: 1 = lane-follow only (no lane changes), '
                '2 = full obstacle avoidance'
            ),
        ),
        OpaqueFunction(function=_launch_setup),
    ])
