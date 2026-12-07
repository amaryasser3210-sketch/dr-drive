"""Starts the two control-side nodes (skeletons for now)."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amr_control',
            executable='mission_fsm_node',
            name='mission_fsm_node',
            output='screen',
        ),
        Node(
            package='amr_control',
            executable='motion_controller_node',
            name='motion_controller_node',
            output='screen',
        ),
    ])
