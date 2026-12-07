"""Starts every software node (perception, localization, control).

Simulation or hardware drivers are started separately; sim.launch.py and
hardware.launch.py will include this file.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def node(pkg, exe):
    return Node(package=pkg, executable=exe, name=exe, output='screen')


def generate_launch_description():
    return LaunchDescription([
        node('amr_perception', 'lane_detection_node'),
        node('amr_perception', 'obstacle_detection_node'),
        node('amr_localization', 'localization_node'),
        node('amr_control', 'mission_fsm_node'),
        node('amr_control', 'motion_controller_node'),
    ])
