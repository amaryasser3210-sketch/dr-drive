"""
Read the team's config/ YAML files (the SSOT) into one flat dict for control.

The files keep the leader's own layout (config/README.md allows "an explicit loader"),
so we read them with PyYAML instead of converting them to ROS parameter files.
"""

import math
import os
import yaml

QUINTIC_PEAK_BEND = 10 * math.sqrt(3) / 3   # max of s''(xi) for the quintic lane change (5.77)


def resolve_config_dir(config_dir=''):
    """
    Return the config/ folder: the given one, or the repo's config/ found above this file.

    With colcon --symlink-install this file is a link into the source tree, so walking
    up from its real path reaches <repo>/config (same rule as core.launch.py).
    """
    if config_dir:
        return os.path.abspath(config_dir)
    here = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(here, 'config')
        if os.path.isfile(os.path.join(candidate, 'control_gains.yaml')):
            return candidate
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    raise RuntimeError('config/ not found: start with the launch file, or add '
                       '--ros-args -p config_dir:=$HOME/dr-drive/config')


def _read(config_dir, name):
    with open(os.path.join(config_dir, name)) as f:
        return yaml.safe_load(f)


def lane_change_geometry(v, shift, length_min, max_yaw_rate, trigger_min,
                         confirm_count, reading_period, clearance, detection_delay=0.0):
    """
    Lane-change length and trigger distance needed at speed v.

    length : long enough that the peak turn rate v * shift * 5.77 / L^2 stays
             below 80% of max_yaw_rate (so the robot can follow the planned path).
    trigger: far enough ahead to confirm the obstacle, do the whole change,
             and still keep `clearance` metres to the box.
    """
    length = max(length_min, math.sqrt(v * abs(shift) * QUINTIC_PEAK_BEND /
                                       (0.8 * max_yaw_rate)))
    reaction = confirm_count * reading_period + detection_delay   # s from 'box in range' to 'go'
    trigger = max(trigger_min, length + v * reaction + clearance)
    return length, trigger


def load_control_params(config_dir):
    """Return every number the controller and the mission FSM need, taken from config/."""
    robot = _read(config_dir, 'robot_params.yaml')['amr']
    lanes = _read(config_dir, 'lane_geometry.yaml')
    ctrl = _read(config_dir, 'control_gains.yaml')['control']

    lat = ctrl['lateral']
    spd = ctrl['speed_pid']
    lc = ctrl['lane_change']
    obs = ctrl['obstacle']
    safe = ctrl['safety']
    smooth = ctrl['smoothness']
    fusion = ctrl['fusion']
    lim = ctrl['limits']
    lane_in = ctrl['lane_input']
    lane_width = lanes['track']['lane_width']
    change_length, trigger = lane_change_geometry(
        spd['v_target'], lane_width, lc['length'], lc['max_yaw_rate'],
        lc['trigger_distance'], obs['confirm_count'], obs['reading_period'], lc['clearance'],
        obs.get('detection_delay', 0.0))
    return {
        # lateral (Stanley)
        'k_heading': lat['k_heading'],
        'k_cross_track': lat['k_cross_track'],
        'k_soft': lat['k_soft'],
        # longitudinal (speed PI)
        'v_target': spd['v_target'],
        'kp': spd['kp'],
        'ki': spd['ki'],
        # limits: use the stricter of the robot limit and the controller limit
        'v_max': min(robot['v_max'], lim['max_linear']),
        'omega_max': min(robot['omega_max'], lim['max_angular']),
        # lane change (length and trigger grow with speed, see lane_change_geometry)
        'trigger_distance': trigger,
        'max_yaw_rate': lc['max_yaw_rate'],
        'settle_tolerance': lc['settle_tolerance'],
        'change_length': change_length,
        'settle_extra': lc['settle_extra'],
        # obstacles
        'obstacle_confirm': obs['confirm_count'],
        'obstacle_conf_min': obs['confidence_min'],
        'stop_distance': obs['stop_distance'],
        # lane input from amr_perception (sign conversion to the control convention)
        'confidence_min': lane_in['confidence_min'],
        'lane_offset_sign': lane_in['lateral_offset_sign'],
        'lane_heading_sign': lane_in['heading_error_sign'],
        # safety
        'lane_hold_time': safe['lane_hold_time'],
        'lane_timeout': safe['lane_timeout'],
        'pose_timeout': safe['pose_timeout'],
        'lane_lost_fault': safe['lane_lost_fault'],
        # smoothness
        'lane_filter_alpha': smooth['lane_filter_alpha'],
        'max_linear_accel': smooth['max_linear_accel'],
        'max_linear_decel': smooth['max_linear_decel'],
        'emergency_decel': smooth['emergency_decel'],
        'max_angular_accel': smooth['max_angular_accel'],
        'curve_speed_gain': smooth['curve_speed_gain'],
        'min_curve_speed_ratio': smooth['min_curve_speed_ratio'],
        # encoder + IMU lane fusion
        'task1_lat_gain': fusion['task1_lat_gain'],
        'task1_hdg_gain': fusion['task1_hdg_gain'],
        'task2_lat_gain': fusion['task2_lat_gain'],
        'task2_hdg_gain': fusion['task2_hdg_gain'],
        'max_lat_innovation': fusion['max_lat_innovation'],
        'max_hdg_innovation': fusion['max_hdg_innovation'],
        'outlier_confirm_frames': fusion['outlier_confirm_frames'],
        # track
        'lane_width': lane_width,
        'lane_lost_finish': ctrl['mission']['lane_lost_finish'],
        'start_delay': ctrl['mission']['start_delay'],
    }
