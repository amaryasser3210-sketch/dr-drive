"""
Control law for lane keeping, lane changes and speed: pure functions, no ROS.

Sign conventions (HANDBOOK 10.1 + our choice for heading_error):
  e_y   = lateral_offset, metres, + when the robot is RIGHT of the lane centre
  e_psi = heading_error, radians, + when the lane points to the LEFT of the robot nose
  omega = angular.z, rad/s, + = turn LEFT (ROS convention)
So a positive e_y or e_psi must give a positive omega.
Odometry frame (/state_estimate): x forward along the track, y to the LEFT, yaw + to the left.
"""

import math


def stanley_omega(e_y, e_psi, v, k_heading, k_cross_track, k_soft):
    """
    Turn rate (rad/s) from the Stanley law, for a straight lane.

    e_psi term : turn until parallel to the lane.
    atan term  : turn toward the centre; bounded to +/-90 deg, and gentler
                 at higher speed (divided by v); k_soft avoids dividing by 0.
    """
    correction = math.atan2(k_cross_track * e_y, k_soft + abs(v))
    return k_heading * (e_psi + correction)


def clamp(value, low, high):
    """Keep value inside [low, high]."""
    return max(low, min(high, value))


def ramp_toward(current, target, max_step):
    """Move current toward target by at most max_step (>= 0) for smooth trajectories."""
    if max_step <= 0.0:
        return target
    if target > current:
        return min(target, current + max_step)
    return max(target, current - max_step)


def limit_cmd(v, omega, v_max, omega_max):
    """Apply HANDBOOK 10.5: 0 <= v <= v_max, -omega_max <= omega <= omega_max."""
    return clamp(v, 0.0, v_max), clamp(omega, -omega_max, omega_max)


def lane_follow_command(e_y, e_psi, confidence, lane_age, p, v=None):
    """
    One control step for lane following (camera). Returns (v, omega).

    p is the flat parameter dict from config_loader.load_control_params().
    v is the speed command from the speed PI; None means use v_target.
    Safety first: no fresh, confident lane -> stop.
    """
    if lane_age is None or lane_age > p['lane_timeout'] or confidence < p['confidence_min']:
        return 0.0, 0.0
    v = p['v_target'] if v is None else v
    omega = stanley_omega(e_y, e_psi, v, p['k_heading'], p['k_cross_track'], p['k_soft'])
    return limit_cmd(v, omega, p['v_max'], p['omega_max'])


# ---------------------------------------------------------------- lane change (C6)

def quintic_shift(xi):
    """
    Smooth 0 -> 1 blend with its 1st and 2nd derivatives, for xi in [0, 1].

    s(xi) = 10 xi^3 - 15 xi^4 + 6 xi^5 starts and ends with zero slope and zero
    curvature, so the robot starts and ends the lane change without a sudden turn.
    """
    xi = clamp(xi, 0.0, 1.0)
    s = 10 * xi**3 - 15 * xi**4 + 6 * xi**5
    ds = 30 * xi**2 - 60 * xi**3 + 30 * xi**4
    dds = 60 * xi - 180 * xi**2 + 120 * xi**3
    return s, ds, dds


def lane_change_reference(x, x0, y0, shift, length):
    """
    Planned sideways path in the odometry frame.

    Starts at (x0, y0) and moves `shift` metres sideways (+ = left) over `length`
    metres of forward travel. Returns (y_ref, heading_ref, curvature_ref) at position x.
    """
    s, ds, dds = quintic_shift((x - x0) / length)
    y_ref = y0 + shift * s
    slope = shift * ds / length                      # dy/dx
    slope2 = shift * dds / length**2                 # d2y/dx2
    heading_ref = math.atan(slope)
    curvature_ref = slope2 / (1 + slope**2) ** 1.5   # how sharply the path bends (1/m)
    return y_ref, heading_ref, curvature_ref


def lane_change_command(pose, plan, pose_age, p, v=None):
    """
    One control step during a lane change, steering along the planned path.

    pose = (x, y, yaw) from /state_estimate, plan = (x0, y0, shift).
    The same Stanley law is used, but the errors come from odometry and the path,
    not from the camera (the camera's lane jumps when the middle tape passes under).
    A feed-forward term v * curvature adds the turn the path itself needs, so Stanley
    only has to correct small errors instead of lagging behind the curve.
    Safety: no fresh pose -> stop.
    """
    if pose is None or pose_age is None or pose_age > p['pose_timeout']:
        return 0.0, 0.0
    x, y, yaw = pose
    x0, y0, shift = plan
    y_ref, heading_ref, curvature_ref = lane_change_reference(
        x, x0, y0, shift, p['change_length'])
    e_y = y_ref - y                                  # + when the robot is RIGHT of the path
    e_psi = math.atan2(math.sin(heading_ref - yaw), math.cos(heading_ref - yaw))
    v = p['v_target'] if v is None else v
    omega = v * curvature_ref + \
        stanley_omega(e_y, e_psi, v, p['k_heading'], p['k_cross_track'], p['k_soft'])
    omega = clamp(omega, -p['max_yaw_rate'], p['max_yaw_rate'])
    return limit_cmd(v, omega, p['v_max'], p['omega_max'])


# ---------------------------------------------------------------- speed PI (C5)

class SpeedPI:
    """
    Speed controller: v_cmd = v_ref + kp*e + ki*integral(e), e = v_ref - v_measured.

    - No measurement yet (v_meas None): pass v_ref through unchanged.
    - Anti-windup: the integral only grows while the output is not saturated,
      and reset() clears it whenever the robot is stopped.
    """

    def __init__(self, kp, ki, v_max):
        self.kp, self.ki, self.v_max = kp, ki, v_max
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, v_ref, v_meas, dt):
        if v_meas is None:
            self.reset()
            return clamp(v_ref, 0.0, self.v_max)
        error = v_ref - v_meas
        candidate = self.integral + error * dt
        v_cmd = v_ref + self.kp * error + self.ki * candidate
        if 0.0 <= v_cmd <= self.v_max:                # only integrate when not saturated
            self.integral = candidate
        else:
            v_cmd = v_ref + self.kp * error + self.ki * self.integral
        return clamp(v_cmd, 0.0, self.v_max)
