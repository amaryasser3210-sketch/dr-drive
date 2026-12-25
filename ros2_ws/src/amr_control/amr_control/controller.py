"""
MotionController: the decision the motion_controller_node makes every 50 ms, without ROS.

Kept separate from the node so the same code runs in the unit tests, the offline
simulation (task_sim.py) and on the robot.
"""

import math

from amr_control.control_law import (
    SpeedPI,
    clamp,
    lane_change_command,
    limit_cmd,
    ramp_toward,
    stanley_omega,
)
from amr_control import mission_states as ms


def _wrap_angle(angle):
    """Wrap an angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class MotionController:
    """Computes smooth, rate-limited (v, omega) commands from mission and sensor inputs."""

    def __init__(self, p, dt, task=2):
        self.p = p
        self.dt = dt
        self.task = int(task)
        self.speed_pi = SpeedPI(p['kp'], p['ki'], p['v_max'])
        self.prev_mission = ms.IDLE
        self.plan = None                 # (x0, y0, shift) of the current lane change
        self.v_ref = 0.0                 # ramped speed reference sent to SpeedPI
        self.v_out = 0.0
        self.w_out = 0.0
        self._ey_filt = None
        self._epsi_filt = None

        # Encoder + IMU kinematic lane observer state
        self._obs_ey = None
        self._obs_epsi = None
        self._prev_pose = None
        self._prev_lane_age = None
        self._prev_lane_raw = None
        self._outlier_cand = None
        self._outlier_count = 0

    def _reset_observer(self, pose=None, seed_zero=False):
        self._ey_filt = None
        self._epsi_filt = None
        self._prev_lane_age = None
        self._prev_lane_raw = None
        self._outlier_cand = None
        self._outlier_count = 0
        self._prev_pose = pose
        if seed_zero:
            self._obs_ey = 0.0
            self._obs_epsi = 0.0
        else:
            self._obs_ey = None
            self._obs_epsi = None

    def _update_lifecycle(self, mission, pose, fresh_pose):
        """Manage lane-change plans and reset observer state across mode transitions."""
        p = self.p
        if mission in ms.CHANGING and (self.prev_mission in ms.FOLLOWING or self.plan is None):
            if pose is not None:
                shift = p['lane_width'] if mission == ms.LANE_CHANGE_LEFT else -p['lane_width']
                self.plan = (pose[0], pose[1], shift)
        if mission in ms.FOLLOWING and self.prev_mission not in ms.FOLLOWING:
            seed_zero = (self.task == 1 and self.prev_mission == ms.IDLE and fresh_pose)
            self._reset_observer(pose if fresh_pose else None, seed_zero=seed_zero)
        if mission not in ms.FOLLOWING:
            self._prev_pose = pose if fresh_pose else None
        if mission not in ms.CHANGING and mission != ms.OBSTACLE_STOP:
            self.plan = None
        self.prev_mission = mission

    def _propagate_observer(self, pose, fresh_pose):
        """Predict lane offset and heading change from /state_estimate (encoders + IMU)."""
        if not fresh_pose or pose is None:
            self._prev_pose = None
            return
        if (
            self._prev_pose is not None
            and self._obs_ey is not None
            and self._obs_epsi is not None
        ):
            x0, y0, yaw0 = self._prev_pose
            x1, y1, yaw1 = pose
            dyaw = _wrap_angle(yaw1 - yaw0)
            yaw_mid = yaw0 + 0.5 * dyaw
            ds = (x1 - x0) * math.cos(yaw_mid) + (y1 - y0) * math.sin(yaw_mid)
            epsi_mid = self._obs_epsi - 0.5 * dyaw
            self._obs_ey += ds * math.sin(epsi_mid)
            self._obs_epsi = _wrap_angle(self._obs_epsi - dyaw)
        self._prev_pose = pose

    def _fuse_camera_into_observer(self, e_y_cam, e_psi_cam):
        """Gate perception outliers against encoder+IMU prediction and fuse gently."""
        p = self.p
        if self._obs_ey is None or self._obs_epsi is None:
            self._obs_ey = e_y_cam
            self._obs_epsi = e_psi_cam
            self._outlier_cand = None
            self._outlier_count = 0
            return

        err_ey = e_y_cam - self._obs_ey
        err_epsi = _wrap_angle(e_psi_cam - self._obs_epsi)
        within_gate = (
            abs(err_ey) <= p['max_lat_innovation']
            and abs(err_epsi) <= p['max_hdg_innovation']
        )
        if not within_gate:
            # Accept a sustained real shift only after consecutive agreeing camera frames
            if (
                self._outlier_cand is not None
                and abs(e_y_cam - self._outlier_cand[0]) <= 0.5 * p['max_lat_innovation']
                and abs(_wrap_angle(e_psi_cam - self._outlier_cand[1]))
                <= 0.5 * p['max_hdg_innovation']
            ):
                self._outlier_count += 1
            else:
                self._outlier_cand = (e_y_cam, e_psi_cam)
                self._outlier_count = 1
            if self._outlier_count < p['outlier_confirm_frames']:
                return
            self._outlier_cand = None
            self._outlier_count = 0
        else:
            self._outlier_cand = None
            self._outlier_count = 0

        lat_gain = p['task1_lat_gain'] if self.task == 1 else p['task2_lat_gain']
        hdg_gain = p['task1_hdg_gain'] if self.task == 1 else p['task2_hdg_gain']
        self._obs_ey += clamp(lat_gain, 0.0, 1.0) * err_ey
        self._obs_epsi = _wrap_angle(
            self._obs_epsi + clamp(hdg_gain, 0.0, 1.0) * err_epsi
        )

    def _curve_speed(self, w_des):
        """Slow forward speed gently during turns so corners stay smooth."""
        p = self.p
        ratio = max(
            p['min_curve_speed_ratio'],
            1.0 / (1.0 + p['curve_speed_gain'] * abs(w_des)),
        )
        return p['v_target'] * ratio

    def _follow_target(self, lane, lane_age, fresh_pose):
        """Compute desired (v, w) fusing encoders+IMU with filtered camera lane detection."""
        p = self.p
        use_obs = fresh_pose and self._obs_ey is not None and self._obs_epsi is not None

        if lane is not None and lane_age is not None and lane_age <= p['lane_timeout']:
            e_y, e_psi, conf = lane
            if conf < p['confidence_min']:
                return 0.0, 0.0

            is_new = (
                self._prev_lane_age is None
                or lane_age < self._prev_lane_age - 1e-6
                or lane != self._prev_lane_raw
            )
            self._prev_lane_age = lane_age
            self._prev_lane_raw = lane

            hold = p['lane_hold_time']
            if lane_age <= hold:
                if use_obs and is_new:
                    self._fuse_camera_into_observer(e_y, e_psi)
                if self._ey_filt is None:
                    self._ey_filt, self._epsi_filt = e_y, e_psi
                else:
                    alpha = clamp(p['lane_filter_alpha'], 0.0, 1.0)
                    self._ey_filt += alpha * (e_y - self._ey_filt)
                    self._epsi_filt += alpha * (e_psi - self._epsi_filt)
                decay = 1.0
            elif self.task == 1 and use_obs:
                # In Task 1, encoders+IMU keep steering accurately during single-line/glare gaps
                decay = 1.0
            else:
                span = max(p['lane_timeout'] - hold, 1e-6)
                decay = clamp((p['lane_timeout'] - lane_age) / span, 0.0, 1.0)

            if use_obs:
                ey_use, epsi_use = self._obs_ey, self._obs_epsi
            else:
                ey_use = self._ey_filt if self._ey_filt is not None else e_y
                epsi_use = self._epsi_filt if self._epsi_filt is not None else e_psi

            w_des = decay * stanley_omega(
                ey_use, epsi_use, self.v_out,
                p['k_heading'], p['k_cross_track'], p['k_soft'],
            )
            return self._curve_speed(w_des), w_des

        return 0.0, 0.0

    def step(self, mission, lane, lane_age, pose, pose_age, speed):
        """
        Return smooth (v, omega).

        lane  : (lateral_offset, heading_error, confidence) from amr_perception, or None;
                converted here to the control sign convention with lane_offset_sign / heading_sign
        pose  : (x, y, yaw) from /state_estimate or None; speed: forward speed or None
        """
        p = self.p
        if lane is not None:
            lane = (p['lane_offset_sign'] * lane[0], p['lane_heading_sign'] * lane[1], lane[2])

        fresh_pose = pose is not None and pose_age is not None and pose_age <= p['pose_timeout']
        self._update_lifecycle(mission, pose, fresh_pose)

        v_des, w_des = 0.0, 0.0
        if mission in ms.FOLLOWING:
            self._propagate_observer(pose, fresh_pose)
            v_des, w_des = self._follow_target(lane, lane_age, fresh_pose)
        elif mission in ms.CHANGING and self.plan is not None:
            v_lc, w_des = lane_change_command(pose, self.plan, pose_age, p, self.v_out)
            v_des = self._curve_speed(w_des) if v_lc > 0.0 else 0.0

        w_des = clamp(w_des, -p['omega_max'], p['omega_max'])

        decel = p['emergency_decel'] if mission == ms.OBSTACLE_STOP else p['max_linear_decel']
        dv_ref = (p['max_linear_accel'] if v_des > self.v_ref else decel) * self.dt
        self.v_ref = ramp_toward(self.v_ref, v_des, dv_ref)

        if self.v_ref <= 1e-6 and v_des == 0.0:
            v_pid = 0.0
            self.speed_pi.reset()
        else:
            v_pid = self.speed_pi.update(self.v_ref, speed if fresh_pose else None, self.dt)

        dv_up = max(p['max_linear_accel'] * 2.0, p['max_linear_accel']) * self.dt
        dv_dn = decel * self.dt
        if v_pid >= self.v_out:
            self.v_out = min(v_pid, self.v_out + dv_up)
        else:
            self.v_out = max(v_pid, self.v_out - dv_dn)

        self.w_out = ramp_toward(self.w_out, w_des, p['max_angular_accel'] * self.dt)
        self.v_out, self.w_out = limit_cmd(self.v_out, self.w_out, p['v_max'], p['omega_max'])
        return self.v_out, self.w_out
