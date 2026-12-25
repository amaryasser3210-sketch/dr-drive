"""
A simple stand-in for the robot and the track, for testing without Gazebo.

Frame: x forward along the track from the start line, y to the LEFT.
Task 1: one lane, centre y = 0, tapes at y = -0.20 and +0.20.
Task 2: right lane centre y = 0, left lane centre y = +0.40;
        tapes at y = -0.20, +0.20 (middle) and +0.60; boxes at x = 4 m (right) and 8 m (left).
The robot reference point is the middle of the rear (driven) wheel axle.
Robot size from the team URDF (amr_description): wheel edges 0.1234 m from the centre line,
body from 0.047 m behind to 0.212 m in front of the axle.
"""

import math
import random

HALF_WIDTH = 0.1234          # wheel outer edge from centre line (m)
REAR, FRONT = 0.047, 0.212   # body extent behind / in front of the axle (m)
SENSOR_AHEAD = 0.21          # ultrasonic and camera position in front of the axle (m)
BOX = 0.30                   # assumed obstacle size, square (m)
US_HALF_ANGLE = math.radians(15)   # HC-SR04 beam half-angle (approx.)
US_MAX = 2.0                 # reliable ultrasonic range (m)
MOTOR_TAU = 0.15             # s, motors need time to reach a new speed (first-order lag)


class FakeWorld:

    def __init__(self, task=2, lane_width=0.40, lane_delay=0.10, lane_noise=0.005,
                 us_noise=0.01, y0=0.0, yaw0=0.0, seed=1, track_length=10.0):
        self.task = task
        self.w = lane_width
        self.track_length = track_length
        self.x, self.y, self.yaw = 0.0, y0, yaw0
        self.v = 0.0
        self.t = 0.0
        self.lane_delay = lane_delay
        self.lane_noise = lane_noise
        self.us_noise = us_noise
        self.rng = random.Random(seed)
        self._lane_history = []          # (t, measurement) to model camera delay
        if task == 1:
            self.centres = [0.0]
            self.tapes = [-lane_width / 2, lane_width / 2]
            self.boxes = []
        else:
            self.centres = [0.0, lane_width]
            self.tapes = [-lane_width / 2, lane_width / 2, 1.5 * lane_width]
            self.boxes = [(4.0, 0.0), (8.0, lane_width)]
        self.touches = {}                # tape y -> number of separate touches
        self._touching = set()
        self.collided = False

    # ------------------------------------------------------------ motion
    def move(self, v_cmd, w, dt):
        """
        Unicycle kinematics (the differential-drive model) with a motor lag.

        The real speed follows the commanded speed with time constant MOTOR_TAU,
        like real motors; odometry then reports the real speed, not the command.
        """
        self.v += (v_cmd - self.v) * min(1.0, dt / MOTOR_TAU)
        v = self.v
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += w * dt
        self.t += dt
        self._check_tapes()
        self._check_boxes()

    # ------------------------------------------------------------ sensors
    def lane(self):
        """
        Camera measurement (lateral_offset, heading_error, confidence), delayed.

        Same sign convention as amr_perception/lane_detection_node:
        lateral_offset + when the lane centre is to the RIGHT of the robot (robot left of centre),
        heading_error  + when the lane points to the RIGHT of the robot nose.
        """
        c = min(self.centres, key=lambda cy: abs(cy - self.y))   # lane the robot is in
        e_y = self.y - c + self.rng.gauss(0, self.lane_noise)    # + when lane centre is RIGHT
        e_psi = self.yaw + self.rng.gauss(0, self.lane_noise)    # + when lane points RIGHT
        conf = 0.9
        if self.x >= self.track_length:                           # past end of track: no lines
            e_y, e_psi, conf = 0.0, 0.0, 0.0
        elif self.task == 2 and abs(self.y - self.w / 2) < 0.08: # middle tape under the camera
            conf = 0.2
        self._lane_history.append((self.t, (e_y, e_psi, conf)))
        while len(self._lane_history) > 1 and self._lane_history[1][0] <= self.t - self.lane_delay:
            self._lane_history.pop(0)
        return self._lane_history[0][1]

    def ultrasonic(self):
        """Range (m) to the nearest box inside the beam, or None."""
        sx = self.x + SENSOR_AHEAD * math.cos(self.yaw)
        sy = self.y + SENSOR_AHEAD * math.sin(self.yaw)
        best = None
        for bx, by in self.boxes:
            d = (bx - BOX / 2) - sx                       # distance to the box's near face
            if d <= 0 or d > US_MAX:
                continue
            beam_centre = sy + d * math.tan(self.yaw)
            beam_half = 0.01 + d * math.tan(US_HALF_ANGLE)
            if abs(beam_centre - by) < beam_half + BOX / 2:
                r = d + self.rng.gauss(0, self.us_noise)
                best = r if best is None else min(best, r)
        return best

    def odometry(self):
        return (self.x, self.y, self.yaw), self.v

    # ------------------------------------------------------------ scoring
    def _check_tapes(self):
        edges = (self.y - HALF_WIDTH, self.y + HALF_WIDTH)
        for ty in self.tapes:
            on = edges[0] <= ty <= edges[1]
            if on and ty not in self._touching:
                self.touches[ty] = self.touches.get(ty, 0) + 1
            if on:
                self._touching.add(ty)
            else:
                self._touching.discard(ty)

    def _check_boxes(self):
        for bx, by in self.boxes:
            if (self.x + FRONT >= bx - BOX / 2 and self.x - REAR <= bx + BOX / 2 and
                    abs(self.y - by) <= HALF_WIDTH + BOX / 2):
                self.collided = True
