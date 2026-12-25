"""
Task 1 / Task 2 mission state machine: pure logic, no ROS (mission_fsm_node calls it).

Sequence (HANDBOOK 10.2):
  IDLE -> LANE_FOLLOW_RIGHT                when a confident lane is seen
  LANE_FOLLOW_RIGHT -> LANE_CHANGE_LEFT    when the ultrasonic confirms an obstacle within
                                           trigger_distance (confirm_count readings in a row)
  LANE_CHANGE_LEFT -> LANE_FOLLOW_LEFT     when the sideways shift is done and the lane is seen
  LANE_FOLLOW_LEFT -> LANE_CHANGE_RIGHT    same obstacle rule
  LANE_CHANGE_RIGHT -> LANE_FOLLOW_RIGHT   same settle rule
Safety:
  OBSTACLE_STOP  obstacle closer than stop_distance (confirmed); resumes when it clears
  FAULT          reserved safety state (resumes if lane returns)
Lane changes are triggered ONLY by the obstacle sensor, never by a known position.
"""

from amr_control import mission_states as ms


class MissionLogic:
    """Holds the current state and decides the next one."""

    def __init__(self, p, lane_change_enabled=True):
        self.p = p
        self.lane_change_enabled = bool(lane_change_enabled)
        self.state = ms.IDLE
        self.resume_state = None      # where to go back to after OBSTACLE_STOP / FAULT
        self.change_x0 = None         # odometry x when the current lane change started
        self.near_count = 0           # consecutive readings with an obstacle within trigger
        self.close_count = 0          # consecutive readings with an obstacle within stop
        self.clear_count = 0          # consecutive readings without a close obstacle

    # ---- obstacle readings (called for every /perception/obstacles message)
    def on_obstacles(self, readings):
        """Update the debounce counters; readings: list of (range_m, confidence)."""
        good = [r for r, c in readings if c >= self.p['obstacle_conf_min'] and r > 0.0]
        nearest = min(good) if good else None
        near = nearest is not None and nearest <= self.p['trigger_distance']
        close = nearest is not None and nearest <= self.p['stop_distance']
        self.near_count = self.near_count + 1 if near else 0
        self.close_count = self.close_count + 1 if close else 0
        self.clear_count = 0 if close else self.clear_count + 1

    def _confirmed(self, count):
        return count >= self.p['obstacle_confirm']

    # ---- one FSM step (called at a fixed rate)
    def step(self, lane_ok, lane_e_y, lane_lost_for, x):
        """
        Advance the state machine once.

        lane_ok       : a fresh, confident lane measurement exists
        lane_e_y      : its lateral_offset (m) or None
        lane_lost_for : seconds since the last good lane (0 if lane_ok)
        x             : odometry forward position (m), or None if no /state_estimate yet
        Returns the (possibly new) state.
        """
        s = self.state
        p = self.p

        if s == ms.IDLE:
            if lane_ok:
                return self._go(ms.LANE_FOLLOW_RIGHT)
            return s

        if s == ms.FINISHED:
            return s

        # safety: obstacle dangerously close -> stop, from any driving state
        if s in ms.DRIVING and self._confirmed(self.close_count):
            self.resume_state = s                          # carry on with the same job after
            return self._go(ms.OBSTACLE_STOP)

        if s == ms.OBSTACLE_STOP:
            if self._confirmed(self.clear_count):
                return self._go(self.resume_state)
            return s

        if s == ms.FAULT:
            if lane_ok:
                return self._go(self.resume_state)
            return s

        if s in ms.FOLLOWING:
            if self.lane_change_enabled and self._confirmed(self.near_count):
                self.change_x0 = x
                return self._go(ms.CHANGE_FROM[s])
            return s

        if s in ms.CHANGING:
            if x is None or self.change_x0 is None:
                return s                                   # cannot measure progress yet
            travelled = x - self.change_x0
            settled = lane_ok and lane_e_y is not None and abs(lane_e_y) <= p['settle_tolerance']
            done = travelled >= p['change_length'] and (
                settled or (lane_ok and travelled >= p['change_length'] + p['settle_extra']))
            if done:
                return self._go(ms.CHANGE_TO[s])
            return s

        return s

    def _go(self, new):
        self.state = new
        self.near_count = 0          # a new state starts with fresh obstacle evidence
        self.close_count = 0
        self.clear_count = 0
        return new
