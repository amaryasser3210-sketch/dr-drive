"""Tests for the Task 1 / Task 2 state machine (mission_logic.py) and a full offline run."""

import os
import pytest
from amr_control.mission_logic import MissionLogic
from amr_control import mission_states as ms

P = dict(trigger_distance=1.2, stop_distance=0.30, obstacle_confirm=3, obstacle_conf_min=0.5,
         settle_tolerance=0.05, change_length=1.0, settle_extra=0.5,
         lane_lost_fault=2.0, lane_lost_finish=2.5)

FAR = [(1.8, 0.9)]       # obstacle seen but beyond the trigger distance
NEAR = [(1.0, 0.9)]      # obstacle within the trigger distance
CLOSE = [(0.2, 0.9)]     # obstacle within the stop distance


def following(x=0.0):
    fsm = MissionLogic(P)
    fsm.step(True, 0.0, 0.0, x)
    assert fsm.state == ms.LANE_FOLLOW_RIGHT
    return fsm


def test_starts_when_lane_seen():
    fsm = MissionLogic(P)
    assert fsm.step(False, None, 1.0, 0.0) == ms.IDLE
    assert fsm.step(True, 0.0, 0.0, 0.0) == ms.LANE_FOLLOW_RIGHT


def test_one_false_echo_does_not_trigger():
    fsm = following()
    for readings in (NEAR, [], NEAR, FAR, NEAR):       # never 3 in a row
        fsm.on_obstacles(readings)
        assert fsm.step(True, 0.0, 0.0, 1.0) == ms.LANE_FOLLOW_RIGHT


def test_three_readings_in_a_row_trigger_change_left():
    fsm = following()
    for _ in range(3):
        fsm.on_obstacles(NEAR)
    assert fsm.step(True, 0.0, 0.0, 2.5) == ms.LANE_CHANGE_LEFT


def test_low_confidence_obstacle_is_ignored():
    fsm = following()
    for _ in range(5):
        fsm.on_obstacles([(1.0, 0.1)])
    assert fsm.step(True, 0.0, 0.0, 2.5) == ms.LANE_FOLLOW_RIGHT


def test_obstacle_beyond_trigger_is_ignored():
    fsm = following()
    for _ in range(5):
        fsm.on_obstacles(FAR)
    assert fsm.step(True, 0.0, 0.0, 2.5) == ms.LANE_FOLLOW_RIGHT


def change_left(x0=2.5):
    fsm = following()
    for _ in range(3):
        fsm.on_obstacles(NEAR)
    fsm.step(True, 0.0, 0.0, x0)
    assert fsm.state == ms.LANE_CHANGE_LEFT
    return fsm


def test_change_needs_full_length_before_ending():
    fsm = change_left()
    assert fsm.step(True, 0.0, 0.0, 3.0) == ms.LANE_CHANGE_LEFT     # only 0.5 m done


def test_change_ends_when_settled_in_new_lane():
    fsm = change_left()
    assert fsm.step(True, 0.02, 0.0, 3.55) == ms.LANE_FOLLOW_LEFT


def test_change_waits_if_not_settled_then_gives_up_after_extra():
    fsm = change_left()
    assert fsm.step(True, 0.12, 0.0, 3.55) == ms.LANE_CHANGE_LEFT   # still 12 cm off
    assert fsm.step(True, 0.12, 0.0, 4.05) == ms.LANE_FOLLOW_LEFT   # +0.5 m: hand to camera


def test_change_waits_while_lane_not_seen():
    fsm = change_left()
    assert fsm.step(False, None, 0.3, 4.2) == ms.LANE_CHANGE_LEFT


def test_full_task2_sequence():
    fsm = change_left()
    fsm.step(True, 0.0, 0.0, 3.55)
    assert fsm.state == ms.LANE_FOLLOW_LEFT
    for _ in range(3):
        fsm.on_obstacles(NEAR)
    assert fsm.step(True, 0.0, 0.0, 6.5) == ms.LANE_CHANGE_RIGHT
    assert fsm.step(True, 0.0, 0.0, 7.6) == ms.LANE_FOLLOW_RIGHT
    # Driving past 10 m or losing lines keeps following (FINISHED transition disabled)
    assert fsm.step(True, 0.0, 0.0, 15.0) == ms.LANE_FOLLOW_RIGHT
    assert fsm.step(False, None, 2.6, 15.0) == ms.LANE_FOLLOW_RIGHT
    assert fsm.step(True, 0.0, 0.0, 15.5) == ms.LANE_FOLLOW_RIGHT


def test_close_obstacle_stops_then_resumes():
    fsm = following()
    for _ in range(3):
        fsm.on_obstacles(CLOSE)
    assert fsm.step(True, 0.0, 0.0, 1.0) == ms.OBSTACLE_STOP
    for _ in range(3):
        fsm.on_obstacles([])
    assert fsm.step(True, 0.0, 0.0, 1.0) == ms.LANE_FOLLOW_RIGHT


def test_short_lane_loss_keeps_following():
    fsm = following()
    assert fsm.step(False, None, 1.0, 1.0) == ms.LANE_FOLLOW_RIGHT  # short loss: keep state


@pytest.mark.parametrize('x', [4.0, 10.0, 18.0])
def test_lane_loss_never_transitions_to_finished(x):
    fsm = following()
    assert fsm.step(False, None, 2.6, x) == ms.LANE_FOLLOW_RIGHT
    assert fsm.step(True, 0.0, 0.0, x) == ms.LANE_FOLLOW_RIGHT


# ------------------------------------------------------------ full offline runs

CONFIG = os.path.expanduser('~/dr-drive/config')
need_config = pytest.mark.skipif(not os.path.isdir(CONFIG), reason='repo config/ not found')


@need_config
@pytest.mark.parametrize('task', [1, 2])
def test_offline_run_completes(task):
    from amr_control.config_loader import load_control_params
    from amr_control.task_sim import run
    result, _, _ = run(load_control_params(CONFIG), task=task, lane_delay=0.2, log=False)
    assert result['finished'] and not result['collision']
    assert result['outer_tape_touches'] == 0


@need_config
def test_lane_changes_follow_the_sensor_not_fixed_positions():
    """Move the boxes: the robot must still change lanes in front of them."""
    from amr_control.config_loader import load_control_params
    from amr_control.task_sim import run
    import amr_control.fake_world as fw
    original = fw.FakeWorld.__init__

    def moved(self, *a, **k):
        original(self, *a, **k)
        self.boxes = [(5.0, 0.0), (8.5, self.w)]

    fw.FakeWorld.__init__ = moved
    try:
        p = load_control_params(CONFIG)
        result, _, _ = run(p, task=2, log=False)
    finally:
        fw.FakeWorld.__init__ = original
    changes = [e for e in result['events'] if e[2].startswith('LANE_CHANGE')]
    assert result['finished'] and not result['collision']
    trig = p['trigger_distance']                  # near face of box minus sensor offset (0.21)
    assert 4.64 - trig - 0.05 < changes[0][1] < 4.64 - trig + 0.3
    assert 8.14 - trig - 0.05 < changes[1][1] < 8.14 - trig + 0.3
