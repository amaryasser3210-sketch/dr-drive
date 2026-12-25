"""Tests for smooth velocity ramping, steering slew limits, and dropout handling."""

import math
import random

from amr_control import mission_states as ms
from amr_control.config_loader import load_control_params, resolve_config_dir
from amr_control.controller import MotionController
from amr_control.fake_world import FakeWorld
from amr_control.mission_logic import MissionLogic


def _repo_params():
    return load_control_params(resolve_config_dir())


def test_smooth_startup_and_gentle_stop():
    p = _repo_params()
    dt = 0.05
    ctl = MotionController(p, dt)

    vs, ws = [], []
    v_meas = 0.0
    for _ in range(40):
        v, w = ctl.step(
            ms.LANE_FOLLOW_RIGHT, (0.0, 0.0, 1.0), 0.05, (0.0, 0.0, 0.0), 0.05, v_meas
        )
        v_meas += (v - v_meas) * min(1.0, dt / 0.15)
        vs.append(v)
        ws.append(w)

    # Smooth startup: monotonically builds without a sharp proportional kick above v_target
    assert vs[0] < p['v_target'] * 0.25
    assert max(vs) <= p['v_target'] + 0.03
    assert abs(v_meas - p['v_target']) < 0.02

    # Transition to FINISHED: decelerates smoothly rather than snapping to 0 in one step
    stop_vs = []
    for _ in range(30):
        v, _ = ctl.step(ms.FINISHED, (0.0, 0.0, 1.0), 0.05, (10.0, 0.0, 0.0), 0.05, v_meas)
        v_meas += (v - v_meas) * min(1.0, dt / 0.15)
        stop_vs.append(v)

    assert stop_vs[0] > 0.0
    assert stop_vs[-1] == 0.0
    all_vs = [0.0] + vs + stop_vs
    max_decel = max((all_vs[i - 1] - all_vs[i]) / dt for i in range(1, len(all_vs)))
    assert max_decel <= p['max_linear_decel'] + 1e-6


def test_steering_slew_limit_prevents_sharp_turns():
    p = _repo_params()
    dt = 0.05
    ctl = MotionController(p, dt)

    prev_w = 0.0
    for step_idx in range(30):
        # Sudden huge alternating step in lateral/heading error
        lat = -0.30 if step_idx % 2 == 0 else 0.30
        hdg = -0.50 if step_idx % 2 == 0 else 0.50
        _, w = ctl.step(ms.LANE_FOLLOW_RIGHT, (lat, hdg, 1.0), 0.05, None, None, None)
        assert abs(w - prev_w) / dt <= p['max_angular_accel'] + 1e-6
        assert abs(w) <= p['omega_max'] + 1e-6
        prev_w = w


def test_brief_lane_dropout_coasts_smoothly_without_stopping():
    p = _repo_params()
    dt = 0.05
    ctl = MotionController(p, dt)

    # Warm up at cruise speed with a slight offset
    for _ in range(30):
        v, w = ctl.step(ms.LANE_FOLLOW_RIGHT, (-0.08, -0.15, 1.0), 0.05, None, None, None)
    min_cruise = p['v_target'] * p['min_curve_speed_ratio'] - 1e-6
    assert v >= min_cruise
    w_before = w

    # Age between lane_hold_time and lane_timeout: keeps driving and decays turn rate toward 0
    v_drop, w_drop = ctl.step(
        ms.LANE_FOLLOW_RIGHT, (-0.08, -0.15, 1.0),
        0.5 * (p['lane_hold_time'] + p['lane_timeout']),
        None, None, None
    )
    assert v_drop >= min_cruise
    assert abs(w_drop) <= abs(w_before) + 1e-6


def test_obstacle_stop_and_resume_are_smooth():
    p = _repo_params()
    dt = 0.05
    ctl = MotionController(p, dt)

    v = 0.0
    for _ in range(30):
        v, _ = ctl.step(ms.LANE_FOLLOW_RIGHT, (0.0, 0.0, 1.0), 0.05, (1.0, 0.0, 0.0), 0.05, v)

    prev_v = v
    stop_vs = []
    for _ in range(15):
        v, _ = ctl.step(ms.OBSTACLE_STOP, (0.0, 0.0, 1.0), 0.05, (1.0, 0.0, 0.0), 0.05, prev_v)
        assert (prev_v - v) / dt <= p['emergency_decel'] + 1e-6
        stop_vs.append(v)
        prev_v = v
    assert stop_vs[0] > 0.0
    assert stop_vs[-1] == 0.0


def test_smooth_full_task1_and_task2_offline_runs():
    p = _repo_params()
    dt = 0.05
    for task in (1, 2):
        world = FakeWorld(
            task=task,
            lane_width=p['lane_width'],
            lane_delay=0.20,
            lane_noise=0.015,
            y0=-0.05,
            yaw0=0.06,
        )
        fsm = MissionLogic(p)
        ctl = MotionController(p, dt)
        lane, lane_t, last_good = None, None, None
        prev_v, prev_w = 0.0, 0.0
        k = 0
        while world.t < 90.0 and world.x < world.track_length:
            t = world.t
            if lane_t is None or t - lane_t >= 1 / 15 - 1e-9:
                lane, lane_t = world.lane(), t
                if lane[2] >= p['confidence_min']:
                    last_good = t
            if k % 2 == 0:
                r = world.ultrasonic()
                fsm.on_obstacles([(r, 0.9)] if r is not None else [])
                pose, _ = world.odometry()
                lane_age = t - lane_t if lane_t is not None else 1e9
                lane_ok = (
                    lane is not None
                    and lane_age <= p['lane_timeout']
                    and lane[2] >= p['confidence_min']
                )
                lost = 0.0 if lane_ok else (t - last_good if last_good is not None else 1e9)
                fsm.step(lane_ok, lane[0] if lane_ok else None, lost, pose[0])

            pose, speed = world.odometry()
            v, w = ctl.step(
                fsm.state,
                lane,
                t - lane_t if lane_t is not None else None,
                pose,
                0.0,
                speed,
            )
            assert abs(w - prev_w) / dt <= p['max_angular_accel'] + 1e-6
            assert (prev_v - v) / dt <= p['max_linear_decel'] + 1e-6
            prev_v, prev_w = v, w
            world.move(v, w, dt)
            k += 1

        outer_touches = sum(
            n for ty, n in world.touches.items()
            if abs(ty - p['lane_width'] / 2) > 1e-6 or task == 1
        )
        assert world.x >= world.track_length
        assert not world.collided
        assert outer_touches == 0


def test_task1_encoder_imu_rejects_glare_heading_spikes():
    p = _repo_params()
    dt = 0.05
    ctl = MotionController(p, dt, task=1)

    # Car is stationary and aligned at (0, 0, 0), but camera emits a -24 deg glare spike
    _, w_spike = ctl.step(
        ms.LANE_FOLLOW_RIGHT, (-0.02, 0.42, 1.0), 0.05, (0.0, 0.0, 0.0), 0.02, 0.0
    )
    assert abs(w_spike) < 0.02


def test_task1_encoder_imu_guides_during_single_line_dropout():
    p = _repo_params()
    dt = 0.05
    ctl = MotionController(p, dt, task=1)

    # Warm up at cruise speed along center
    v_meas = 0.0
    for _ in range(25):
        v_cmd, _ = ctl.step(
            ms.LANE_FOLLOW_RIGHT, (0.0, 0.0, 1.0), 0.05, (0.0, 0.0, 0.0), 0.02, v_meas
        )
        v_meas += (v_cmd - v_meas) * min(1.0, dt / 0.15)

    # Camera drops out (lane_age > lane_hold_time) while IMU+encoders show yaw drifted +0.15 rad
    v, w = ctl.step(
        ms.LANE_FOLLOW_RIGHT,
        (0.0, 0.0, 1.0),
        0.5 * (p['lane_hold_time'] + p['lane_timeout']),
        (0.2, 0.02, 0.15),
        0.02,
        v_meas,
    )
    assert v > 0.05
    assert w < 0.0  # steers back right using IMU+encoder feedback despite stale lane


def test_task1_offline_run_with_glare_spikes_and_dropouts():
    p = _repo_params()
    dt = 0.05
    world = FakeWorld(
        task=1,
        lane_width=p['lane_width'],
        lane_delay=0.20,
        lane_noise=0.015,
        y0=-0.05,
        yaw0=0.06,
    )
    fsm = MissionLogic(p, lane_change_enabled=False)
    ctl = MotionController(p, dt, task=1)
    rng = random.Random(42)
    lane, lane_t, last_good = None, None, None
    k = 0
    while world.t < 90.0 and world.x < world.track_length:
        t = world.t
        if lane_t is None or t - lane_t >= 1 / 15 - 1e-9:
            if not (20.0 <= t <= 21.0):
                raw = world.lane()
                if raw[2] >= p['confidence_min'] and rng.random() < 0.25:
                    raw = (raw[0] + 0.04, raw[1] - 0.40, raw[2])
                lane, lane_t = raw, t
                if lane[2] >= p['confidence_min']:
                    last_good = t
        pose, speed = world.odometry()
        lane_age = t - lane_t if lane_t is not None else 1e9
        lane_ok = (
            lane is not None
            and lane_age <= p['lane_timeout']
            and lane[2] >= p['confidence_min']
        )
        lost = 0.0 if lane_ok else (t - last_good if last_good is not None else 1e9)
        if k % 2 == 0:
            fsm.step(lane_ok, lane[0] if lane_ok else None, lost, pose[0])
        v, w = ctl.step(fsm.state, lane, lane_age if lane is not None else None, pose, 0.0, speed)
        assert not math.isnan(v) and not math.isnan(w)
        world.move(v, w, dt)
        k += 1

    assert world.x >= world.track_length
    assert sum(world.touches.values()) == 0
