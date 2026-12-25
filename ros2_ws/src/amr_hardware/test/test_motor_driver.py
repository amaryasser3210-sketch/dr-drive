"""Unit tests for differential-drive /cmd_vel -> wheel duty mapping in amr_hardware.motor_driver."""

import pytest

from amr_hardware.config_loader import load_sensor_params
from amr_hardware.motor_driver import TwistSlewLimiter, twist_to_wheel_duties


WHEELBASE = 0.2168
V_MAX = 2.1
OMEGA_MAX = 2.0
MAX_WHEEL_SPEED = 0.60


def test_straight_forward_and_reverse():
    l_fwd, r_fwd = twist_to_wheel_duties(0.30, 0.0, WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED)
    assert l_fwd == pytest.approx(0.5)
    assert r_fwd == pytest.approx(0.5)

    l_rev, r_rev = twist_to_wheel_duties(-0.30, 0.0, WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED)
    assert l_rev == pytest.approx(-0.5)
    assert r_rev == pytest.approx(-0.5)


def test_spin_in_place_ccw_positive():
    # Positive omega (CCW / left turn): left wheel reverses, right wheel goes forward
    l_d, r_d = twist_to_wheel_duties(0.0, 1.0, WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED)
    expected = (0.5 * WHEELBASE) / MAX_WHEEL_SPEED
    assert l_d == pytest.approx(-expected)
    assert r_d == pytest.approx(expected)


def test_proportional_saturation_preserves_turn_ratio():
    # Request high forward speed + turn so right wheel exceeds max_duty=0.8
    l_d, r_d = twist_to_wheel_duties(
        0.55, 1.0, WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED, max_duty=0.8
    )
    assert r_d == pytest.approx(0.8)
    v_l = 0.55 - 0.5 * WHEELBASE
    v_r = 0.55 + 0.5 * WHEELBASE
    assert l_d / r_d == pytest.approx(v_l / v_r)


def test_clamps_v_max_and_omega_max():
    l_d, r_d = twist_to_wheel_duties(10.0, 0.0, WHEELBASE, 0.30, OMEGA_MAX, MAX_WHEEL_SPEED)
    assert l_d == pytest.approx(0.5)
    assert r_d == pytest.approx(0.5)

    l_w, r_w = twist_to_wheel_duties(0.0, 10.0, WHEELBASE, V_MAX, 1.0, MAX_WHEEL_SPEED)
    expected = (0.5 * WHEELBASE) / MAX_WHEEL_SPEED
    assert l_w == pytest.approx(-expected)
    assert r_w == pytest.approx(expected)


def test_scale_trim_and_min_duty():
    l_d, r_d = twist_to_wheel_duties(
        0.30, 0.0, WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED, left_scale=0.9, right_scale=1.0
    )
    assert l_d == pytest.approx(0.45)
    assert r_d == pytest.approx(0.50)

    l_min, r_min = twist_to_wheel_duties(
        0.02, 0.0, WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED, min_duty=0.15
    )
    assert l_min == pytest.approx(0.15)
    assert r_min == pytest.approx(0.15)


def test_zero_and_non_finite_stop():
    assert twist_to_wheel_duties(0.0, 0.0, WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED) == (0.0, 0.0)
    assert twist_to_wheel_duties(
        float('nan'), float('inf'), WHEELBASE, V_MAX, OMEGA_MAX, MAX_WHEEL_SPEED
    ) == (0.0, 0.0)


def test_twist_slew_limiter_ramps_accel_decel_and_turn():
    limiter = TwistSlewLimiter(max_linear_accel=0.5, max_linear_decel=1.0, max_angular_accel=1.5)
    dt = 0.05

    # Accelerates smoothly from 0 toward 0.25 m/s without jumping
    v1, w1 = limiter.step(0.25, 0.60, dt)
    assert v1 == pytest.approx(0.025)
    assert w1 == pytest.approx(0.075)

    for _ in range(19):
        v, w = limiter.step(0.25, 0.60, dt)
    assert v == pytest.approx(0.25)
    assert w == pytest.approx(0.60)

    # Decelerates smoothly toward 0 on stop / timeout
    v_dec, w_dec = limiter.step(0.0, 0.0, dt)
    assert v_dec == pytest.approx(0.20)
    assert w_dec == pytest.approx(0.525)


def test_repo_motor_smoothness_config_valid():
    motors_cfg = load_sensor_params()['motors']
    assert motors_cfg['max_linear_accel'] > 0.0
    assert motors_cfg['max_linear_decel'] > 0.0
    assert motors_cfg['max_angular_accel'] > 0.0
    assert motors_cfg['brake_on_zero'] is False
