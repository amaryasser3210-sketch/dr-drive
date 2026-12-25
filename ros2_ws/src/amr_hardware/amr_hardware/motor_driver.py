"""Motor driver node: converts /cmd_vel (v, w) to ESP32 motor duty commands.

Subscribes to /cmd_vel (geometry_msgs/Twist) from amr_control, applies
differential-drive inverse kinematics using SSOT parameters from
config/robot_params.yaml and config/sensor_params.yaml, and publishes JSON
motor commands on /hw/esp32/motor_cmd for esp32_bridge to transmit over UART
(0xBB 0x66 binary frame).
"""

import json
import math
import time
from typing import Tuple

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String

    _HAS_ROS2 = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    Twist = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    _HAS_ROS2 = False

from .config_loader import load_robot_params, load_sensor_params, require_key
from .esp32_bridge import CMD_FLAG_BRAKE, CMD_FLAG_ESTOP


def _apply_min_duty(duty: float, min_duty: float, eps: float = 1e-6) -> float:
    """Boost small non-zero duties to overcome static motor friction when min_duty > 0."""
    if min_duty <= 0.0 or abs(duty) <= eps:
        return duty
    if abs(duty) < min_duty:
        return math.copysign(min_duty, duty)
    return duty


def _ramp_value(current: float, target: float, max_step: float) -> float:
    if max_step <= 0.0:
        return target
    if target > current:
        return min(target, current + max_step)
    return max(target, current - max_step)


class TwistSlewLimiter:
    """Rate-limit body twist (v, omega) so motors never receive abrupt steps or brake slams."""

    def __init__(
        self,
        max_linear_accel: float,
        max_linear_decel: float,
        max_angular_accel: float,
    ):
        if max_linear_accel < 0.0 or max_linear_decel < 0.0 or max_angular_accel < 0.0:
            raise ValueError('Slew-rate limits must be >= 0')
        self.max_linear_accel = float(max_linear_accel)
        self.max_linear_decel = float(max_linear_decel)
        self.max_angular_accel = float(max_angular_accel)
        self.v = 0.0
        self.w = 0.0

    def reset(self) -> None:
        self.v = 0.0
        self.w = 0.0

    def step(self, target_v: float, target_w: float, dt: float) -> Tuple[float, float]:
        """Advance smoothed (v, omega) toward target over dt seconds."""
        v_t = float(target_v) if math.isfinite(float(target_v)) else 0.0
        w_t = float(target_w) if math.isfinite(float(target_w)) else 0.0
        dt_s = max(0.0, float(dt))
        if dt_s == 0.0:
            return self.v, self.w

        slowing = (abs(v_t) < abs(self.v)) or (v_t * self.v < 0.0)
        rate_v = self.max_linear_decel if slowing else self.max_linear_accel
        self.v = _ramp_value(self.v, v_t, rate_v * dt_s)
        self.w = _ramp_value(self.w, w_t, self.max_angular_accel * dt_s)
        return self.v, self.w


def twist_to_wheel_duties(
    v: float,
    omega: float,
    wheelbase: float,
    v_max: float,
    omega_max: float,
    max_wheel_speed_mps: float,
    max_duty: float = 1.0,
    min_duty: float = 0.0,
    left_scale: float = 1.0,
    right_scale: float = 1.0,
) -> Tuple[float, float]:
    """Convert body twist (v [m/s], omega [rad/s]) into normalized (left_duty, right_duty).

    Uses standard ROS REP-103 differential-drive kinematics:
      v_left  = v - (omega * wheelbase) / 2
      v_right = v + (omega * wheelbase) / 2
    where positive omega turns counter-clockwise (left).

    If either wheel exceeds max_duty, both wheels are scaled proportionally so
    the turning curvature is preserved.
    """
    if wheelbase <= 0.0:
        raise ValueError(f'wheelbase must be > 0, got {wheelbase}')
    if max_wheel_speed_mps <= 0.0:
        raise ValueError(f'max_wheel_speed_mps must be > 0, got {max_wheel_speed_mps}')
    if max_duty <= 0.0 or max_duty > 1.0:
        raise ValueError(f'max_duty must be in (0.0, 1.0], got {max_duty}')

    v_clean = float(v) if math.isfinite(float(v)) else 0.0
    w_clean = float(omega) if math.isfinite(float(omega)) else 0.0

    v_clamped = max(-abs(v_max), min(abs(v_max), v_clean))
    w_clamped = max(-abs(omega_max), min(abs(omega_max), w_clean))

    half_l = 0.5 * wheelbase
    v_left = v_clamped - w_clamped * half_l
    v_right = v_clamped + w_clamped * half_l

    d_left = (v_left / max_wheel_speed_mps) * left_scale
    d_right = (v_right / max_wheel_speed_mps) * right_scale

    d_left = _apply_min_duty(d_left, min_duty)
    d_right = _apply_min_duty(d_right, min_duty)

    peak = max(abs(d_left), abs(d_right))
    if peak > max_duty:
        scale = max_duty / peak
        d_left *= scale
        d_right *= scale

    return d_left, d_right


if _HAS_ROS2:

    class MotorDriverNode(Node):
        """Subscribes to /cmd_vel and publishes normalized wheel duties on /hw/esp32/motor_cmd."""

        def __init__(self):
            super().__init__('motor_driver')

            self.declare_parameter('config_dir', '')
            config_dir = str(self.get_parameter('config_dir').value) or None

            robot_cfg = load_robot_params(config_dir)
            sensors_cfg = load_sensor_params(config_dir)
            motor_cfg = require_key(sensors_cfg, 'motors', 'sensor_params.yaml:sensors')

            self.wheelbase = float(require_key(robot_cfg, 'wheelbase', 'robot_params.yaml:amr'))
            self.v_max = float(require_key(robot_cfg, 'v_max', 'robot_params.yaml:amr'))
            self.omega_max = float(require_key(robot_cfg, 'omega_max', 'robot_params.yaml:amr'))

            cmd_vel_topic = str(require_key(motor_cfg, 'cmd_vel_topic', 'sensors.motors'))
            motor_cmd_topic = str(require_key(motor_cfg, 'motor_cmd_topic', 'sensors.motors'))
            self.max_wheel_speed_mps = float(
                require_key(motor_cfg, 'max_wheel_speed_mps', 'sensors.motors')
            )
            self.max_duty = float(require_key(motor_cfg, 'max_duty', 'sensors.motors'))
            self.min_duty = float(require_key(motor_cfg, 'min_duty', 'sensors.motors'))
            self.left_scale = float(require_key(motor_cfg, 'left_scale', 'sensors.motors'))
            self.right_scale = float(require_key(motor_cfg, 'right_scale', 'sensors.motors'))
            self.cmd_timeout_s = float(require_key(motor_cfg, 'cmd_timeout_s', 'sensors.motors'))
            publish_hz = float(require_key(motor_cfg, 'publish_hz', 'sensors.motors'))
            self.brake_on_zero = bool(require_key(motor_cfg, 'brake_on_zero', 'sensors.motors'))
            max_lin_acc = float(require_key(motor_cfg, 'max_linear_accel', 'sensors.motors'))
            max_lin_dec = float(require_key(motor_cfg, 'max_linear_decel', 'sensors.motors'))
            max_ang_acc = float(require_key(motor_cfg, 'max_angular_accel', 'sensors.motors'))

            self._publish_period = 1.0 / max(publish_hz, 1.0)
            self._slew_limiter = TwistSlewLimiter(max_lin_acc, max_lin_dec, max_ang_acc)
            self._target_v = 0.0
            self._target_w = 0.0
            self._last_cmd_time = 0.0
            self._last_pub_time = 0.0
            self._timed_out = True

            self.motor_pub = self.create_publisher(String, motor_cmd_topic, 10)
            self.cmd_sub = self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 10)
            self._timer = self.create_timer(self._publish_period, self._publish_motor_cmd)

            self.get_logger().info(
                f'motor_driver started ({cmd_vel_topic} -> {motor_cmd_topic}, '
                f'L={self.wheelbase:.4f}m, v_wheel_max={self.max_wheel_speed_mps:.2f}m/s, '
                f'rate={publish_hz:.1f}Hz)'
            )

        def _on_cmd_vel(self, msg: Twist) -> None:
            self._target_v = float(msg.linear.x)
            self._target_w = float(msg.angular.z)
            self._last_cmd_time = time.monotonic()
            self._timed_out = False

        def _publish_payload(self, left_duty: float, right_duty: float, flags: int) -> None:
            msg = String()
            msg.data = json.dumps(
                {
                    'left_duty': round(left_duty, 4),
                    'right_duty': round(right_duty, 4),
                    'flags': int(flags),
                },
                separators=(',', ':'),
            )
            self.motor_pub.publish(msg)

        def _publish_motor_cmd(self) -> None:
            now = time.monotonic()
            if self._last_pub_time <= 0.0:
                dt = self._publish_period
            else:
                dt = min(now - self._last_pub_time, 0.2)
            self._last_pub_time = now

            if self._timed_out or (now - self._last_cmd_time > self.cmd_timeout_s):
                self._timed_out = True
                target_v, target_w = 0.0, 0.0
            else:
                target_v, target_w = self._target_v, self._target_w

            v_smooth, w_smooth = self._slew_limiter.step(target_v, target_w, dt)

            left_duty, right_duty = twist_to_wheel_duties(
                v=v_smooth,
                omega=w_smooth,
                wheelbase=self.wheelbase,
                v_max=self.v_max,
                omega_max=self.omega_max,
                max_wheel_speed_mps=self.max_wheel_speed_mps,
                max_duty=self.max_duty,
                min_duty=self.min_duty,
                left_scale=self.left_scale,
                right_scale=self.right_scale,
            )

            flags = 0
            if self.brake_on_zero and abs(left_duty) < 1e-6 and abs(right_duty) < 1e-6:
                flags = CMD_FLAG_BRAKE
            self._publish_payload(left_duty, right_duty, flags)

        def destroy_node(self):
            self._publish_payload(0.0, 0.0, CMD_FLAG_ESTOP)
            return super().destroy_node()


def main(args=None):
    if not _HAS_ROS2:
        raise RuntimeError('motor_driver requires ROS 2 (rclpy) to run as a node.')
    rclpy.init(args=args)
    node = MotorDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
