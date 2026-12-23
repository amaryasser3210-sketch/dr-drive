"""Wheel encoder driver node: consumes ESP32 packets and publishes sensor_msgs/JointState."""

import json
import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .config_loader import load_robot_params, load_sensor_params, require_key


class WheelEncoderDriverNode(Node):
    """Subscribes to /hw/esp32/packet and publishes /joint_states (sensor_msgs/JointState)."""

    def __init__(self):
        super().__init__('wheel_encoder_driver')

        self.declare_parameter('config_dir', '')
        config_dir = str(self.get_parameter('config_dir').value) or None

        sensors_cfg = load_sensor_params(config_dir)
        robot_cfg = load_robot_params(config_dir)
        cfg = require_key(sensors_cfg, 'wheel_encoders', 'sensor_params.yaml:sensors')

        topic = str(require_key(cfg, 'topic', 'sensors.wheel_encoders'))
        packet_topic = str(require_key(cfg, 'packet_topic', 'sensors.wheel_encoders'))
        self.frame_id = str(require_key(cfg, 'frame_id', 'sensors.wheel_encoders'))
        joint_names = require_key(cfg, 'joint_names', 'sensors.wheel_encoders')
        if not isinstance(joint_names, list) or len(joint_names) != 2:
            raise ValueError('sensors.wheel_encoders.joint_names must have [left, right] names')
        self.joint_names = [str(n) for n in joint_names]

        fields_cfg = require_key(cfg, 'fields', 'sensors.wheel_encoders')
        self.f_left_ticks = str(require_key(fields_cfg, 'left_ticks', 'sensors.wheel_encoders.fields'))
        self.f_right_ticks = str(require_key(fields_cfg, 'right_ticks', 'sensors.wheel_encoders.fields'))
        self.f_left_vel = fields_cfg.get('left_velocity_rad_s')
        self.f_right_vel = fields_cfg.get('right_velocity_rad_s')
        self.f_dt_ms = fields_cfg.get('dt_ms')

        ticks_per_rev = float(require_key(robot_cfg, 'encoder_ticks_per_rev', 'robot_params.yaml:amr'))
        if ticks_per_rev <= 0.0:
            raise ValueError('amr.encoder_ticks_per_rev must be > 0')
        self.rad_per_tick = (2.0 * math.pi) / ticks_per_rev

        wheel_radius = float(require_key(robot_cfg, 'wheel_radius', 'robot_params.yaml:amr'))
        wheelbase = float(require_key(robot_cfg, 'wheelbase', 'robot_params.yaml:amr'))
        v_max = float(require_key(robot_cfg, 'v_max', 'robot_params.yaml:amr'))
        omega_max = float(require_key(robot_cfg, 'omega_max', 'robot_params.yaml:amr'))
        max_wheel_mps = abs(v_max) + 0.5 * abs(omega_max) * wheelbase
        # Generous 3x margin above physical max wheel speed to drop corrupted UART int32 spikes.
        self.max_wheel_rad_s = (max_wheel_mps / wheel_radius) * 3.0
        self._dropped_spikes = 0

        self._prev_left_rad: Optional[float] = None
        self._prev_right_rad: Optional[float] = None
        self._prev_stamp_ns: Optional[int] = None

        self.joint_pub = self.create_publisher(JointState, topic, 20)
        self.packet_sub = self.create_subscription(String, packet_topic, self._on_packet, 20)

        self.get_logger().info(
            f'wheel_encoder_driver started (packet={packet_topic}, topic={topic}, '
            f'joints={self.joint_names}, ticks_per_rev={ticks_per_rev:.0f})'
        )

    def _on_packet(self, msg: String) -> None:
        try:
            packet = json.loads(msg.data)
            fields = packet['fields']
        except (ValueError, KeyError, TypeError):
            return

        if self.f_left_ticks not in fields or self.f_right_ticks not in fields:
            return

        left_rad = float(fields[self.f_left_ticks]) * self.rad_per_tick
        right_rad = float(fields[self.f_right_ticks]) * self.rad_per_tick

        stamp_ns = packet.get('stamp_ns')
        if not isinstance(stamp_ns, int) or stamp_ns <= 0:
            stamp_ns = self.get_clock().now().nanoseconds

        # Reject corrupted single-frame UART tick spikes (no-CRC link guard).
        dt_s = 0.0
        if self.f_dt_ms and self.f_dt_ms in fields:
            dt_s = float(fields[self.f_dt_ms]) / 1000.0
        elif self._prev_stamp_ns is not None and stamp_ns > self._prev_stamp_ns:
            dt_s = (stamp_ns - self._prev_stamp_ns) / 1e9

        if self._prev_left_rad is not None and self._prev_right_rad is not None:
            max_delta_rad = self.max_wheel_rad_s * max(dt_s, 0.05)
            if (
                abs(left_rad - self._prev_left_rad) > max_delta_rad
                or abs(right_rad - self._prev_right_rad) > max_delta_rad
            ):
                self._dropped_spikes += 1
                if self._dropped_spikes <= 5 or self._dropped_spikes % 50 == 0:
                    self.get_logger().warn(
                        f'Dropped encoder spike #{self._dropped_spikes}: '
                        f'dL={left_rad - self._prev_left_rad:.2f} rad, '
                        f'dR={right_rad - self._prev_right_rad:.2f} rad (limit={max_delta_rad:.2f})'
                    )
                return

        # Use explicit velocity fields if the ESP32 provides them; otherwise differentiate ticks.
        if (
            self.f_left_vel
            and self.f_right_vel
            and self.f_left_vel in fields
            and self.f_right_vel in fields
        ):
            left_vel = float(fields[self.f_left_vel])
            right_vel = float(fields[self.f_right_vel])
        else:
            if dt_s > 0.0 and self._prev_left_rad is not None and self._prev_right_rad is not None:
                left_vel = (left_rad - self._prev_left_rad) / dt_s
                right_vel = (right_rad - self._prev_right_rad) / dt_s
            else:
                left_vel = 0.0
                right_vel = 0.0

        self._prev_left_rad = left_rad
        self._prev_right_rad = right_rad
        self._prev_stamp_ns = stamp_ns

        js = JointState()
        js.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
        js.header.frame_id = self.frame_id
        js.name = list(self.joint_names)
        js.position = [left_rad, right_rad]
        js.velocity = [left_vel, right_vel]

        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = WheelEncoderDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
