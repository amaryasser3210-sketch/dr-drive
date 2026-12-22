"""Obstacle detection node: ultrasonic /range -> filtered ObstacleArray."""

from collections import deque
import math
import statistics
import struct
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Range

from amr_interfaces.msg import Obstacle, ObstacleArray


LANE_UNKNOWN = 0
LANE_LEFT = 1
LANE_RIGHT = 2


class UltrasonicObstacleFilter:
    """Median filter + hit/miss debounce for a single forward-facing ultrasonic sensor."""

    def __init__(
        self,
        min_valid_range_m: float,
        detect_distance_m: float,
        filter_window: int,
        confirm_hits: int,
        clear_misses: int,
    ):
        if filter_window < 1 or confirm_hits < 1 or clear_misses < 1:
            raise ValueError('filter_window, confirm_hits, and clear_misses must be >= 1')

        self.min_valid_range_m = float(min_valid_range_m)
        self.detect_distance_m = float(detect_distance_m)
        self.confirm_hits = int(confirm_hits)
        self.clear_misses = int(clear_misses)

        self._window = deque(maxlen=int(filter_window))
        self._hit_count = 0
        self._miss_count = 0
        self._active = False
        self._last_filtered: Optional[float] = None

    def update(self, raw_range: float, sensor_min: float, sensor_max: float) -> Optional[float]:
        """Process a Range sample; return filtered distance in m when active."""
        min_ok = max(self.min_valid_range_m, float(sensor_min))
        max_ok = float(sensor_max)

        is_valid = math.isfinite(raw_range) and (min_ok <= raw_range <= max_ok)
        in_detect_zone = False

        if is_valid:
            self._window.append(float(raw_range))
            filtered = float(statistics.median(self._window))
            self._last_filtered = filtered
            in_detect_zone = filtered <= self.detect_distance_m

        if in_detect_zone:
            self._hit_count += 1
            self._miss_count = 0
            if self._hit_count >= self.confirm_hits:
                self._active = True
        else:
            self._miss_count += 1
            self._hit_count = 0
            if self._miss_count >= self.clear_misses:
                self._active = False
                self._window.clear()
                self._last_filtered = None

        return self._last_filtered if self._active else None


class ObstacleDetectionNode(Node):
    """Reads /range (and optional /state_estimate), publishes /perception/obstacles."""

    def __init__(self):
        super().__init__('obstacle_detection_node')

        # All parameters come from SSOT config/obstacle_detection.yaml (no hardcoded defaults).
        range_topic = str(self._require_param('range_topic', Parameter.Type.STRING))
        obstacles_topic = str(self._require_param('obstacles_topic', Parameter.Type.STRING))
        state_topic = str(self._require_param('state_estimate_topic', Parameter.Type.STRING))

        min_valid_range_m = float(self._require_param('min_valid_range_m', Parameter.Type.DOUBLE))
        detect_distance_m = float(self._require_param('detect_distance_m', Parameter.Type.DOUBLE))
        filter_window = int(self._require_param('filter_window', Parameter.Type.INTEGER))
        confirm_hits = int(self._require_param('confirm_hits', Parameter.Type.INTEGER))
        clear_misses = int(self._require_param('clear_misses', Parameter.Type.INTEGER))
        self.lane_divider_y_m = float(
            self._require_param('lane_divider_y_m', Parameter.Type.DOUBLE)
        )

        self.filter = UltrasonicObstacleFilter(
            min_valid_range_m=min_valid_range_m,
            detect_distance_m=detect_distance_m,
            filter_window=filter_window,
            confirm_hits=confirm_hits,
            clear_misses=clear_misses,
        )

        self._robot_x: Optional[float] = None
        self._robot_y: Optional[float] = None

        # raw=True: convert in our own callback, so a +Inf range cannot break the executor
        self.create_subscription(Range, range_topic, self._on_range_raw, 10, raw=True)
        self.create_subscription(Odometry, state_topic, self.on_state, 10)
        self.obs_pub = self.create_publisher(ObstacleArray, obstacles_topic, 10)

        self.get_logger().info(
            f'obstacle_detection_node started (range={range_topic}, '
            f'obstacles={obstacles_topic}, detect<={detect_distance_m:.2f}m, '
            f'window={filter_window}, hits={confirm_hits}, misses={clear_misses})'
        )

    def _require_param(self, name: str, param_type: Parameter.Type):
        """Declare a mandatory ROS parameter with no default; fail fast if missing."""
        param = self.declare_parameter(name, param_type)
        if param.type_ == Parameter.Type.NOT_SET:
            raise RuntimeError(
                f"Missing required parameter '{name}'. "
                "Load SSOT config via: "
                "--ros-args --params-file <repo>/config/obstacle_detection.yaml"
            )
        return param.value

    def on_state(self, msg: Odometry) -> None:
        self._robot_x = float(msg.pose.pose.position.x)
        self._robot_y = float(msg.pose.pose.position.y)

    def _infer_lane(self) -> int:
        if self._robot_y is None:
            return LANE_UNKNOWN
        return LANE_LEFT if self._robot_y > self.lane_divider_y_m else LANE_RIGHT

    def on_range(self, rng: Range) -> None:
        detected_range = self.filter.update(rng.range, rng.min_range, rng.max_range)

        out = ObstacleArray()
        out.header = rng.header

        if detected_range is not None:
            obs = Obstacle()
            obs.range = float(detected_range)
            obs.bearing = 0.0  # forward-facing ultrasonic sensor
            obs.lane = self._infer_lane()
            obs.distance_from_start = (
                float(self._robot_x + detected_range) if self._robot_x is not None else 0.0
            )
            obs.confidence = 1.0
            out.obstacles.append(obs)

        self.obs_pub.publish(out)

    def _on_range_raw(self, data: bytes) -> None:
        """Convert a raw /range message; fall back to reading the range from the bytes."""
        try:
            rng = deserialize_message(data, Range)
        except Exception:  # noqa: B902  (+Inf cannot be converted on Humble)
            rng = Range()
            rng.header.stamp = self.get_clock().now().to_msg()
            rng.header.frame_id = 'ultrasonic_link'
            value = range_from_cdr(data)
            # +Inf / -Inf / unreadable -> outside [min, max] -> the filter counts a miss
            rng.min_range, rng.max_range = 0.0, 0.0
            # Gazebo uses FLT_MAX for no echo: anything outside 0..100 m is no echo
            if value is not None and math.isfinite(value) and 0.0 <= value <= 100.0:
                rng.min_range, rng.max_range, rng.range = 0.02, 4.0, float(value)
        self.on_range(rng)


def range_from_cdr(data: bytes) -> Optional[float]:
    """Return the 'range' field of a CDR-serialised sensor_msgs/Range (its last float32)."""
    if len(data) < 8:
        return None
    little = data[1] == 1          # CDR encapsulation: 0x0001 little-endian, 0x0000 big
    return struct.unpack('<f' if little else '>f', data[-4:])[0]


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
