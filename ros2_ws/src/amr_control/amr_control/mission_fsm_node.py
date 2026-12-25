"""
Mission state machine node: runs MissionLogic at 10 Hz and publishes /mission/state.

All decisions are in mission_logic.py (pure Python, unit-tested). This node only
collects the inputs from ROS topics and publishes the result.
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from amr_interfaces.msg import LaneDetection, ObstacleArray, MissionState

from amr_control.config_loader import load_control_params, resolve_config_dir
from amr_control.mission_logic import MissionLogic
from amr_control import mission_states as ms


class MissionFsmNode(Node):
    """Decides the current mission state and publishes it on /mission/state."""

    def __init__(self):
        super().__init__('mission_fsm_node')

        # The launch file passes config_dir; with `ros2 run` it is found automatically.
        config_dir = resolve_config_dir(self.declare_parameter('config_dir', '').value)
        task = int(self.declare_parameter('task', 2).value)
        self.p = load_control_params(config_dir)
        self.logic = MissionLogic(self.p, lane_change_enabled=(task != 1))

        self.lane = None
        self.lane_time = None
        self.last_good_lane = None
        self.x = None                    # odometry forward position
        self.started = self.get_clock().now()   # stay IDLE for start_delay (IMU calibration)

        # Inputs (HANDBOOK 9.3)
        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 self.on_obstacles, 10)
        self.create_subscription(Odometry, '/state_estimate', self.on_estimate, 10)

        # Output: 10 Hz, so the controller reacts quickly to a state change
        self.state_pub = self.create_publisher(MissionState, '/mission/state', 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info(f'mission_fsm_node started in IDLE (task={task})')

    def on_lane(self, msg):
        self.lane = msg
        self.lane_time = self.get_clock().now()
        if msg.confidence >= self.p['confidence_min']:
            self.last_good_lane = self.lane_time

    def on_obstacles(self, msg):
        # every reading counts toward the debounce (confirm_count in a row)
        self.logic.on_obstacles([(o.range, o.confidence) for o in msg.obstacles])

    def on_estimate(self, msg):
        self.x = msg.pose.pose.position.x

    def seconds_since(self, stamp):
        if stamp is None:
            return float('inf')
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def step(self):
        lane_age = self.seconds_since(self.lane_time)
        lane_ok = self.lane is not None and lane_age <= self.p['lane_timeout'] \
            and self.lane.confidence >= self.p['confidence_min']
        lane_e_y = self.lane.lateral_offset if lane_ok else None
        lost_for = 0.0 if lane_ok else self.seconds_since(self.last_good_lane)

        old = self.logic.state
        if self.seconds_since(self.started) < self.p['start_delay']:
            new = old                    # keep still while localization calibrates the gyro
        else:
            new = self.logic.step(lane_ok, lane_e_y, lost_for, self.x)
        if new != old:
            self.get_logger().info(f'{ms.NAMES[old]} -> {ms.NAMES[new]}')

        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = new
        msg.description = ms.NAMES[new]
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionFsmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
