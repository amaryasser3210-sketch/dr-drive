"""
Motion controller: Stanley + speed PI -> /cmd_vel.

FOLLOWING states : Stanley on the camera lane measurement (Task 1 and Task 2).
CHANGING states  : Stanley along a planned 0.40 m sideways path, using odometry.
Anything else    : stopped.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from amr_interfaces.msg import LaneDetection, ObstacleArray, MissionState

from amr_control.config_loader import load_control_params, resolve_config_dir
from amr_control.controller import MotionController
from amr_control import mission_states as ms

DT = 0.05   # control period (s), 20 Hz


def yaw_from_quaternion(q):
    """Heading (rad) from a ROS quaternion, rotation about the vertical axis only."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MotionControllerNode(Node):
    """Reads perception, state estimate and mission state, publishes /cmd_vel."""

    def __init__(self):
        super().__init__('motion_controller_node')

        # All numbers come from config/ (SSOT); the launch file passes its folder.
        # The launch file passes config_dir; with `ros2 run` it is found automatically.
        config_dir = resolve_config_dir(self.declare_parameter('config_dir', '').value)
        task = int(self.declare_parameter('task', 2).value)
        self.p = load_control_params(config_dir)
        self.get_logger().info(f'control params (task={task}): {self.p}')

        self.controller = MotionController(self.p, DT, task=task)

        self.lane = None
        self.lane_time = None            # when the last lane message arrived
        self.obstacles = None
        self.pose = None                 # (x, y, yaw) from /state_estimate
        self.speed = None                # measured forward speed (m/s)
        self.pose_time = None
        self.mission = ms.IDLE

        # Inputs (HANDBOOK 9.3)
        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 self.on_obstacles, 10)
        self.create_subscription(Odometry, '/state_estimate', self.on_state, 10)
        self.create_subscription(MissionState, '/mission/state', self.on_mission, 10)

        # Output
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_timer(DT, self.control_loop)
        self.get_logger().info('motion_controller_node started (Stanley + speed PI)')

    def on_lane(self, msg):
        self.lane = msg
        self.lane_time = self.get_clock().now()

    def on_obstacles(self, msg):
        self.obstacles = msg

    def on_state(self, msg):
        pos = msg.pose.pose.position
        self.pose = (pos.x, pos.y, yaw_from_quaternion(msg.pose.pose.orientation))
        self.speed = msg.twist.twist.linear.x
        self.pose_time = self.get_clock().now()

    def on_mission(self, msg):
        self.mission = msg.state

    def age(self, stamp):
        if stamp is None:
            return None
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def control_loop(self):
        lane = None
        if self.lane is not None:
            lane = (self.lane.lateral_offset, self.lane.heading_error, self.lane.confidence)
        v, w = self.controller.step(self.mission, lane, self.age(self.lane_time),
                                    self.pose, self.age(self.pose_time), self.speed)
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MotionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
