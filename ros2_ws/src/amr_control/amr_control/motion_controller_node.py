"""Skeleton of the motion controller: right wiring, no control logic yet."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from amr_interfaces.msg import LaneDetection, ObstacleArray, MissionState


class MotionControllerNode(Node):
    """Reads perception and mission state, publishes /cmd_vel."""

    def __init__(self):
        super().__init__('motion_controller_node')

        # Latest message received on each input (None until the first arrives)
        self.lane = None
        self.obstacles = None
        self.mission = None

        # Inputs (HANDBOOK 9.3)
        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 self.on_obstacles, 10)
        self.create_subscription(MissionState, '/mission/state', self.on_mission, 10)

        # Output
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Control loop at 20 Hz
        self.create_timer(0.05, self.control_loop)

        self.get_logger().info('motion_controller_node started (skeleton: zero velocity)')

    def on_lane(self, msg):
        self.lane = msg

    def on_obstacles(self, msg):
        self.obstacles = msg

    def on_mission(self, msg):
        self.mission = msg
        self.get_logger().info(f'mission state received: {msg.state}')

    def control_loop(self):
        cmd = Twist()  # all fields are 0.0, so the robot stays stopped (safe default)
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
