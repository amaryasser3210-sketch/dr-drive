"""Skeleton of the mission state machine: right wiring, always IDLE for now."""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from amr_interfaces.msg import LaneDetection, ObstacleArray, MissionState

# Mission FSM states (HANDBOOK 10.2)
IDLE = 0
LANE_FOLLOW_RIGHT = 1
LANE_FOLLOW_LEFT = 2
LANE_CHANGE_LEFT = 3
LANE_CHANGE_RIGHT = 4
OBSTACLE_STOP = 5
FINISHED = 6
FAULT = 7


class MissionFsmNode(Node):
    """Decides the current mission state and publishes it on /mission/state."""

    def __init__(self):
        super().__init__('mission_fsm_node')
        self.state = IDLE
        self.lane = None
        self.obstacles = None
        self.estimate = None

        # Inputs (HANDBOOK 9.3)
        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 self.on_obstacles, 10)
        self.create_subscription(Odometry, '/state_estimate', self.on_estimate, 10)

        # Output
        self.state_pub = self.create_publisher(MissionState, '/mission/state', 10)
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info('mission_fsm_node started (skeleton: always IDLE)')

    def on_lane(self, msg):
        self.lane = msg

    def on_obstacles(self, msg):
        self.obstacles = msg

    def on_estimate(self, msg):
        self.estimate = msg

    def publish_state(self):
        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.state
        msg.description = 'IDLE'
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
