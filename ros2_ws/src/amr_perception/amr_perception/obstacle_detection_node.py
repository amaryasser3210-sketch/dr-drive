"""Skeleton of obstacle detection: right wiring, no detection logic yet."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from amr_interfaces.msg import ObstacleArray


class ObstacleDetectionNode(Node):
    """Reads the ultrasonic range, publishes the list of obstacles."""

    def __init__(self):
        super().__init__('obstacle_detection_node')
        self.create_subscription(Range, '/range', self.on_range, 10)
        self.obs_pub = self.create_publisher(ObstacleArray, '/perception/obstacles', 10)
        self.get_logger().info('obstacle_detection_node started (skeleton: empty list)')

    def on_range(self, rng):
        msg = ObstacleArray()
        msg.header = rng.header   # obstacles list stays empty for now
        self.obs_pub.publish(msg)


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
