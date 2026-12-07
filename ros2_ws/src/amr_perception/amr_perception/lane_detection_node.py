"""Skeleton of lane detection: right wiring, no image processing yet."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from amr_interfaces.msg import LaneDetection


class LaneDetectionNode(Node):
    """Reads camera images, publishes the lane measurement."""

    def __init__(self):
        super().__init__('lane_detection_node')
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 10)
        self.lane_pub = self.create_publisher(LaneDetection, '/perception/lane', 10)
        self.get_logger().info('lane_detection_node started (skeleton: confidence 0)')

    def on_image(self, img):
        msg = LaneDetection()
        msg.header = img.header
        msg.confidence = 0.0   # no real measurement yet
        self.lane_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
