"""Lane detection bridge node: forwards camera images to lane_logic and publishes LaneDetection."""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from amr_interfaces.msg import LaneDetection


class LaneDetectionNode(Node):
    """Pure ROS 2 bridge between camera/control topics and the lane_logic node."""

    def __init__(self):
        super().__init__('lane_detection_node')

        # Only topic routing parameters live here; all vision parameters live in lane_logic.
        image_topic = str(self._require_param('image_topic', Parameter.Type.STRING))
        internal_image_topic = str(
            self._require_param('internal_image_topic', Parameter.Type.STRING)
        )
        internal_result_topic = str(
            self._require_param('internal_result_topic', Parameter.Type.STRING)
        )
        lane_topic = str(self._require_param('lane_topic', Parameter.Type.STRING))

        self._last_frame_id = ''

        # Forward incoming camera frames to lane_logic untouched.
        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            1,
        )
        self.internal_image_pub = self.create_publisher(
            Image,
            internal_image_topic,
            1,
        )

        # Receive [lateral_offset, heading_error] from lane_logic and publish LaneDetection.
        self.result_sub = self.create_subscription(
            Float32MultiArray,
            internal_result_topic,
            self.result_callback,
            1,
        )
        self.lane_pub = self.create_publisher(LaneDetection, lane_topic, 1)

        self.get_logger().info(
            f'lane_detection_node started '
            f'(image={image_topic} -> {internal_image_topic}, '
            f'result={internal_result_topic} -> {lane_topic})'
        )

    def _require_param(self, name: str, param_type: Parameter.Type):
        """Declare a mandatory ROS parameter with no default; fail fast if unset."""
        param = self.declare_parameter(name, param_type)
        if param.type_ == Parameter.Type.NOT_SET:
            raise RuntimeError(
                f"Missing required parameter '{name}'. "
                "Load SSOT config via: --ros-args --params-file <repo>/config/lane_detection.yaml"
            )
        return param.value

    def image_callback(self, msg: Image):
        self._last_frame_id = msg.header.frame_id
        self.internal_image_pub.publish(msg)

    def result_callback(self, msg: Float32MultiArray):
        if len(msg.data) < 2:
            self.get_logger().warn(
                f'Ignoring malformed lane result with length {len(msg.data)} (expected >= 2)'
            )
            return

        lane_msg = LaneDetection()
        lane_msg.header.stamp = self.get_clock().now().to_msg()
        lane_msg.header.frame_id = self._last_frame_id
        lane_msg.lateral_offset = float(msg.data[0])
        lane_msg.heading_error = float(msg.data[1])
        lane_msg.confidence = 1.0
        self.lane_pub.publish(lane_msg)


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
