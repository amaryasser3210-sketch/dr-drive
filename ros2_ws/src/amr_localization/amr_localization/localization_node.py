"""Skeleton of localization: right wiring, no odometry/EKF yet."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry


class LocalizationNode(Node):
    """Reads wheel encoders + IMU, publishes /odom and /state_estimate."""

    def __init__(self):
        super().__init__('localization_node')
        self.imu = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.state_pub = self.create_publisher(Odometry, '/state_estimate', 10)
        self.get_logger().info('localization_node started (skeleton: pose at origin)')

    def on_imu(self, msg):
        self.imu = msg

    def on_joints(self, joints):
        msg = Odometry()
        msg.header.stamp = joints.header.stamp
        msg.header.frame_id = 'odom'          # HANDBOOK 10.4
        msg.child_frame_id = 'base_link'
        msg.pose.pose.orientation.w = 1.0     # valid "no rotation" quaternion
        self.odom_pub.publish(msg)
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
