"""State estimation node: wheel odometry + simple 2D EKF fusing wheel encoders and IMU."""

import math
import os
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster
import yaml


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float):
    """Convert planar yaw angle (rad) to (x, y, z, w) quaternion."""
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


def resolve_config_dir(explicit_dir: str = '') -> str:
    """Locate the repository SSOT config/ folder."""
    if explicit_dir:
        resolved = os.path.abspath(explicit_dir)
        if not os.path.isdir(resolved):
            raise FileNotFoundError(f"Configured config_dir does not exist: '{resolved}'")
        return resolved

    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(current, 'config')
        if os.path.isfile(os.path.join(candidate, 'robot_params.yaml')):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent

    raise FileNotFoundError(
        "Could not locate SSOT config/ folder containing robot_params.yaml. "
        "Set parameter config_dir in config/localization.yaml."
    )


class Ekf2D:
    """Simple 5-state 2D Extended Kalman Filter for a differential-drive robot.

    State vector:
        x = [px, py, theta, v, omega]^T
            px, py : 2D position in odom frame (m)
            theta  : heading angle (rad)
            v      : forward linear velocity (m/s)
            omega  : yaw angular velocity (rad/s)
    """

    def __init__(
        self,
        p0_diag,
        q_diag,
        r_odom_v: float,
        r_odom_omega: float,
        r_imu_omega: float,
    ):
        self.x = np.zeros(5, dtype=float)
        self.P = np.diag(np.asarray(p0_diag, dtype=float))
        self.Q_per_sec = np.diag(np.asarray(q_diag, dtype=float))

        # Measurement matrices (linear in our state vector):
        #   wheel odometry measures [v, omega]
        #   IMU gyro measures [omega]
        self.H_odom = np.array(
            [
                [0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        self.R_odom = np.diag([float(r_odom_v), float(r_odom_omega)])

        self.H_imu = np.array([[0.0, 0.0, 0.0, 0.0, 1.0]], dtype=float)
        self.R_imu = np.array([[float(r_imu_omega)]], dtype=float)

    def predict(self, dt: float) -> None:
        """Predict next state and covariance using constant-velocity unicycle model."""
        if dt <= 0.0:
            return

        px, py, theta, v, omega = self.x

        # 1. Nonlinear state propagation
        self.x[0] = px + v * math.cos(theta) * dt
        self.x[1] = py + v * math.sin(theta) * dt
        self.x[2] = wrap_angle(theta + omega * dt)
        # v and omega stay constant in the prediction step

        # 2. Jacobian F = df/dx evaluated at current state
        F = np.eye(5, dtype=float)
        F[0, 2] = -v * math.sin(theta) * dt
        F[0, 3] = math.cos(theta) * dt
        F[1, 2] = v * math.cos(theta) * dt
        F[1, 3] = math.sin(theta) * dt
        F[2, 4] = dt

        # 3. Covariance propagation
        self.P = F @ self.P @ F.T + self.Q_per_sec * dt

    def _kalman_update(self, H: np.ndarray, z: np.ndarray, R: np.ndarray) -> None:
        """Standard EKF measurement update (Joseph form for numerical stability)."""
        y = z - H @ self.x                                  # innovation (error)
        S = H @ self.P @ H.T + R                            # innovation covariance
        K = self.P @ H.T @ np.linalg.inv(S)                 # Kalman gain

        self.x = self.x + K @ y
        self.x[2] = wrap_angle(self.x[2])

        I = np.eye(5, dtype=float)
        I_KH = I - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

    def update_odom(self, v_meas: float, omega_meas: float) -> None:
        """Fuse wheel odometry forward speed and turn rate."""
        z = np.array([float(v_meas), float(omega_meas)], dtype=float)
        self._kalman_update(self.H_odom, z, self.R_odom)

    def update_imu_omega(self, omega_meas: float) -> None:
        """Fuse bias-corrected IMU yaw rate (angular_velocity.z)."""
        z = np.array([float(omega_meas)], dtype=float)
        self._kalman_update(self.H_imu, z, self.R_imu)


class LocalizationNode(Node):
    """Reads /joint_states + /imu/data, publishes /odom, /state_estimate, and TF."""

    def __init__(self):
        super().__init__('localization_node')

        # 1. Load localization parameters from SSOT config/localization.yaml (no defaults).
        config_dir_param = str(self._require_param('config_dir', Parameter.Type.STRING))
        joint_states_topic = str(self._require_param('joint_states_topic', Parameter.Type.STRING))
        imu_topic = str(self._require_param('imu_topic', Parameter.Type.STRING))
        odom_topic = str(self._require_param('odom_topic', Parameter.Type.STRING))
        state_topic = str(self._require_param('state_estimate_topic', Parameter.Type.STRING))
        self.odom_frame = str(self._require_param('odom_frame', Parameter.Type.STRING))
        self.base_frame = str(self._require_param('base_frame', Parameter.Type.STRING))
        self.publish_tf = bool(self._require_param('publish_tf', Parameter.Type.BOOL))
        self.imu_bias_samples = int(self._require_param('imu_bias_samples', Parameter.Type.INTEGER))

        p0_diag = list(self._require_param('p0_diag', Parameter.Type.DOUBLE_ARRAY))
        q_diag = list(self._require_param('q_diag', Parameter.Type.DOUBLE_ARRAY))
        r_odom_v = float(self._require_param('r_odom_v', Parameter.Type.DOUBLE))
        r_odom_omega = float(self._require_param('r_odom_omega', Parameter.Type.DOUBLE))
        r_imu_omega = float(self._require_param('r_imu_omega', Parameter.Type.DOUBLE))

        # 2. Load physical robot geometry & wheel joint names from SSOT YAML files.
        cfg_dir = resolve_config_dir(config_dir_param)
        with open(os.path.join(cfg_dir, 'robot_params.yaml'), 'r', encoding='utf-8') as f:
            amr_cfg = yaml.safe_load(f)['amr']
        with open(os.path.join(cfg_dir, 'sensor_params.yaml'), 'r', encoding='utf-8') as f:
            enc_cfg = yaml.safe_load(f)['sensors']['wheel_encoders']

        self.wheel_radius = float(amr_cfg['wheel_radius'])
        self.wheelbase = float(amr_cfg['wheelbase'])
        self.v_max = float(amr_cfg['v_max'])
        self.omega_max = float(amr_cfg['omega_max'])
        self.max_odom_v = abs(self.v_max) * 2.5
        self.max_odom_omega = abs(self.omega_max) * 3.0
        self.left_joint = str(enc_cfg['joint_names'][0])
        self.right_joint = str(enc_cfg['joint_names'][1])
        self._dropped_odom_spikes = 0

        # 3. Initialize 2D EKF and raw wheel-odometry state.
        self.ekf = Ekf2D(p0_diag, q_diag, r_odom_v, r_odom_omega, r_imu_omega)
        self._last_ekf_time_s: Optional[float] = None

        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_theta = 0.0
        self._prev_left_rad: Optional[float] = None
        self._prev_right_rad: Optional[float] = None
        self._prev_joint_time_s: Optional[float] = None

        # Startup stationary gyro-Z bias calibration state.
        self._gyro_bias_buf = []
        self._gyro_z_bias = 0.0
        self._gyro_calibrated = (self.imu_bias_samples <= 0)

        # 4. ROS 2 pubs, subs, and TF broadcaster.
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 20)
        self.state_pub = self.create_publisher(Odometry, state_topic, 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(JointState, joint_states_topic, self.on_joints, 20)
        self.create_subscription(Imu, imu_topic, self.on_imu, 20)

        self.get_logger().info(
            f'localization_node started (wheel_radius={self.wheel_radius}m, '
            f'wheelbase={self.wheelbase}m, joints=[{self.left_joint}, {self.right_joint}], '
            f'imu_bias_samples={self.imu_bias_samples})'
        )

    def _require_param(self, name: str, param_type: Parameter.Type):
        """Declare a mandatory ROS parameter with no default; fail fast if missing."""
        param = self.declare_parameter(name, param_type)
        if param.type_ == Parameter.Type.NOT_SET:
            raise RuntimeError(
                f"Missing required parameter '{name}'. "
                "Load SSOT config via: --ros-args --params-file <repo>/config/localization.yaml"
            )
        return param.value

    def _stamp_to_sec(self, stamp) -> float:
        t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        return t

    def _ekf_predict_to(self, now_s: float) -> None:
        if self._last_ekf_time_s is None:
            self._last_ekf_time_s = now_s
            return
        dt = now_s - self._last_ekf_time_s
        self._last_ekf_time_s = now_s
        if 0.0 < dt < 1.0:
            self.ekf.predict(dt)

    def _make_odom_msg(self, stamp, x, y, theta, v, omega, P: Optional[np.ndarray] = None) -> Odometry:
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame

        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(theta)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.twist.twist.linear.x = float(v)
        msg.twist.twist.angular.z = float(omega)

        if P is not None:
            # Fill 6x6 pose covariance (x, y, yaw) and twist covariance (vx, wz).
            pose_cov = [0.0] * 36
            pose_cov[0] = float(P[0, 0])    # x
            pose_cov[7] = float(P[1, 1])    # y
            pose_cov[35] = float(P[2, 2])   # yaw
            msg.pose.covariance = pose_cov

            twist_cov = [0.0] * 36
            twist_cov[0] = float(P[3, 3])   # vx
            twist_cov[35] = float(P[4, 4])  # wz
            msg.twist.covariance = twist_cov

        return msg

    def _publish_state_and_tf(self, stamp) -> None:
        x, y, theta, v, omega = self.ekf.x
        state_msg = self._make_odom_msg(stamp, x, y, theta, v, omega, self.ekf.P)
        self.state_pub.publish(state_msg)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = float(x)
            tf_msg.transform.translation.y = float(y)
            tf_msg.transform.translation.z = 0.0
            qx, qy, qz, qw = yaw_to_quaternion(theta)
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

    def on_imu(self, msg: Imu) -> None:
        gz = float(msg.angular_velocity.z)
        if not math.isfinite(gz) or abs(gz) > 20.0:
            return

        # Collect stationary samples at startup to estimate gyro-Z bias.
        if not self._gyro_calibrated:
            self._gyro_bias_buf.append(gz)
            if len(self._gyro_bias_buf) >= self.imu_bias_samples:
                self._gyro_z_bias = float(np.mean(self._gyro_bias_buf))
                self._gyro_calibrated = True
                self.get_logger().info(
                    f'IMU gyro-Z bias calibrated: {self._gyro_z_bias:+.6f} rad/s '
                    f'({self.imu_bias_samples} samples)'
                )
            return

        now_s = self._stamp_to_sec(msg.header.stamp)
        self._ekf_predict_to(now_s)
        self.ekf.update_imu_omega(gz - self._gyro_z_bias)
        self._publish_state_and_tf(msg.header.stamp)

    def on_joints(self, msg: JointState) -> None:
        if self.left_joint not in msg.name or self.right_joint not in msg.name:
            return

        idx_l = msg.name.index(self.left_joint)
        idx_r = msg.name.index(self.right_joint)
        if idx_l >= len(msg.position) or idx_r >= len(msg.position):
            return

        left_rad = float(msg.position[idx_l])
        right_rad = float(msg.position[idx_r])
        now_s = self._stamp_to_sec(msg.header.stamp)

        if self._prev_left_rad is None or self._prev_joint_time_s is None:
            self._prev_left_rad = left_rad
            self._prev_right_rad = right_rad
            self._prev_joint_time_s = now_s
            self._last_ekf_time_s = now_s
            return

        dt = now_s - self._prev_joint_time_s
        # Wait at least 15 ms between velocity updates so queued UART burst stamps
        # (2-8 ms apart) do not inflate v_odom = d_center / dt.
        if dt < 0.015 or dt >= 1.0:
            if dt >= 1.0 or dt < 0.0:
                self._prev_left_rad = left_rad
                self._prev_right_rad = right_rad
                self._prev_joint_time_s = now_s
            return

        # Differential-drive kinematics from wheel rotation increments.
        d_left = (left_rad - self._prev_left_rad) * self.wheel_radius
        d_right = (right_rad - self._prev_right_rad) * self.wheel_radius
        d_center = 0.5 * (d_left + d_right)
        d_theta = (d_right - d_left) / self.wheelbase

        v_odom = d_center / dt
        omega_odom = d_theta / dt

        # Reject physically impossible encoder spikes (e.g. corrupted UART frame) before updating state.
        if (
            not math.isfinite(v_odom)
            or not math.isfinite(omega_odom)
            or abs(v_odom) > self.max_odom_v
            or abs(omega_odom) > self.max_odom_omega
        ):
            self._dropped_odom_spikes += 1
            if self._dropped_odom_spikes <= 5 or self._dropped_odom_spikes % 50 == 0:
                self.get_logger().warn(
                    f'Dropped odometry outlier #{self._dropped_odom_spikes}: '
                    f'v={v_odom:.2f} m/s, w={omega_odom:.2f} rad/s (dt={dt:.4f}s)'
                )
            return

        self._prev_left_rad = left_rad
        self._prev_right_rad = right_rad
        self._prev_joint_time_s = now_s

        # Midpoint integration for raw wheel odometry (/odom).
        mid_theta = self._odom_theta + 0.5 * d_theta
        self._odom_x += d_center * math.cos(mid_theta)
        self._odom_y += d_center * math.sin(mid_theta)
        self._odom_theta = wrap_angle(self._odom_theta + d_theta)

        odom_msg = self._make_odom_msg(
            msg.header.stamp,
            self._odom_x,
            self._odom_y,
            self._odom_theta,
            v_odom,
            omega_odom,
        )
        self.odom_pub.publish(odom_msg)

        # EKF predict + wheel-odometry update -> /state_estimate + TF.
        self._ekf_predict_to(now_s)
        self.ekf.update_odom(v_odom, omega_odom)
        self._publish_state_and_tf(msg.header.stamp)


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
