"""Run logger node: records telemetry CSV + camera & lane_debug videos for every hardware run."""

import csv
from datetime import datetime
import math
import os
import time
from typing import Optional

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Range

from amr_interfaces.msg import LaneDetection, MissionState, ObstacleArray
from amr_control import mission_states as ms


def _default_runs_dir() -> str:
    here = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        if os.path.isdir(os.path.join(here, 'config')):
            return os.path.join(here, 'data', 'runs')
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    return os.path.expanduser('~/dr-drive/data/runs')


def _yaw_from_q(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RunLoggerNode(Node):
    """Subscribes to all key run topics and saves telemetry + video to a timestamped folder."""

    def __init__(self):
        super().__init__('run_logger')
        base_dir = str(self.declare_parameter('out_dir', _default_runs_dir()).value)
        fps = float(self.declare_parameter('video_fps', 15.0).value)
        self._fps = fps if fps > 0.0 else 15.0

        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.run_dir = os.path.join(base_dir, f'run_{stamp}')
        os.makedirs(self.run_dir, exist_ok=True)

        self._csv_path = os.path.join(self.run_dir, 'telemetry.csv')
        self._csv_file = open(self._csv_path, 'w', newline='', encoding='utf-8')
        self._writer = csv.writer(self._csv_file)
        self._writer.writerow([
            't_s', 'mission_state', 'mission_name',
            'cmd_v', 'cmd_w',
            'lane_lat', 'lane_hdg', 'lane_conf', 'lane_age_s',
            'est_x', 'est_y', 'est_yaw', 'est_v',
            'raw_range', 'obs_range', 'obs_conf',
        ])

        self._t0 = time.monotonic()
        self._bridge = CvBridge()
        self._cam_writer: Optional[cv2.VideoWriter] = None
        self._dbg_writer: Optional[cv2.VideoWriter] = None

        self._mission_state = ms.IDLE
        self._mission_name = ms.NAMES[ms.IDLE]
        self._cmd_v = ''
        self._cmd_w = ''
        self._lane_lat = ''
        self._lane_hdg = ''
        self._lane_conf = ''
        self._lane_t: Optional[float] = None
        self._est_x = ''
        self._est_y = ''
        self._est_yaw = ''
        self._est_v = ''
        self._raw_range = ''
        self._obs_range = ''
        self._obs_conf = ''
        self._row_count = 0

        self.create_subscription(MissionState, '/mission/state', self._on_mission, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(LaneDetection, '/perception/lane', self._on_lane, 10)
        self.create_subscription(Odometry, '/state_estimate', self._on_est, 20)
        self.create_subscription(Range, '/range', self._on_range, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self._on_obs, 10)
        self.create_subscription(Image, '/camera/image_raw', self._on_cam, 2)
        self.create_subscription(Image, '/lane_debug_image', self._on_dbg, 2)

        self.create_timer(0.1, self._log_row)
        self.get_logger().info(f'run_logger saving run data to {self.run_dir}')

    def _on_mission(self, msg: MissionState) -> None:
        self._mission_state = int(msg.state)
        self._mission_name = msg.description or ms.NAMES.get(self._mission_state, str(msg.state))

    def _on_cmd(self, msg: Twist) -> None:
        self._cmd_v = f'{msg.linear.x:.4f}'
        self._cmd_w = f'{msg.angular.z:.4f}'

    def _on_lane(self, msg: LaneDetection) -> None:
        self._lane_lat = f'{msg.lateral_offset:.4f}'
        self._lane_hdg = f'{msg.heading_error:.4f}'
        self._lane_conf = f'{msg.confidence:.2f}'
        self._lane_t = time.monotonic()

    def _on_est(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self._est_x = f'{p.x:.4f}'
        self._est_y = f'{p.y:.4f}'
        self._est_yaw = f'{_yaw_from_q(msg.pose.pose.orientation):.4f}'
        self._est_v = f'{msg.twist.twist.linear.x:.4f}'

    def _on_range(self, msg: Range) -> None:
        self._raw_range = f'{msg.range:.4f}' if math.isfinite(msg.range) else 'inf'

    def _on_obs(self, msg: ObstacleArray) -> None:
        if msg.obstacles:
            nearest = min(msg.obstacles, key=lambda o: o.range)
            self._obs_range = f'{nearest.range:.4f}'
            self._obs_conf = f'{nearest.confidence:.2f}'
        else:
            self._obs_range = ''
            self._obs_conf = ''

    def _write_video(self, msg: Image, filename: str, attr: str) -> None:
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        writer = getattr(self, attr)
        if writer is None:
            fh, fw = frame.shape[:2]
            path = os.path.join(self.run_dir, filename)
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            writer = cv2.VideoWriter(path, fourcc, self._fps, (fw, fh))
            if not writer.isOpened():
                writer.release()
                return
            setattr(self, attr, writer)
        writer.write(frame)

    def _on_cam(self, msg: Image) -> None:
        self._write_video(msg, 'camera.mp4', '_cam_writer')

    def _on_dbg(self, msg: Image) -> None:
        self._write_video(msg, 'lane_debug.mp4', '_dbg_writer')

    def _log_row(self) -> None:
        now = time.monotonic()
        lane_age = f'{now - self._lane_t:.3f}' if self._lane_t is not None else ''
        self._writer.writerow([
            f'{now - self._t0:.3f}',
            self._mission_state,
            self._mission_name,
            self._cmd_v,
            self._cmd_w,
            self._lane_lat,
            self._lane_hdg,
            self._lane_conf,
            lane_age,
            self._est_x,
            self._est_y,
            self._est_yaw,
            self._est_v,
            self._raw_range,
            self._obs_range,
            self._obs_conf,
        ])
        self._row_count += 1
        if self._row_count % 10 == 0:
            self._csv_file.flush()

    def close(self) -> None:
        for attr in ('_cam_writer', '_dbg_writer'):
            w = getattr(self, attr)
            if w is not None:
                try:
                    w.release()
                except Exception:
                    pass
                setattr(self, attr, None)
        try:
            self._csv_file.flush()
            self._csv_file.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = RunLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
