"""USB camera driver node (Logitech C270HD on Raspberry Pi 4 via OpenCV)."""

import math
import threading
import time
from typing import Optional, Union

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from .config_loader import load_sensor_params, require_key


class CameraDriverNode(Node):
    """Captures frames from a USB camera and publishes Image + CameraInfo."""

    def __init__(self):
        super().__init__('camera_driver')

        self.declare_parameter('config_dir', '')
        config_dir = str(self.get_parameter('config_dir').value) or None

        sensors_cfg = load_sensor_params(config_dir)
        cfg = require_key(sensors_cfg, 'camera', 'sensor_params.yaml:sensors')

        raw_device = require_key(cfg, 'device', 'sensors.camera')
        self.device: Union[int, str] = (
            int(raw_device) if isinstance(raw_device, int) else str(raw_device)
        )
        resolution = require_key(cfg, 'resolution', 'sensors.camera')
        if not isinstance(resolution, list) or len(resolution) != 2:
            raise ValueError("sensors.camera.resolution must be a [width, height] list")
        self.width = int(resolution[0])
        self.height = int(resolution[1])
        self.fps = float(require_key(cfg, 'fps', 'sensors.camera'))
        self.pixel_format = str(require_key(cfg, 'pixel_format', 'sensors.camera'))
        if self.pixel_format not in ('bgr8', 'rgb8'):
            raise ValueError(
                f"Unsupported sensors.camera.pixel_format '{self.pixel_format}' (expected bgr8 | rgb8)"
            )
        self.horizontal_fov_deg = float(
            require_key(cfg, 'horizontal_fov_deg', 'sensors.camera')
        )
        self.frame_id = str(require_key(cfg, 'frame_id', 'sensors.camera'))
        self.reconnect_interval_s = float(
            require_key(cfg, 'reconnect_interval_s', 'sensors.camera')
        )

        topic_image = str(require_key(cfg, 'topic_image', 'sensors.camera'))
        topic_info = str(require_key(cfg, 'topic_info', 'sensors.camera'))

        self.image_pub = self.create_publisher(Image, topic_image, 1)
        self.info_pub = self.create_publisher(CameraInfo, topic_info, 1)
        self.bridge = CvBridge()

        self._cap: Optional[cv2.VideoCapture] = None
        self._last_open_attempt = 0.0
        self._logged_props = False
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._stop_event = threading.Event()
        self._grab_thread: Optional[threading.Thread] = None

        self._open_camera()

        period_s = 1.0 / self.fps if self.fps > 0.0 else 1.0 / 30.0
        self._timer = self.create_timer(period_s, self._capture_and_publish)

        self.get_logger().info(
            f'camera_driver started (device={self.device}, target={self.width}x{self.height}@{self.fps:.1f}fps, '
            f'image={topic_image}, info={topic_info}, frame_id={self.frame_id})'
        )

    def _open_camera(self) -> bool:
        now = time.monotonic()
        if self._last_open_attempt > 0.0 and (now - self._last_open_attempt) < self.reconnect_interval_s:
            return False
        self._last_open_attempt = now

        self._release_camera()
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(self.device)
        if not cap.isOpened():
            cap.release()
            self.get_logger().warn(
                f'Could not open camera {self.device}; retrying in {self.reconnect_interval_s:.1f}s'
            )
            return False

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self._cap = cap
        self._stop_event.clear()
        self._grab_thread = threading.Thread(target=self._grab_loop, daemon=True)
        self._grab_thread.start()
        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = float(cap.get(cv2.CAP_PROP_FPS))
        if not self._logged_props:
            self.get_logger().info(
                f'Camera opened on {self.device}: actual {actual_w}x{actual_h} @ {actual_fps:.1f} fps'
            )
            self._logged_props = True
        return True

    def _grab_loop(self) -> None:
        """Continuously drain the V4L2 buffer so the latest frame has zero queue lag."""
        while not self._stop_event.is_set() and self._cap is not None and self._cap.isOpened():
            ok, frame = self._cap.read()
            if not ok or frame is None:
                self.get_logger().warn(
                    f'Camera read failed on {self.device}; releasing and reconnecting'
                )
                self._stop_event.set()
                break
            with self._frame_lock:
                self._latest_frame = frame

    def _release_camera(self) -> None:
        self._stop_event.set()
        if self._grab_thread is not None and self._grab_thread.is_alive():
            self._grab_thread.join(timeout=0.5)
        self._grab_thread = None
        with self._frame_lock:
            self._latest_frame = None
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None

    def _build_camera_info(self, stamp, width: int, height: int) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = width
        info.height = height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]

        hfov_rad = math.radians(self.horizontal_fov_deg)
        fx = (width / 2.0) / math.tan(hfov_rad / 2.0) if hfov_rad > 0.0 else float(width)
        fy = fx
        cx = width / 2.0
        cy = height / 2.0

        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def _capture_and_publish(self) -> None:
        if self._cap is None or not self._cap.isOpened() or self._stop_event.is_set():
            if not self._open_camera():
                return

        with self._frame_lock:
            frame = self._latest_frame
            self._latest_frame = None

        if frame is None:
            return

        if self.pixel_format == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        stamp = self.get_clock().now().to_msg()
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding=self.pixel_format)
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.frame_id
        self.image_pub.publish(img_msg)

        h, w = frame.shape[:2]
        self.info_pub.publish(self._build_camera_info(stamp, w, h))

    def destroy_node(self):
        self._release_camera()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
