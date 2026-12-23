#!/usr/bin/env python3
"""Lightweight ROS 2 MJPEG web viewer for headless Raspberry Pi debugging.

Serves live MJPEG streams for one or more sensor_msgs/Image topics over HTTP so
you can inspect /lane_debug_image and /camera/image_raw in any browser without
installing Qt/rqt on the Pi.

Usage (on Pi, while hardware.launch.py is running):
  source /opt/ros/humble/setup.bash
  python3 scripts/web_image_viewer.py
  # Open http://<pi-ip>:8080 in your laptop or phone browser
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
from typing import Dict, List, Optional

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


def _topic_slug(topic: str) -> str:
    return topic.strip('/').replace('/', '_') or 'image'


class ImageBufferNode(Node):
    """Subscribes to Image topics and caches the latest JPEG bytes per topic."""

    def __init__(self, topics: List[str], jpeg_quality: int):
        super().__init__('web_image_viewer')
        self._bridge = CvBridge()
        self._quality = int(max(10, min(100, jpeg_quality)))
        self._lock = threading.Lock()
        self._frames: Dict[str, bytes] = {}
        self._counts: Dict[str, int] = {}
        self._conds: Dict[str, threading.Condition] = {}
        self.slug_to_topic: Dict[str, str] = {}

        for topic in topics:
            slug = _topic_slug(topic)
            self.slug_to_topic[slug] = topic
            self._counts[slug] = 0
            self._conds[slug] = threading.Condition(self._lock)
            self.create_subscription(
                Image,
                topic,
                self._make_cb(slug),
                1,
            )
            self.get_logger().info(f'Subscribed to {topic} -> /stream/{slug}')

    def _make_cb(self, slug: str):
        def _cb(msg: Image) -> None:
            try:
                bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except Exception:
                return
            ok, buf = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self._quality])
            if not ok:
                return
            jpg = buf.tobytes()
            cond = self._conds[slug]
            with cond:
                self._frames[slug] = jpg
                self._counts[slug] += 1
                cond.notify_all()

        return _cb

    def wait_next_jpeg(self, slug: str, last_seq: int, timeout: float = 2.0):
        cond = self._conds.get(slug)
        if cond is None:
            return None, last_seq
        with cond:
            if self._counts[slug] == last_seq:
                cond.wait(timeout=timeout)
            return self._frames.get(slug), self._counts[slug]

    def latest_jpeg(self, slug: str) -> Optional[bytes]:
        with self._lock:
            return self._frames.get(slug)


def _make_handler(node: ImageBufferNode):
    class ViewerHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):  # noqa: A002
            pass  # silence per-request HTTP logs

        def do_GET(self):  # noqa: N802
            if self.path in ('/', '/index.html'):
                cards = '\n'.join(
                    f'<div class="card"><h3>{topic}</h3>'
                    f'<img src="/stream/{slug}" alt="{topic}" /></div>'
                    for slug, topic in node.slug_to_topic.items()
                )
                html = (
                    '<!doctype html><html><head><meta charset="utf-8">'
                    '<title>AMR-LNS Live Camera Viewer</title>'
                    '<style>'
                    'body{background:#111;color:#eee;font-family:sans-serif;margin:16px;}'
                    '.grid{display:flex;flex-wrap:wrap;gap:16px;}'
                    '.card{background:#1e1e1e;padding:12px;border-radius:8px;}'
                    'img{max-width:640px;width:100%;height:auto;display:block;background:#000;}'
                    'h3{margin:0 0 8px 0;font-size:14px;color:#9cf;}'
                    '</style></head><body>'
                    '<h2>AMR-LNS Live ROS 2 Image Viewer</h2>'
                    f'<div class="grid">{cards}</div></body></html>'
                ).encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(html)))
                self.end_headers()
                self.wfile.write(html)
                return

            if self.path.startswith('/stream/'):
                slug = self.path[len('/stream/') :].split('?', 1)[0]
                if slug not in node.slug_to_topic:
                    self.send_error(404, 'Unknown stream')
                    return
                self.send_response(200)
                self.send_header('Age', '0')
                self.send_header('Cache-Control', 'no-cache, private')
                self.send_header('Pragma', 'no-cache')
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                seq = 0
                try:
                    while rclpy.ok():
                        jpg, seq = node.wait_next_jpeg(slug, seq, timeout=1.0)
                        if jpg is None:
                            continue
                        self.wfile.write(b'--frame\r\n')
                        self.wfile.write(b'Content-Type: image/jpeg\r\n')
                        self.wfile.write(f'Content-Length: {len(jpg)}\r\n\r\n'.encode('ascii'))
                        self.wfile.write(jpg)
                        self.wfile.write(b'\r\n')
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    return
                return

            if self.path.startswith('/snapshot/') and self.path.endswith('.jpg'):
                slug = self.path[len('/snapshot/') : -len('.jpg')]
                jpg = node.latest_jpeg(slug)
                if jpg is None:
                    self.send_error(503, 'No frame received yet')
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
                return

            self.send_error(404, 'Not found')

    return ViewerHandler


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description='Lightweight ROS 2 MJPEG web viewer for headless Raspberry Pi.'
    )
    parser.add_argument(
        '--host',
        default='0.0.0.0',
        help='Bind address (default: 0.0.0.0).',
    )
    parser.add_argument(
        '--port',
        type=int,
        default=8080,
        help='HTTP port (default: 8080).',
    )
    parser.add_argument(
        '--quality',
        type=int,
        default=70,
        help='JPEG quality 10..100 (default: 70).',
    )
    parser.add_argument(
        '--topics',
        nargs='+',
        default=['/lane_debug_image', '/camera/image_raw'],
        help='ROS 2 Image topics to stream (default: /lane_debug_image /camera/image_raw).',
    )
    args = parser.parse_args(argv)

    rclpy.init()
    node = ImageBufferNode(args.topics, args.quality)

    server = ThreadingHTTPServer((args.host, args.port), _make_handler(node))
    server.daemon_threads = True

    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    print(
        f'[web_image_viewer] Serving {args.topics} at http://{args.host}:{args.port}/ '
        f'(JPEG quality={args.quality}) — press Ctrl+C to stop.',
        flush=True,
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        time.sleep(0.05)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
