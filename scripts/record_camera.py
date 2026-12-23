#!/usr/bin/env python3
"""Camera video recorder for AMR-LNS (stores videos in ../records beside dr-drive).

Supports two capture modes:
  1. Direct V4L2/OpenCV (--source v4l2, default): reads directly from the camera
     defined in config/sensor_params.yaml (works without ROS 2 running).
  2. ROS 2 topic (--source ros, or automatically when --topic is passed):
     subscribes to /camera/image_raw or /lane_debug_image while hardware.launch.py
     is running.

Examples (on Raspberry Pi):
  python3 ~/dr-drive/scripts/record_camera.py
  python3 ~/dr-drive/scripts/record_camera.py --duration 30 --name track_run1
  python3 ~/dr-drive/scripts/record_camera.py --topic /lane_debug_image --name lane_dbg
"""

import argparse
from datetime import datetime
import os
import signal
import sys
import time
from typing import Any, Dict, Optional, Tuple, Union

import cv2
import yaml


def _find_repo_root() -> str:
    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(6):
        if os.path.isfile(os.path.join(current, 'config', 'sensor_params.yaml')):
            return current
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    return os.path.dirname(os.path.dirname(os.path.realpath(__file__)))


def _load_camera_cfg(repo_root: str, config_dir: Optional[str] = None) -> Dict[str, Any]:
    cfg_dir = os.path.abspath(config_dir) if config_dir else os.path.join(repo_root, 'config')
    path = os.path.join(cfg_dir, 'sensor_params.yaml')
    if not os.path.isfile(path):
        raise FileNotFoundError(f"Missing sensor_params.yaml at '{path}'")
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return data['sensors']['camera']


def _parse_device(raw: Any) -> Union[int, str]:
    if isinstance(raw, int):
        return raw
    s = str(raw).strip()
    return int(s) if s.isdigit() else s


def _open_writer(
    out_dir: str, prefix: str, width: int, height: int, fps: float
) -> Tuple[cv2.VideoWriter, str]:
    os.makedirs(out_dir, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')

    for ext, fourcc_str in (('.mp4', 'mp4v'), ('.avi', 'MJPG')):
        out_path = os.path.join(out_dir, f'{prefix}_{stamp}{ext}')
        fourcc = cv2.VideoWriter_fourcc(*fourcc_str)
        writer = cv2.VideoWriter(out_path, fourcc, fps, (width, height))
        if writer.isOpened():
            return writer, out_path
        writer.release()

    raise RuntimeError(f'Failed to initialize OpenCV VideoWriter in {out_dir} ({width}x{height}@{fps}fps)')


def _record_v4l2(
    device: Union[int, str],
    width: int,
    height: int,
    fps: float,
    out_dir: str,
    prefix: str,
    duration_s: float,
) -> int:
    stop_flag = {'stop': False}

    def _handle_sig(_signum, _frame):
        stop_flag['stop'] = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    cap = cv2.VideoCapture(device)
    if not cap.isOpened():
        print(
            f'ERROR: Could not open camera device {device}. '
            'If hardware.launch.py is running, use --topic /camera/image_raw instead.',
            file=sys.stderr,
        )
        return 1

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    writer: Optional[cv2.VideoWriter] = None
    out_path = ''
    frames = 0
    failed = 0
    t_start = time.monotonic()

    try:
        while not stop_flag['stop']:
            if duration_s > 0.0 and (time.monotonic() - t_start) >= duration_s:
                break

            ok, frame = cap.read()
            if not ok or frame is None:
                failed += 1
                if failed >= 15:
                    print('ERROR: 15 consecutive camera reads failed.', file=sys.stderr)
                    return 2
                continue
            failed = 0

            if writer is None:
                fh, fw = frame.shape[:2]
                writer, out_path = _open_writer(out_dir, prefix, fw, fh, fps)
                print(
                    f'[record_camera] Recording (v4l2) -> {out_path} ({fw}x{fh} @ {fps:.1f} fps) '
                    '— press Ctrl+C to stop.',
                    flush=True,
                )

            writer.write(frame)
            frames += 1
            if frames == 1 or frames % 30 == 0:
                elapsed = max(time.monotonic() - t_start, 1e-6)
                print(
                    f'  recorded {frames:5d} frames | elapsed={elapsed:5.1f}s | '
                    f'avg_fps={frames / elapsed:4.1f}',
                    flush=True,
                )
    finally:
        cap.release()
        if writer is not None:
            writer.release()

    elapsed = max(time.monotonic() - t_start, 1e-6)
    size_kb = (os.path.getsize(out_path) / 1024.0) if (out_path and os.path.isfile(out_path)) else 0.0
    print(
        f'[record_camera] Saved {out_path} ({frames} frames, {elapsed:.2f}s, '
        f'{frames / elapsed:.1f} fps, {size_kb:.1f} KB)',
        flush=True,
    )
    return 0 if frames > 0 else 1


def _record_ros(
    topic: str,
    fps: float,
    out_dir: str,
    prefix: str,
    duration_s: float,
) -> int:
    try:
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from sensor_msgs.msg import Image
    except ImportError as exc:
        print(
            'ERROR: ROS 2 mode requires rclpy and cv_bridge (source /opt/ros/humble/setup.bash).',
            file=sys.stderr,
        )
        raise SystemExit(1) from exc

    stop_flag = {'stop': False}

    def _handle_sig(_signum, _frame):
        stop_flag['stop'] = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    rclpy.init()
    node = Node('record_camera')
    bridge = CvBridge()
    state: Dict[str, Any] = {
        'writer': None,
        'out_path': '',
        'frames': 0,
        't_start': None,
    }

    def _on_image(msg: Image) -> None:
        if stop_flag['stop']:
            return
        try:
            frame = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        if state['writer'] is None:
            fh, fw = frame.shape[:2]
            writer, out_path = _open_writer(out_dir, prefix, fw, fh, fps)
            state['writer'] = writer
            state['out_path'] = out_path
            state['t_start'] = time.monotonic()
            print(
                f'[record_camera] Recording (ros {topic}) -> {out_path} ({fw}x{fh} @ {fps:.1f} fps) '
                '— press Ctrl+C to stop.',
                flush=True,
            )
        state['writer'].write(frame)
        state['frames'] += 1
        if state['frames'] == 1 or state['frames'] % 30 == 0:
            elapsed = max(time.monotonic() - state['t_start'], 1e-6)
            print(
                f"  recorded {state['frames']:5d} frames | elapsed={elapsed:5.1f}s | "
                f"avg_fps={state['frames'] / elapsed:4.1f}",
                flush=True,
            )

    node.create_subscription(Image, topic, _on_image, 5)
    print(f'[record_camera] Waiting for frames on ROS 2 topic {topic}...', flush=True)

    wait_start = time.monotonic()
    try:
        while rclpy.ok() and not stop_flag['stop']:
            rclpy.spin_once(node, timeout_sec=0.05)
            if duration_s > 0.0:
                ref_t = state['t_start'] if state['t_start'] is not None else wait_start
                if (time.monotonic() - ref_t) >= duration_s:
                    break
    finally:
        if state['writer'] is not None:
            state['writer'].release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    out_path = state['out_path']
    frames = state['frames']
    elapsed = max(time.monotonic() - (state['t_start'] or wait_start), 1e-6)
    size_kb = (os.path.getsize(out_path) / 1024.0) if (out_path and os.path.isfile(out_path)) else 0.0
    if out_path:
        print(
            f'[record_camera] Saved {out_path} ({frames} frames, {elapsed:.2f}s, '
            f'{frames / elapsed:.1f} fps, {size_kb:.1f} KB)',
            flush=True,
        )
    else:
        print('ERROR: No frames received before stopping.', file=sys.stderr)
    return 0 if frames > 0 else 1


def main(argv=None) -> int:
    repo_root = _find_repo_root()
    default_out_dir = os.path.abspath(os.path.join(repo_root, '..', 'records'))

    parser = argparse.ArgumentParser(
        description='Record camera video into ../records beside dr-drive.'
    )
    parser.add_argument(
        '--source',
        choices=('v4l2', 'ros'),
        default=None,
        help='Capture backend: v4l2 (direct camera, default) or ros (ROS 2 Image topic).',
    )
    parser.add_argument(
        '--topic',
        default=None,
        help='ROS 2 Image topic to record (e.g. /camera/image_raw or /lane_debug_image). Implies --source ros.',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=0.0,
        help='Recording duration in seconds (0 = record until Ctrl+C).',
    )
    parser.add_argument(
        '--name',
        default='cam',
        help='Output filename prefix (default: cam -> cam_YYYYMMDD_HHMMSS.mp4).',
    )
    parser.add_argument(
        '--out-dir',
        default=default_out_dir,
        help=f'Directory to save videos (default: {default_out_dir}).',
    )
    parser.add_argument(
        '--device',
        default=None,
        help='Override V4L2 camera device from config/sensor_params.yaml.',
    )
    parser.add_argument(
        '--fps',
        type=float,
        default=None,
        help='Override target FPS from config/sensor_params.yaml.',
    )
    parser.add_argument(
        '--config-dir',
        default=None,
        help='Override SSOT config/ directory.',
    )
    args = parser.parse_args(argv)

    cfg = _load_camera_cfg(repo_root, args.config_dir)
    fps = float(args.fps if args.fps is not None else cfg['fps'])
    source = args.source or ('ros' if args.topic else 'v4l2')

    if source == 'ros':
        topic = args.topic or str(cfg.get('topic_image', '/camera/image_raw'))
        return _record_ros(topic, fps, args.out_dir, args.name, args.duration)

    device = _parse_device(args.device if args.device is not None else cfg['device'])
    width = int(cfg['resolution'][0])
    height = int(cfg['resolution'][1])
    return _record_v4l2(device, width, height, fps, args.out_dir, args.name, args.duration)


if __name__ == '__main__':
    raise SystemExit(main())
