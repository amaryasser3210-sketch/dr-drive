#!/usr/bin/env python3
"""Independent (ROS-free) USB camera tester using SSOT config/sensor_params.yaml.

Works headlessly over SSH on Raspberry Pi 4 (only requires python3-opencv & python3-yaml).

Examples:
  python3 scripts/test_camera.py
  python3 scripts/test_camera.py --list
  python3 scripts/test_camera.py --count 30 --save /tmp/cam_snapshot.jpg
  python3 scripts/test_camera.py --device /dev/video0 --show
"""

import argparse
import glob
import os
import sys
import time
from typing import Any, Dict, Optional, Union

import cv2
import yaml


def _resolve_config_path(config_dir: Optional[str] = None) -> str:
    if config_dir:
        path = os.path.join(os.path.abspath(config_dir), 'sensor_params.yaml')
        if not os.path.isfile(path):
            raise FileNotFoundError(f"Missing sensor_params.yaml at '{path}'")
        return path

    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(6):
        candidate = os.path.join(current, 'config', 'sensor_params.yaml')
        if os.path.isfile(candidate):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent

    raise FileNotFoundError('Could not locate config/sensor_params.yaml from script directory')


def _load_camera_cfg(config_dir: Optional[str] = None) -> Dict[str, Any]:
    path = _resolve_config_path(config_dir)
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or 'sensors' not in data or 'camera' not in data['sensors']:
        raise KeyError(f"Missing sensors.camera in '{path}'")
    return data['sensors']['camera']


def _list_video_devices() -> None:
    print('=== /dev/v4l/by-id ===')
    by_id = sorted(glob.glob('/dev/v4l/by-id/*'))
    if by_id:
        for p in by_id:
            print(f'  {p} -> {os.path.realpath(p)}')
    else:
        print('  (none)')

    print('=== /dev/video* ===')
    vids = sorted(glob.glob('/dev/video*'))
    if vids:
        for p in vids:
            print(f'  {p}')
    else:
        print('  (none)')


def _parse_device(raw: Any) -> Union[int, str]:
    if isinstance(raw, int):
        return raw
    s = str(raw).strip()
    return int(s) if s.isdigit() else s


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description='Independent (ROS-free) USB camera tester using config/sensor_params.yaml.'
    )
    parser.add_argument('--config-dir', default=None, help='Override path to SSOT config/ dir.')
    parser.add_argument('--device', default=None, help='Override camera device (e.g. /dev/video0 or 0).')
    parser.add_argument('--width', type=int, default=None, help='Override capture width.')
    parser.add_argument('--height', type=int, default=None, help='Override capture height.')
    parser.add_argument('--fps', type=float, default=None, help='Override target FPS.')
    parser.add_argument(
        '--count',
        type=int,
        default=30,
        help='Number of frames to capture before printing summary (default: 30; 0 = until Ctrl+C).',
    )
    parser.add_argument(
        '--save',
        default=None,
        help='Save the last captured frame as an image (e.g. /tmp/cam_test.jpg).',
    )
    parser.add_argument(
        '--show',
        action='store_true',
        help='Display live preview window via cv2.imshow (requires GUI/X11; press q to quit).',
    )
    parser.add_argument(
        '--list',
        action='store_true',
        help='List detected /dev/v4l/by-id and /dev/video* devices and exit.',
    )
    args = parser.parse_args(argv)

    if args.list:
        _list_video_devices()
        return 0

    cfg = _load_camera_cfg(args.config_dir)
    device = _parse_device(args.device if args.device is not None else cfg['device'])
    res = cfg['resolution']
    width = int(args.width if args.width is not None else res[0])
    height = int(args.height if args.height is not None else res[1])
    fps = float(args.fps if args.fps is not None else cfg['fps'])
    pixel_format = str(cfg.get('pixel_format', 'bgr8'))

    print(
        f'[camera_test] device={device} target={width}x{height}@{fps:.1f}fps '
        f'pixel_format={pixel_format}',
        flush=True,
    )

    cap = cv2.VideoCapture(device)
    if not cap.isOpened():
        print(f'ERROR: Could not open camera device: {device}', file=sys.stderr)
        _list_video_devices()
        return 1

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = float(cap.get(cv2.CAP_PROP_FPS))
    print(
        f'[camera_test] opened: actual={actual_w}x{actual_h} reported_fps={actual_fps:.1f}',
        flush=True,
    )

    ok_frames = 0
    failed_frames = 0
    last_frame = None
    t_start = time.monotonic()

    try:
        while args.count == 0 or ok_frames < args.count:
            ok, frame = cap.read()
            if not ok or frame is None:
                failed_frames += 1
                if failed_frames >= 10:
                    print('ERROR: 10 consecutive frame reads failed.', file=sys.stderr)
                    return 2
                continue

            ok_frames += 1
            last_frame = frame
            if ok_frames == 1 or ok_frames % 10 == 0 or ok_frames == args.count:
                mean_luma = float(frame.mean())
                h, w = frame.shape[:2]
                elapsed = max(time.monotonic() - t_start, 1e-6)
                print(
                    f'  frame #{ok_frames:04d} | shape={w}x{h} | mean_brightness={mean_luma:5.1f} '
                    f'| measured_fps={ok_frames / elapsed:5.1f}',
                    flush=True,
                )

            if args.show:
                cv2.imshow('AMR Camera Test (press q to quit)', frame)
                if (cv2.waitKey(1) & 0xFF) == ord('q'):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        if args.show:
            cv2.destroyAllWindows()

    elapsed = max(time.monotonic() - t_start, 1e-6)
    measured_fps = ok_frames / elapsed
    print(
        f'[camera_test summary] ok={ok_frames} failed={failed_frames} '
        f'elapsed={elapsed:.2f}s measured_fps={measured_fps:.1f}',
        flush=True,
    )

    if args.save and last_frame is not None:
        if cv2.imwrite(args.save, last_frame):
            print(f'[camera_test] saved snapshot to {args.save}', flush=True)
        else:
            print(f'WARNING: failed to save snapshot to {args.save}', file=sys.stderr)

    return 0 if ok_frames > 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
