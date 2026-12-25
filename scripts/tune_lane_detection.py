#!/usr/bin/env python3
"""Offline video replay & auto-tuner for amr_perception lane detection.

Lives strictly in scripts/ and makes ZERO changes to the main ROS 2 stack.
Mirrors ros2_ws/src/amr_perception/amr_perception/lane_logic.py math verbatim
and reads/writes SSOT parameters in config/lane_detection.yaml (preserving comments).

Examples:
  # Evaluate current config on recorded videos and export visual contact sheets
  python3 scripts/tune_lane_detection.py "../records/" --export-samples /tmp/lane_review

  # Run coarse-to-fine auto-tuning + AI review grids + annotated debug replay
  python3 scripts/tune_lane_detection.py "../records/" --auto-tune \
      --export-samples /tmp/lane_review --save-video /tmp/lane_review/tuned_debug.mp4

  # Apply winning parameters straight into config/lane_detection.yaml (comment-preserving)
  python3 scripts/tune_lane_detection.py "../records/" --auto-tune --write-config
"""

import argparse
from dataclasses import dataclass
import glob
import itertools
import json
import math
import os
import re
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml


VIDEO_EXTS = ('.mp4', '.avi', '.mov', '.mkv', '.m4v')

# Physical/geometric parameters kept fixed (SSOT hardware constants; never auto-tuned).
FIXED_KEYS = (
    'real_lane_width_meters',
    'camera_hfov_rad',
    'resize_width',
    'resize_height',
    'roi_x_start_frac',
    'roi_x_end_frac',
)

# Tunable keys updated by --auto-tune / --write-config.
TUNABLE_KEYS = (
    'black_thresh',
    'roi_y_start_frac',
    'roi_y_end_frac',
    'min_group_pixels',
    'min_line_gap_px',
    'max_line_width_ratio',
)

COARSE_GRID: Dict[str, List[Any]] = {
    'black_thresh': [50, 70, 90, 110, 130, 150],
    'roi_y_start_frac': [0.15, 0.25, 0.35, 0.45],
    'roi_y_end_frac': [0.55, 0.70, 0.85, 0.98],
    'min_group_pixels': [4, 6, 8, 12],
    'min_line_gap_px': [8, 12, 16],
    'max_line_width_ratio': [0.25, 0.35, 0.45],
}


def find_repo_root() -> str:
    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(6):
        if os.path.isfile(os.path.join(current, 'config', 'lane_detection.yaml')):
            return current
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    return os.path.dirname(os.path.dirname(os.path.realpath(__file__)))


def load_lane_params(config_path: str) -> Dict[str, Any]:
    with open(config_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or 'lane_logic_node' not in data:
        raise KeyError(f"Missing 'lane_logic_node' section in '{config_path}'")
    params = data['lane_logic_node'].get('ros__parameters')
    if not isinstance(params, dict):
        raise KeyError(f"Missing 'lane_logic_node.ros__parameters' in '{config_path}'")
    return dict(params)


def update_yaml_preserving_comments(config_path: str, updates: Dict[str, Any]) -> str:
    """Update scalar keys inside lane_logic_node.ros__parameters while keeping comments."""
    with open(config_path, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    in_lane_logic = False
    in_params = False
    applied = set()
    new_lines: List[str] = []

    for line in lines:
        stripped = line.strip()
        if re.match(r'^\S+:', line) and not line.startswith((' ', '\t', '#')):
            in_lane_logic = stripped.startswith('lane_logic_node:')
            in_params = False
        elif in_lane_logic and re.match(r'^\s+ros__parameters\s*:', line):
            in_params = True
        elif in_lane_logic and in_params:
            match = re.match(r'^(\s+)([A-Za-z_][A-Za-z0-9_]*)\s*:\s*([^#\r\n]*?)((\s+#.*)?\r?\n?)$', line)
            if match:
                indent, key, _old_val, tail = match.group(1), match.group(2), match.group(3), match.group(4)
                if key in updates:
                    val = updates[key]
                    if isinstance(val, bool):
                        val_str = 'true' if val else 'false'
                    elif isinstance(val, int):
                        val_str = str(val)
                    elif isinstance(val, float):
                        val_str = f'{val:.2f}'
                    else:
                        val_str = str(val)
                    line = f'{indent}{key}: {val_str}{tail}'
                    applied.add(key)
        new_lines.append(line)

    missing = set(updates.keys()) - applied
    if missing:
        raise KeyError(f'Could not locate keys in {config_path} to update: {sorted(missing)}')

    updated_text = ''.join(new_lines)
    # Sanity-parse before writing to disk.
    yaml.safe_load(updated_text)
    with open(config_path, 'w', encoding='utf-8') as f:
        f.write(updated_text)
    return updated_text


@dataclass
class FrameResult:
    lateral_offset: Optional[float]
    heading_error: Optional[float]
    mask_white_frac: float
    bottom_width_px: Optional[int]
    top_width_px: Optional[int]
    debug_image: Optional[np.ndarray]


def get_lane_center(
    binary_mask: np.ndarray,
    y_row: int,
    min_line_gap_px: int,
    min_group_pixels: int,
    max_line_width_ratio: float,
) -> Tuple[Optional[int], Optional[int]]:
    """Exact mirror of LaneLogicNode._get_lane_center()."""
    row = binary_mask[y_row, :]
    white_pixels = np.where(row > 0)[0]
    if len(white_pixels) == 0:
        return None, None

    gaps = np.where(np.diff(white_pixels) > min_line_gap_px)[0] + 1
    groups = [g for g in np.split(white_pixels, gaps) if len(g) > min_group_pixels]
    if len(groups) < 2:
        return None, None

    centers = [int(np.mean(g)) for g in groups]
    widths = [int(g[-1] - g[0] + 1) for g in groups]
    keep = []
    for i, (c, w) in enumerate(zip(centers, widths)):
        gaps_to_others = [abs(c - c2) for j, c2 in enumerate(centers) if j != i]
        if w <= max_line_width_ratio * min(gaps_to_others):
            keep.append(c)
    centers = keep
    if len(centers) < 2:
        return None, None

    mid_x = binary_mask.shape[1] // 2
    closest_two = sorted(centers, key=lambda c: abs(c - mid_x))[:2]
    left_x, right_x = sorted(closest_two)
    return (left_x + right_x) // 2, (right_x - left_x)


def process_frame(
    frame: np.ndarray,
    params: Dict[str, Any],
    render_debug: bool = False,
) -> FrameResult:
    """Exact mirror of LaneLogicNode._process_frame() with optional debug rendering."""
    real_lane_width = float(params['real_lane_width_meters'])
    black_thresh = int(params['black_thresh'])
    roi_y_start_frac = float(params['roi_y_start_frac'])
    roi_y_end_frac = float(params['roi_y_end_frac'])
    roi_x_start_frac = float(params['roi_x_start_frac'])
    roi_x_end_frac = float(params['roi_x_end_frac'])
    min_vertical_gap_px = int(params['min_vertical_gap_px'])
    row_step_px = int(params['row_step_px'])
    min_line_gap_px = int(params['min_line_gap_px'])
    min_group_pixels = int(params['min_group_pixels'])
    resize_width = int(params['resize_width'])
    resize_height = int(params['resize_height'])
    camera_hfov_rad = float(params['camera_hfov_rad'])
    max_line_width_ratio = float(params['max_line_width_ratio'])

    if frame.shape[1] != resize_width or frame.shape[0] != resize_height:
        img = cv2.resize(frame, (resize_width, resize_height))
    else:
        img = frame
    h_full, w_full = img.shape[:2]

    y_start = int(h_full * roi_y_start_frac)
    y_end = int(h_full * roi_y_end_frac)
    w_start = int(w_full * roi_x_start_frac)
    w_end = int(w_full * roi_x_end_frac)
    if y_end - y_start <= min_vertical_gap_px + 2 or w_end - w_start < 16:
        return FrameResult(None, None, 0.0, None, None, None)

    roi = img[y_start:y_end, w_start:w_end]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    threshold_mode = str(params.get('threshold_mode', 'global')).strip().lower()
    if threshold_mode == 'adaptive':
        block_raw = int(params.get('adaptive_block_size', 61))
        block_size = max(3, block_raw if block_raw % 2 == 1 else block_raw + 1)
        adaptive_c = int(params.get('adaptive_c', 12))
        glare_thresh = int(params.get('glare_thresh', 0))
        glare = None
        if glare_thresh > 0:
            raw_glare = (gray > glare_thresh).astype(np.uint8) * 255
            if np.any(raw_glare):
                k_glare = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31))
                glare = cv2.dilate(raw_glare, k_glare)
                bg_val = int(np.median(gray))
                gray = np.where(raw_glare > 0, bg_val, gray).astype(np.uint8)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        mask = cv2.adaptiveThreshold(
            blurred, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, block_size, adaptive_c
        )
        if glare is not None:
            mask[glare > 0] = 0
        k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
    else:
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        _, mask = cv2.threshold(blurred, black_thresh, 255, cv2.THRESH_BINARY_INV)

    min_h_frac = float(params.get('min_component_height_frac', 0.0))
    min_area = int(params.get('min_component_area_px', 0))
    if min_h_frac > 0.0 or min_area > 0:
        min_h = int(roi.shape[0] * min_h_frac)
        n_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        clean = np.zeros_like(mask)
        for label_idx in range(1, n_labels):
            if stats[label_idx, cv2.CC_STAT_HEIGHT] >= min_h and stats[label_idx, cv2.CC_STAT_AREA] >= min_area:
                clean[labels == label_idx] = 255
        mask = clean

    roi_height, roi_width = mask.shape
    mask_white_frac = float(np.count_nonzero(mask)) / float(mask.size)

    bottom_row_y = None
    bottom_lane_center_x = None
    lane_width_px = None

    for current_row_y in range(roi_height - 1, 0, -row_step_px):
        center_x, width_px = get_lane_center(
            mask, current_row_y, min_line_gap_px, min_group_pixels, max_line_width_ratio
        )
        if center_x is not None:
            bottom_row_y = current_row_y
            bottom_lane_center_x = center_x
            lane_width_px = width_px
            break

    top_row_y = None
    top_lane_center_x = None
    top_lane_width_px = None

    if bottom_row_y is not None:
        for current_row_y in range(0, bottom_row_y - min_vertical_gap_px, row_step_px):
            center_x, width_px = get_lane_center(
                mask, current_row_y, min_line_gap_px, min_group_pixels, max_line_width_ratio
            )
            if center_x is not None:
                top_row_y = current_row_y
                top_lane_center_x = center_x
                top_lane_width_px = width_px
                break

    lat_m: Optional[float] = None
    head_rad: Optional[float] = None
    detected = (
        bottom_row_y is not None
        and top_lane_center_x is not None
        and lane_width_px is not None
        and top_lane_width_px is not None
        and lane_width_px > 0
        and top_lane_width_px > 0
    )

    if detected:
        meters_per_pixel = real_lane_width / lane_width_px
        robot_center_x = roi_width // 2
        lat_m = float((bottom_lane_center_x - robot_center_x) * meters_per_pixel)

        focal_px = (roi_width / 2.0) / np.tan(camera_hfov_rad / 2.0)
        side_bottom = (bottom_lane_center_x - robot_center_x) * real_lane_width / lane_width_px
        side_top = (top_lane_center_x - robot_center_x) * real_lane_width / top_lane_width_px
        depth_bottom = focal_px * real_lane_width / lane_width_px
        depth_top = focal_px * real_lane_width / top_lane_width_px
        head_rad = float(
            np.arctan2(side_top - side_bottom, max(depth_top - depth_bottom, 1e-3))
        )

    debug_img = None
    if render_debug:
        output_image = roi.copy()
        mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        if detected:
            robot_center_x = roi_width // 2
            for canvas in (output_image, mask_bgr):
                cv2.line(canvas, (robot_center_x, roi_height), (robot_center_x, 0), (255, 0, 0), 2)
                cv2.line(
                    canvas,
                    (bottom_lane_center_x, bottom_row_y),
                    (top_lane_center_x, top_row_y),
                    (0, 255, 255),
                    3,
                )
                cv2.circle(canvas, (bottom_lane_center_x, bottom_row_y), 6, (0, 0, 255), -1)
                cv2.circle(canvas, (top_lane_center_x, top_row_y), 6, (0, 0, 255), -1)
        debug_img = np.hstack((output_image, mask_bgr))

    return FrameResult(lat_m, head_rad, mask_white_frac, lane_width_px, top_lane_width_px, debug_img)


def collect_videos(inputs: Sequence[str]) -> List[str]:
    paths: List[str] = []
    for item in inputs:
        if os.path.isdir(item):
            for entry in sorted(os.listdir(item)):
                full = os.path.join(item, entry)
                if os.path.isfile(full) and entry.lower().endswith(VIDEO_EXTS):
                    paths.append(full)
        elif os.path.isfile(item):
            paths.append(item)
        else:
            for matched in sorted(glob.glob(item)):
                if os.path.isfile(matched) and matched.lower().endswith(VIDEO_EXTS):
                    paths.append(matched)
    # Deduplicate preserving order.
    seen = set()
    unique: List[str] = []
    for p in paths:
        rp = os.path.realpath(p)
        if rp not in seen:
            seen.add(rp)
            unique.append(p)
    return unique


def load_video_frames(
    video_path: str,
    resize_width: int,
    resize_height: int,
    max_frames_per_video: int = 0,
) -> Tuple[List[np.ndarray], float]:
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open video: '{video_path}'")
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 15.0)
    if fps <= 0.0 or not math.isfinite(fps):
        fps = 15.0

    frames: List[np.ndarray] = []
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            break
        if frame.shape[1] != resize_width or frame.shape[0] != resize_height:
            frame = cv2.resize(frame, (resize_width, resize_height))
        frames.append(frame)
        if max_frames_per_video > 0 and len(frames) >= max_frames_per_video:
            break
    cap.release()
    return frames, fps


def evaluate_video_frames(
    name: str,
    frames: Sequence[np.ndarray],
    params: Dict[str, Any],
    stride: int = 1,
) -> Dict[str, Any]:
    """Score one video clip under params (supports *_no_lane* false-positive tagging)."""
    sampled = frames[:: max(1, stride)]
    n = len(sampled)
    if n == 0:
        return {
            'video': name,
            'frames': 0,
            'score': 0.0,
            'detection_rate': 0.0,
            'outlier_rate': 0.0,
            'mean_mask_white_frac': 0.0,
            'mask_penalty': 0.0,
            'lat_jitter': 0.0,
            'head_jitter': 0.0,
            'width_cv': 0.0,
            'is_no_lane': False,
        }

    is_no_lane = 'no_lane' in os.path.basename(name).lower()
    lats: List[float] = []
    heads: List[float] = []
    widths: List[int] = []
    mask_fracs: List[float] = []
    lat_diffs: List[float] = []
    head_diffs: List[float] = []
    prev_lat: Optional[float] = None
    prev_head: Optional[float] = None
    outliers = 0

    for frame in sampled:
        res = process_frame(frame, params, render_debug=False)
        mask_fracs.append(res.mask_white_frac)
        if res.lateral_offset is not None and res.heading_error is not None:
            lats.append(res.lateral_offset)
            heads.append(res.heading_error)
            if res.bottom_width_px is not None:
                widths.append(res.bottom_width_px)
            if abs(res.lateral_offset) > 0.25 or abs(res.heading_error) > 0.60:
                outliers += 1
            if prev_lat is not None and prev_head is not None:
                lat_diffs.append(abs(res.lateral_offset - prev_lat))
                head_diffs.append(abs(res.heading_error - prev_head))
            prev_lat = res.lateral_offset
            prev_head = res.heading_error
        else:
            prev_lat = None
            prev_head = None

    det_count = len(lats)
    det_rate = det_count / float(n)
    outlier_rate = (outliers / float(det_count)) if det_count > 0 else 0.0
    mean_mask = float(np.mean(mask_fracs)) if mask_fracs else 0.0

    # Mask sparsity penalty: discourage over-thresholded noisy masks or empty masks.
    if mean_mask > 0.25:
        mask_penalty = min(1.0, (mean_mask - 0.25) / 0.25)
    elif mean_mask < 0.005:
        mask_penalty = min(1.0, (0.005 - mean_mask) / 0.005)
    else:
        mask_penalty = 0.0

    lat_jitter = float(np.mean(lat_diffs)) if lat_diffs else 0.0
    head_jitter = float(np.mean(head_diffs)) if head_diffs else 0.0
    norm_jitter = min(1.0, (lat_jitter / 0.05) * 0.5 + (head_jitter / 0.15) * 0.5)

    width_cv = 0.0
    if len(widths) >= 2 and float(np.mean(widths)) > 1e-6:
        width_cv = float(np.std(widths) / np.mean(widths))
    width_penalty = min(1.0, max(0.0, width_cv - 0.10) / 0.40)

    if is_no_lane:
        # Clips tagged *_no_lane* are rewarded for 0% false positives.
        score = 1.0 - det_rate - 0.40 * mask_penalty
    else:
        score = (
            1.00 * det_rate
            - 0.50 * outlier_rate
            - 0.35 * norm_jitter
            - 0.40 * mask_penalty
            - 0.25 * width_penalty
        )

    return {
        'video': os.path.basename(name),
        'frames': n,
        'detected': det_count,
        'is_no_lane': is_no_lane,
        'score': round(float(score), 4),
        'detection_rate': round(det_rate, 4),
        'outlier_rate': round(outlier_rate, 4),
        'mean_mask_white_frac': round(mean_mask, 4),
        'mask_penalty': round(mask_penalty, 4),
        'lat_mean': round(float(np.mean(lats)), 4) if lats else None,
        'lat_std': round(float(np.std(lats)), 4) if lats else None,
        'head_mean': round(float(np.mean(heads)), 4) if heads else None,
        'head_std': round(float(np.std(heads)), 4) if heads else None,
        'lat_jitter': round(lat_jitter, 4),
        'head_jitter': round(head_jitter, 4),
        'width_cv': round(width_cv, 4),
    }


def evaluate_dataset(
    dataset: Sequence[Tuple[str, List[np.ndarray], float]],
    params: Dict[str, Any],
    stride: int = 1,
) -> Tuple[float, List[Dict[str, Any]]]:
    per_video = [evaluate_video_frames(name, frames, params, stride=stride) for name, frames, _ in dataset]
    if not per_video:
        return 0.0, []
    avg_score = float(np.mean([v['score'] for v in per_video]))
    return avg_score, per_video


def _tunable_subset(params: Dict[str, Any]) -> Dict[str, Any]:
    return {k: params[k] for k in TUNABLE_KEYS}


def _dedup_candidates(candidates: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    seen = set()
    unique: List[Dict[str, Any]] = []
    for c in candidates:
        key = tuple((k, c[k]) for k in TUNABLE_KEYS)
        if key not in seen:
            seen.add(key)
            unique.append(c)
    return unique


def _make_coarse_candidates(base_params: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Stage 1: sweep threshold + ROI aggressively, then sweep contour filters around top threshold/ROI."""
    candidates: List[Dict[str, Any]] = [dict(base_params)]
    for bt, y0, y1 in itertools.product(
        COARSE_GRID['black_thresh'],
        COARSE_GRID['roi_y_start_frac'],
        COARSE_GRID['roi_y_end_frac'],
    ):
        if y1 - y0 < 0.25:
            continue
        p = dict(base_params)
        p['black_thresh'] = int(bt)
        p['roi_y_start_frac'] = round(float(y0), 2)
        p['roi_y_end_frac'] = round(float(y1), 2)
        candidates.append(p)
    return _dedup_candidates(candidates)


def _make_filter_candidates(top_params: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    candidates: List[Dict[str, Any]] = list(top_params)
    for base in top_params:
        for mgp, mlg, mlw in itertools.product(
            COARSE_GRID['min_group_pixels'],
            COARSE_GRID['min_line_gap_px'],
            COARSE_GRID['max_line_width_ratio'],
        ):
            p = dict(base)
            p['min_group_pixels'] = int(mgp)
            p['min_line_gap_px'] = int(mlg)
            p['max_line_width_ratio'] = round(float(mlw), 2)
            candidates.append(p)
    return _dedup_candidates(candidates)


def _make_fine_candidates(top_params: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    candidates: List[Dict[str, Any]] = list(top_params)
    for base in top_params:
        bt_vals = sorted({max(10, min(240, int(base['black_thresh']) + d)) for d in (-10, -5, 0, 5, 10)})
        y0_vals = sorted({round(max(0.0, min(0.80, float(base['roi_y_start_frac']) + d)), 2) for d in (-0.05, 0.0, 0.05)})
        y1_vals = sorted({round(max(0.20, min(1.00, float(base['roi_y_end_frac']) + d)), 2) for d in (-0.05, 0.0, 0.05)})
        mgp_vals = sorted({max(2, int(base['min_group_pixels']) + d) for d in (-2, 0, 2)})
        mlg_vals = sorted({max(2, int(base['min_line_gap_px']) + d) for d in (-2, 0, 2)})
        mlw_vals = sorted({round(max(0.10, min(0.80, float(base['max_line_width_ratio']) + d)), 2) for d in (-0.05, 0.0, 0.05)})

        # Vary threshold + ROI together (with best filter settings).
        for bt, y0, y1 in itertools.product(bt_vals, y0_vals, y1_vals):
            if y1 - y0 < 0.20:
                continue
            p = dict(base)
            p['black_thresh'] = bt
            p['roi_y_start_frac'] = y0
            p['roi_y_end_frac'] = y1
            candidates.append(p)

        # Vary contour filter parameters around base threshold/ROI.
        for mgp, mlg, mlw in itertools.product(mgp_vals, mlg_vals, mlw_vals):
            p = dict(base)
            p['min_group_pixels'] = mgp
            p['min_line_gap_px'] = mlg
            p['max_line_width_ratio'] = mlw
            candidates.append(p)

    return _dedup_candidates(candidates)


def auto_tune(
    dataset: Sequence[Tuple[str, List[np.ndarray], float]],
    base_params: Dict[str, Any],
    coarse_stride: int = 4,
    fine_stride: int = 2,
    top_k: int = 5,
) -> Tuple[Dict[str, Any], List[Tuple[float, Dict[str, Any], List[Dict[str, Any]]]]]:
    t0 = time.monotonic()

    # Stage 1: coarse sweep over threshold + ROI.
    coarse_cands = _make_coarse_candidates(base_params)
    print(f'[auto-tune] Stage 1/3 (threshold + ROI): {len(coarse_cands)} candidates (stride={coarse_stride})...', flush=True)
    stage1 = []
    for cand in coarse_cands:
        score, _ = evaluate_dataset(dataset, cand, stride=coarse_stride)
        stage1.append((score, cand))
    stage1.sort(key=lambda x: x[0], reverse=True)
    top_s1 = [c for _, c in stage1[:3]]

    # Stage 2: sweep contour/box filters around top-3 Stage 1 candidates.
    filter_cands = _make_filter_candidates(top_s1)
    print(f'[auto-tune] Stage 2/3 (grouping & box filter): {len(filter_cands)} candidates (stride={coarse_stride})...', flush=True)
    stage2 = []
    for cand in filter_cands:
        score, _ = evaluate_dataset(dataset, cand, stride=coarse_stride)
        stage2.append((score, cand))
    stage2.sort(key=lambda x: x[0], reverse=True)
    top_s2 = [c for _, c in stage2[:3]]

    # Stage 3: fine refinement around top-3 Stage 2 candidates.
    fine_cands = _make_fine_candidates(top_s2)
    print(f'[auto-tune] Stage 3/3 (fine refinement): {len(fine_cands)} candidates (stride={fine_stride})...', flush=True)
    stage3 = []
    for cand in fine_cands:
        score, _ = evaluate_dataset(dataset, cand, stride=fine_stride)
        stage3.append((score, cand))
    stage3.sort(key=lambda x: x[0], reverse=True)

    # Full-frame verification (stride=1) for top candidates.
    final_pool = _dedup_candidates([c for _, c in stage3[: max(top_k * 2, 10)]])
    verified = []
    for cand in final_pool:
        score, details = evaluate_dataset(dataset, cand, stride=1)
        verified.append((score, cand, details))
    verified.sort(key=lambda x: x[0], reverse=True)

    elapsed = time.monotonic() - t0
    print(f'[auto-tune] Completed in {elapsed:.1f}s (best full-frame score={verified[0][0]:.4f})', flush=True)
    return verified[0][1], verified[:top_k]


def _annotate_debug_tile(
    debug_img: np.ndarray,
    video_name: str,
    frame_idx: int,
    res: FrameResult,
    tile_width: int = 960,
) -> np.ndarray:
    h, w = debug_img.shape[:2]
    scale = tile_width / float(w)
    tile = cv2.resize(debug_img, (tile_width, max(80, int(h * scale))))
    header_h = 28
    canvas = np.zeros((tile.shape[0] + header_h, tile_width, 3), dtype=np.uint8)
    canvas[header_h:, :] = tile

    if res.lateral_offset is not None and res.heading_error is not None:
        status = (
            f'OK lat={res.lateral_offset:+.3f}m head={math.degrees(res.heading_error):+5.1f}deg '
            f'w={res.bottom_width_px}px'
        )
        color = (80, 255, 80)
    else:
        status = 'NO LANE'
        color = (80, 80, 255)

    label = f'{video_name} #{frame_idx:04d} | {status} | mask={res.mask_white_frac * 100:.1f}%'
    cv2.putText(canvas, label, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.50, color, 1, cv2.LINE_AA)
    return canvas


def export_contact_sheet(
    dataset: Sequence[Tuple[str, List[np.ndarray], float]],
    params: Dict[str, Any],
    out_path: str,
    title: str,
    samples_per_video: int = 4,
    tile_width: int = 960,
) -> None:
    tiles: List[np.ndarray] = []
    for name, frames, _ in dataset:
        if not frames:
            continue
        k = min(samples_per_video, len(frames))
        indices = np.linspace(0, len(frames) - 1, num=k, dtype=int).tolist()
        vname = os.path.basename(name)
        for idx in indices:
            res = process_frame(frames[idx], params, render_debug=True)
            if res.debug_image is None:
                continue
            tiles.append(_annotate_debug_tile(res.debug_image, vname, idx, res, tile_width=tile_width))

    if not tiles:
        return

    # Arrange in 2 columns if > 3 tiles, else 1 column.
    cols = 2 if len(tiles) >= 4 else 1
    tile_h = max(t.shape[0] for t in tiles)
    padded_tiles = []
    for t in tiles:
        if t.shape[0] < tile_h:
            pad = np.zeros((tile_h - t.shape[0], t.shape[1], 3), dtype=np.uint8)
            t = np.vstack((t, pad))
        padded_tiles.append(t)

    while len(padded_tiles) % cols != 0:
        padded_tiles.append(np.zeros((tile_h, tile_width, 3), dtype=np.uint8))

    rows = []
    for r in range(0, len(padded_tiles), cols):
        rows.append(np.hstack(padded_tiles[r : r + cols]))
    grid = np.vstack(rows)

    banner_h = 44
    banner = np.zeros((banner_h, grid.shape[1], 3), dtype=np.uint8)
    summary = (
        f'{title} | thresh={params["black_thresh"]} '
        f'roi_y=[{params["roi_y_start_frac"]:.2f},{params["roi_y_end_frac"]:.2f}] '
        f'grp={params["min_group_pixels"]} gap={params["min_line_gap_px"]} '
        f'ratio={params["max_line_width_ratio"]:.2f}'
    )
    cv2.putText(banner, summary, (12, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 220, 120), 2, cv2.LINE_AA)
    sheet = np.vstack((banner, grid))

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    cv2.imwrite(out_path, sheet, [int(cv2.IMWRITE_JPEG_QUALITY), 90])


def save_debug_video(
    dataset: Sequence[Tuple[str, List[np.ndarray], float]],
    params: Dict[str, Any],
    out_path: str,
) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    writer: Optional[cv2.VideoWriter] = None
    fps = dataset[0][2] if dataset else 15.0
    try:
        for name, frames, _ in dataset:
            vname = os.path.basename(name)
            for idx, frame in enumerate(frames):
                res = process_frame(frame, params, render_debug=True)
                if res.debug_image is None:
                    continue
                tile = _annotate_debug_tile(res.debug_image, vname, idx, res, tile_width=960)
                if writer is None:
                    th, tw = tile.shape[:2]
                    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
                    writer = cv2.VideoWriter(out_path, fourcc, fps, (tw, th))
                writer.write(tile)
    finally:
        if writer is not None:
            writer.release()


def print_summary_table(title: str, score: float, params: Dict[str, Any], details: List[Dict[str, Any]]) -> None:
    print(f'\n=== {title} (avg_score={score:.4f}) ===')
    print(
        f'  params: thresh={params["black_thresh"]}, '
        f'roi_y=[{params["roi_y_start_frac"]:.2f}, {params["roi_y_end_frac"]:.2f}], '
        f'min_group={params["min_group_pixels"]}, '
        f'min_gap={params["min_line_gap_px"]}, '
        f'max_width_ratio={params["max_line_width_ratio"]:.2f}'
    )
    for d in details:
        tag = ' [NO_LANE]' if d['is_no_lane'] else ''
        print(
            f"  - {d['video']}{tag}: score={d['score']:.4f} det={d['detection_rate'] * 100:5.1f}% "
            f"out={d['outlier_rate'] * 100:4.1f}% mask={d['mean_mask_white_frac'] * 100:4.1f}% "
            f"jitter=({d['lat_jitter']:.3f}m,{d['head_jitter']:.3f}rad) w_cv={d['width_cv']:.2f}"
        )


def main(argv: Optional[List[str]] = None) -> int:
    repo_root = find_repo_root()
    default_cfg = os.path.join(repo_root, 'config', 'lane_detection.yaml')

    parser = argparse.ArgumentParser(
        description='Offline lane-detection video replay & auto-tuner (no ROS 2 changes).'
    )
    parser.add_argument(
        'videos',
        nargs='+',
        help='One or more video files (.mp4/.avi/...) or directories containing videos.',
    )
    parser.add_argument(
        '--config',
        default=default_cfg,
        help=f'Path to SSOT lane_detection.yaml (default: {default_cfg}).',
    )
    parser.add_argument(
        '--auto-tune',
        action='store_true',
        help='Run coarse-to-fine parameter search across all provided videos.',
    )
    parser.add_argument(
        '--sample-stride',
        type=int,
        default=4,
        help='Frame stride during coarse search (default: 4; final winner scored at stride=1).',
    )
    parser.add_argument(
        '--max-frames',
        type=int,
        default=0,
        help='Cap frames loaded per video (0 = load all frames).',
    )
    parser.add_argument(
        '--samples-per-video',
        type=int,
        default=4,
        help='Keyframes sampled per video for contact sheets (default: 4).',
    )
    parser.add_argument(
        '--export-samples',
        default=None,
        help='Directory to export baseline_grid.jpg, tuned_grid.jpg, and report.json.',
    )
    parser.add_argument(
        '--save-video',
        default=None,
        help='Optional path to save annotated debug replay video (.mp4).',
    )
    parser.add_argument(
        '--write-config',
        action='store_true',
        help='Write winning tunable parameters into config/lane_detection.yaml (preserving comments).',
    )
    args = parser.parse_args(argv)

    video_paths = collect_videos(args.videos)
    if not video_paths:
        print(f'ERROR: No video files found in: {args.videos}', file=sys.stderr)
        return 1

    base_params = load_lane_params(args.config)
    rw = int(base_params['resize_width'])
    rh = int(base_params['resize_height'])

    dataset: List[Tuple[str, List[np.ndarray], float]] = []
    for vp in video_paths:
        frames, fps = load_video_frames(vp, rw, rh, max_frames_per_video=args.max_frames)
        print(f'[load] {os.path.basename(vp)}: {len(frames)} frames @ {fps:.1f} fps', flush=True)
        if frames:
            dataset.append((vp, frames, fps))

    if not dataset:
        print('ERROR: Loaded 0 frames from input videos.', file=sys.stderr)
        return 1

    baseline_score, baseline_details = evaluate_dataset(dataset, base_params, stride=1)
    print_summary_table('BASELINE', baseline_score, base_params, baseline_details)

    best_params = dict(base_params)
    best_score = baseline_score
    best_details = baseline_details
    top_candidates: List[Dict[str, Any]] = []

    if args.auto_tune:
        coarse_stride = max(1, int(args.sample_stride))
        fine_stride = max(1, coarse_stride // 2)
        best_params, verified = auto_tune(
            dataset, base_params, coarse_stride=coarse_stride, fine_stride=fine_stride, top_k=5
        )
        best_score, _, best_details = verified[0]
        print_summary_table('TUNED WINNER', best_score, best_params, best_details)

        print('\n=== TOP-5 CANDIDATES (full-frame verified) ===')
        for rank, (sc, cand, _) in enumerate(verified, start=1):
            print(
                f'  #{rank}: score={sc:.4f} | thresh={cand["black_thresh"]:3d} '
                f'roi_y=[{cand["roi_y_start_frac"]:.2f},{cand["roi_y_end_frac"]:.2f}] '
                f'grp={cand["min_group_pixels"]:2d} gap={cand["min_line_gap_px"]:2d} '
                f'ratio={cand["max_line_width_ratio"]:.2f}'
            )
            top_candidates.append({'rank': rank, 'score': round(sc, 4), 'params': _tunable_subset(cand)})

        print(f'\nDelta score: {best_score - baseline_score:+.4f}')

    if args.export_samples:
        out_dir = args.export_samples
        os.makedirs(out_dir, exist_ok=True)
        base_grid = os.path.join(out_dir, 'baseline_grid.jpg')
        export_contact_sheet(
            dataset, base_params, base_grid, 'BASELINE', samples_per_video=args.samples_per_video
        )
        print(f'[export] Saved {base_grid}')

        if args.auto_tune:
            tuned_grid = os.path.join(out_dir, 'tuned_grid.jpg')
            export_contact_sheet(
                dataset, best_params, tuned_grid, 'TUNED', samples_per_video=args.samples_per_video
            )
            print(f'[export] Saved {tuned_grid}')

        report_path = os.path.join(out_dir, 'report.json')
        report = {
            'config_path': os.path.abspath(args.config),
            'videos': [os.path.basename(p) for p, _, _ in dataset],
            'baseline': {
                'avg_score': round(baseline_score, 4),
                'params': _tunable_subset(base_params),
                'per_video': baseline_details,
            },
            'tuned': {
                'avg_score': round(best_score, 4),
                'params': _tunable_subset(best_params),
                'per_video': best_details,
            },
            'top_candidates': top_candidates,
        }
        with open(report_path, 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2)
        print(f'[export] Saved {report_path}')

    if args.save_video:
        save_debug_video(dataset, best_params, args.save_video)
        print(f'[export] Saved annotated replay video: {args.save_video}')

    if args.write_config:
        updates = _tunable_subset(best_params)
        update_yaml_preserving_comments(args.config, updates)
        print(f'[config] Updated {args.config} with: {updates}')

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
