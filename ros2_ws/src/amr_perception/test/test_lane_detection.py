"""Unit tests for glare-resilient line-pair selection in amr_perception.lane_logic."""

import cv2
import numpy as np

from amr_perception.lane_logic import fit_lane_lines, select_lane_pair


def test_fit_and_select_ignores_center_glare_streak():
    h_roi, w_roi = 225, 640
    mask = np.zeros((h_roi, w_roi), dtype=np.uint8)
    gray = np.full((h_roi, w_roi), 140, dtype=np.uint8)

    # Left lane tape: top (200, 15) -> bottom (20, 195), dark tape gray=60
    cv2.line(mask, (200, 15), (20, 195), 255, 10)
    cv2.line(gray, (200, 15), (20, 195), 60, 10)

    # Right lane tape: top (420, 15) -> bottom (600, 195), dark tape gray=60
    cv2.line(mask, (420, 15), (600, 195), 255, 10)
    cv2.line(gray, (420, 15), (600, 195), 60, 10)

    # Spurious vertical glare edge in center-left: (150, 70) -> (155, 165)
    cv2.line(mask, (150, 70), (155, 165), 255, 10)
    cv2.line(gray, (150, 70), (155, 165), 95, 10)

    lines = fit_lane_lines(
        mask,
        gray,
        min_line_gap_px=10,
        min_group_pixels=5,
        max_tape_slice_width_px=45,
        max_tape_intensity_ratio=0.88,
        min_line_span_px=75.0,
    )
    pair = select_lane_pair(
        lines,
        roi_width=w_roi,
        min_vertical_gap_px=20,
        min_lane_width_px=200,
        max_lane_width_px=630,
        max_top_to_bottom_width_ratio=0.92,
        min_perspective_slope_diff=0.25,
        min_same_sign_span_px=120.0,
    )

    assert pair is not None
    _, c_bot, _, _, c_top, _ = pair
    assert abs(c_bot - 310) <= 5
    assert abs(c_top - 310) <= 5


def test_single_line_with_vertical_glare_returns_none():
    h_roi, w_roi = 225, 640
    mask = np.zeros((h_roi, w_roi), dtype=np.uint8)
    gray = np.full((h_roi, w_roi), 140, dtype=np.uint8)

    # Only right tape visible + short vertical glare reflection on left
    cv2.line(mask, (420, 15), (600, 195), 255, 10)
    cv2.line(gray, (420, 15), (600, 195), 60, 10)
    cv2.line(mask, (95, 25), (100, 105), 255, 10)
    cv2.line(gray, (95, 25), (100, 105), 95, 10)

    lines = fit_lane_lines(
        mask,
        gray,
        min_line_gap_px=10,
        min_group_pixels=5,
        max_tape_slice_width_px=45,
        max_tape_intensity_ratio=0.88,
        min_line_span_px=75.0,
    )
    pair = select_lane_pair(
        lines,
        roi_width=w_roi,
        min_vertical_gap_px=20,
        min_lane_width_px=200,
        max_lane_width_px=630,
        max_top_to_bottom_width_ratio=0.92,
        min_perspective_slope_diff=0.25,
        min_same_sign_span_px=120.0,
    )
    assert pair is None
