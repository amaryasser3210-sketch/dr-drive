"""Lane logic node: performs OpenCV lane detection and returns [lateral_offset, heading_error]."""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray


def fit_lane_lines(
    clean_mask,
    gray,
    min_line_gap_px: int,
    min_group_pixels: int,
    max_tape_slice_width_px: int,
    max_tape_intensity_ratio: float,
    min_line_span_px: float,
    hough_threshold: int = 16,
    hough_min_line_len_px: int = 40,
    hough_max_line_gap_px: int = 25,
    hough_inlier_dist_px: float = 8.0,
):
    """Extract straight lane-marking line candidates x = m*y + b from a cleaned mask."""
    h_roi, _ = clean_mask.shape
    thin = np.zeros_like(clean_mask)
    for y in range(h_roi):
        xs = np.where(clean_mask[y, :] > 0)[0]
        if len(xs) == 0:
            continue
        gaps = np.where(np.diff(xs) > min_line_gap_px)[0] + 1
        for group in np.split(xs, gaps):
            if min_group_pixels <= len(group) <= max_tape_slice_width_px:
                thin[y, int(np.mean(group))] = 255

    segs = cv2.HoughLinesP(
        thin,
        rho=2,
        theta=np.pi / 180.0,
        threshold=hough_threshold,
        minLineLength=hough_min_line_len_px,
        maxLineGap=hough_max_line_gap_px,
    )
    if segs is None:
        return []

    ys_all, xs_all = np.where(thin > 0)
    lines = []
    med_gray = float(np.median(gray))
    for x1, y1_s, x2, y2_s in segs[:, 0]:
        dy = y2_s - y1_s
        if abs(dy) < 15:
            continue
        m = (x2 - x1) / float(dy)
        b = x1 - m * y1_s
        inliers = np.abs(xs_all - (m * ys_all + b)) <= hough_inlier_dist_px
        if np.count_nonzero(inliers) < 25:
            continue
        yi, xi = ys_all[inliers], xs_all[inliers]
        m_fit, b_fit = np.polyfit(yi, xi, 1)
        if float(np.median(gray[yi, xi])) > max_tape_intensity_ratio * med_gray:
            continue
        y_min, y_max = int(yi.min()), int(yi.max())
        span = float(np.hypot((m_fit * y_max + b_fit) - (m_fit * y_min + b_fit), y_max - y_min))
        if span < min_line_span_px:
            continue
        entry = {
            'm': float(m_fit),
            'b': float(b_fit),
            'y_min': y_min,
            'y_max': y_max,
            'span': span,
        }
        merged = False
        for existing in lines:
            same_slope = abs(existing['m'] - entry['m']) < 0.25
            same_pos = abs((existing['m'] * 100.0 + existing['b'])
                           - (entry['m'] * 100.0 + entry['b'])) < 25.0
            if same_slope and same_pos:
                if entry['span'] > existing['span']:
                    existing.update(entry)
                merged = True
                break
        if not merged:
            lines.append(entry)
    return lines


def select_lane_pair(
    lines,
    roi_width: int,
    min_vertical_gap_px: int,
    min_lane_width_px: int,
    max_lane_width_px: int,
    max_top_to_bottom_width_ratio: float,
    min_perspective_slope_diff: float,
    min_same_sign_span_px: float,
):
    """Pick the most consistent converging (left, right) tape pair across the ROI."""
    mid_x = roi_width / 2.0
    best = None
    best_score = -1e9
    for i, left_line in enumerate(lines):
        for j, right_line in enumerate(lines):
            if i == j:
                continue
            if right_line['m'] - left_line['m'] < min_perspective_slope_diff:
                continue
            opposite_slopes = (left_line['m'] < -0.10) and (right_line['m'] > 0.10)
            if not opposite_slopes:
                if min(left_line['span'], right_line['span']) < min_same_sign_span_px:
                    continue

            yc_top = max(left_line['y_min'], right_line['y_min'])
            yc_bot = min(left_line['y_max'], right_line['y_max'])
            overlap = yc_bot - yc_top
            if overlap < min_vertical_gap_px:
                continue

            xl_top = left_line['m'] * yc_top + left_line['b']
            xr_top = right_line['m'] * yc_top + right_line['b']
            xl_bot = left_line['m'] * yc_bot + left_line['b']
            xr_bot = right_line['m'] * yc_bot + right_line['b']
            w_top = xr_top - xl_top
            w_bot = xr_bot - xl_bot
            if w_top <= 0 or w_bot <= 0:
                continue
            if not (min_lane_width_px * 0.85 <= w_top <= max_lane_width_px):
                continue
            if not (min_lane_width_px <= w_bot <= max_lane_width_px * 1.15):
                continue
            if w_top > w_bot * max_top_to_bottom_width_ratio:
                continue

            c_top = 0.5 * (xl_top + xr_top)
            c_bot = 0.5 * (xl_bot + xr_bot)
            straddle = 80.0 if (xl_bot < mid_x < xr_bot and xl_top < mid_x < xr_top) else 0.0
            conv = 160.0 if (left_line['m'] < -0.25 and right_line['m'] > 0.25) else 0.0
            score = (
                straddle
                + conv
                + 1.5 * overlap
                + 0.5 * (left_line['span'] + right_line['span'])
                - 0.5 * (abs(c_bot - mid_x) + abs(c_top - mid_x))
            )
            if score > best_score:
                best_score = score
                best = (yc_bot, int(round(c_bot)), w_bot, yc_top, int(round(c_top)), w_top)
    return best


class LaneLogicNode(Node):
    """Subscribe to internal images, detect lanes, and publish errors and debug ROI."""

    def __init__(self):
        super().__init__('lane_logic_node')

        # All parameters are required from SSOT config (config/lane_detection.yaml);
        # no hardcoded defaults.
        self.real_lane_width_meters = float(
            self._require_param('real_lane_width_meters', Parameter.Type.DOUBLE)
        )
        self.black_thresh = int(
            self._require_param('black_thresh', Parameter.Type.INTEGER)
        )
        self.threshold_mode = str(
            self.declare_parameter('threshold_mode', 'global').value
        ).strip().lower()
        block_raw = int(self.declare_parameter('adaptive_block_size', 61).value)
        self.adaptive_block_size = max(3, block_raw if block_raw % 2 == 1 else block_raw + 1)
        self.adaptive_c = int(self.declare_parameter('adaptive_c', 12).value)
        self.glare_thresh = int(self.declare_parameter('glare_thresh', 0).value)
        self.min_component_height_frac = float(
            self.declare_parameter('min_component_height_frac', 0.0).value
        )
        self.min_component_area_px = int(
            self.declare_parameter('min_component_area_px', 0).value
        )
        self._close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self._glare_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31))
        self.roi_y_start_frac = float(
            self._require_param('roi_y_start_frac', Parameter.Type.DOUBLE)
        )
        self.roi_y_end_frac = float(
            self._require_param('roi_y_end_frac', Parameter.Type.DOUBLE)
        )
        self.roi_x_start_frac = float(
            self._require_param('roi_x_start_frac', Parameter.Type.DOUBLE)
        )
        self.roi_x_end_frac = float(
            self._require_param('roi_x_end_frac', Parameter.Type.DOUBLE)
        )
        # Minimum vertical separation between bottom and top scan rows to prevent
        # pixel noise from amplifying heading angle errors.
        self.min_vertical_gap_px = int(
            self._require_param('min_vertical_gap_px', Parameter.Type.INTEGER)
        )
        self.row_step_px = int(
            self._require_param('row_step_px', Parameter.Type.INTEGER)
        )
        self.min_line_gap_px = int(
            self._require_param('min_line_gap_px', Parameter.Type.INTEGER)
        )
        self.min_group_pixels = int(
            self._require_param('min_group_pixels', Parameter.Type.INTEGER)
        )
        self.resize_width = int(
            self._require_param('resize_width', Parameter.Type.INTEGER)
        )
        self.resize_height = int(
            self._require_param('resize_height', Parameter.Type.INTEGER)
        )
        # Horizontal field of view: gives the depth of each scan row, so heading is in metres.
        self.camera_hfov_rad = float(
            self._require_param('camera_hfov_rad', Parameter.Type.DOUBLE)
        )
        # A dark group wider than this x the gap to its neighbour is a box, not tape.
        self.max_line_width_ratio = float(
            self._require_param('max_line_width_ratio', Parameter.Type.DOUBLE)
        )
        # Geometric, line-fitting & temporal outlier-rejection thresholds (SSOT defaults).
        self.max_tape_slice_width_px = int(
            self.declare_parameter('max_tape_slice_width_px', 45).value
        )
        self.min_line_span_px = float(
            self.declare_parameter('min_line_span_px', 75.0).value
        )
        self.max_tape_intensity_ratio = float(
            self.declare_parameter('max_tape_intensity_ratio', 0.88).value
        )
        self.min_perspective_slope_diff = float(
            self.declare_parameter('min_perspective_slope_diff', 0.25).value
        )
        self.min_same_sign_span_px = float(
            self.declare_parameter('min_same_sign_span_px', 120.0).value
        )
        self.hough_threshold = int(self.declare_parameter('hough_threshold', 16).value)
        self.hough_min_line_len_px = int(
            self.declare_parameter('hough_min_line_len_px', 40).value
        )
        self.hough_max_line_gap_px = int(
            self.declare_parameter('hough_max_line_gap_px', 25).value
        )
        self.hough_inlier_dist_px = float(
            self.declare_parameter('hough_inlier_dist_px', 8.0).value
        )
        self.min_lane_width_px = int(self.declare_parameter('min_lane_width_px', 220).value)
        self.max_lane_width_px = int(self.declare_parameter('max_lane_width_px', 620).value)
        self.max_top_to_bottom_width_ratio = float(
            self.declare_parameter('max_top_to_bottom_width_ratio', 0.90).value
        )
        self.max_lateral_offset_m = float(
            self.declare_parameter('max_lateral_offset_m', 0.40).value
        )
        self.max_heading_error_rad = float(
            self.declare_parameter('max_heading_error_rad', 0.60).value
        )
        self.max_lateral_jump_m = float(
            self.declare_parameter('max_lateral_jump_m', 0.12).value
        )
        self.max_heading_jump_rad = float(
            self.declare_parameter('max_heading_jump_rad', 0.25).value
        )
        self._prev_lat = None
        self._prev_hdg = None
        self._cand_lat = None
        self._cand_hdg = None
        self._last_accept_ns = None

        internal_image_topic = str(
            self._require_param('internal_image_topic', Parameter.Type.STRING)
        )
        internal_result_topic = str(
            self._require_param('internal_result_topic', Parameter.Type.STRING)
        )
        debug_image_topic = str(
            self._require_param('debug_image_topic', Parameter.Type.STRING)
        )
        self.publish_debug_image = bool(
            self._require_param('publish_debug_image', Parameter.Type.BOOL)
        )

        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            internal_image_topic,
            self.image_callback,
            1,
        )
        self.result_pub = self.create_publisher(
            Float32MultiArray,
            internal_result_topic,
            1,
        )
        self.debug_img_publisher = self.create_publisher(
            Image,
            debug_image_topic,
            1,
        )

        self.get_logger().info(
            f'lane_logic_node started '
            f'(in={internal_image_topic}, out={internal_result_topic}, debug={debug_image_topic})'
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

    def _build_lane_mask(self, roi):
        """Return (binary_mask, gray_roi) with dark tape as 255 and glare suppressed."""
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        if self.threshold_mode == 'adaptive':
            glare = None
            gray_in = gray
            if self.glare_thresh > 0:
                raw_glare = (gray > self.glare_thresh).astype(np.uint8) * 255
                if np.any(raw_glare):
                    glare = cv2.dilate(raw_glare, self._glare_kernel)
                    bg_val = int(np.median(gray))
                    gray_in = np.where(raw_glare > 0, bg_val, gray).astype(np.uint8)

            blurred = cv2.GaussianBlur(gray_in, (5, 5), 0)
            mask = cv2.adaptiveThreshold(
                blurred,
                255,
                cv2.ADAPTIVE_THRESH_MEAN_C,
                cv2.THRESH_BINARY_INV,
                self.adaptive_block_size,
                self.adaptive_c,
            )
            if glare is not None:
                mask[glare > 0] = 0
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._close_kernel)
        else:
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            _, mask = cv2.threshold(blurred, self.black_thresh, 255, cv2.THRESH_BINARY_INV)

        if self.min_component_height_frac > 0.0 or self.min_component_area_px > 0:
            min_h = int(roi.shape[0] * self.min_component_height_frac)
            n_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
            clean = np.zeros_like(mask)
            for label_idx in range(1, n_labels):
                h_i = stats[label_idx, cv2.CC_STAT_HEIGHT]
                a_i = stats[label_idx, cv2.CC_STAT_AREA]
                if h_i >= min_h and a_i >= self.min_component_area_px:
                    clean[labels == label_idx] = 255
            mask = clean

        return mask, gray

    def _process_frame(self, frame, now_ns: int = 0):
        """
        Process a raw BGR camera frame and estimate lane-following errors.

        Returns
        -------
        tuple
            ``(lateral_offset_meters, heading_error_radians, output_image)``;
            ``(None, None, output_image)`` if no valid lane is detected.

        """
        img = cv2.resize(frame, (self.resize_width, self.resize_height))
        h_full, w_full, _ = img.shape

        y_start = int(h_full * self.roi_y_start_frac)
        y_end = int(h_full * self.roi_y_end_frac)
        w_start = int(w_full * self.roi_x_start_frac)
        w_end = int(w_full * self.roi_x_end_frac)
        roi = img[y_start:y_end, w_start:w_end]

        mask, gray = self._build_lane_mask(roi)
        roi_height, roi_width = mask.shape

        lines = fit_lane_lines(
            mask,
            gray,
            min_line_gap_px=self.min_line_gap_px,
            min_group_pixels=self.min_group_pixels,
            max_tape_slice_width_px=self.max_tape_slice_width_px,
            max_tape_intensity_ratio=self.max_tape_intensity_ratio,
            min_line_span_px=self.min_line_span_px,
            hough_threshold=self.hough_threshold,
            hough_min_line_len_px=self.hough_min_line_len_px,
            hough_max_line_gap_px=self.hough_max_line_gap_px,
            hough_inlier_dist_px=self.hough_inlier_dist_px,
        )
        pair = select_lane_pair(
            lines,
            roi_width=roi_width,
            min_vertical_gap_px=self.min_vertical_gap_px,
            min_lane_width_px=self.min_lane_width_px,
            max_lane_width_px=self.max_lane_width_px,
            max_top_to_bottom_width_ratio=self.max_top_to_bottom_width_ratio,
            min_perspective_slope_diff=self.min_perspective_slope_diff,
            min_same_sign_span_px=self.min_same_sign_span_px,
        )

        output_image = roi.copy()
        mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        robot_center_x = roi_width // 2

        if pair is None:
            return None, None, np.hstack((output_image, mask_bgr))

        (
            bottom_row_y,
            bottom_lane_center_x,
            lane_width_px,
            top_row_y,
            top_lane_center_x,
            top_lane_width_px,
        ) = pair

        meters_per_pixel = self.real_lane_width_meters / lane_width_px
        lateral_offset_meters = (bottom_lane_center_x - robot_center_x) * meters_per_pixel

        focal_px = (roi_width / 2.0) / np.tan(self.camera_hfov_rad / 2.0)
        lane_m = self.real_lane_width_meters
        side_bottom = (bottom_lane_center_x - robot_center_x) * lane_m / lane_width_px
        side_top = (top_lane_center_x - robot_center_x) * lane_m / top_lane_width_px
        depth_bottom = focal_px * lane_m / lane_width_px
        depth_top = focal_px * lane_m / top_lane_width_px
        heading_error_radians = np.arctan2(
            side_top - side_bottom,
            max(depth_top - depth_bottom, 1e-3),
        )

        if (
            abs(lateral_offset_meters) > self.max_lateral_offset_m
            or abs(heading_error_radians) > self.max_heading_error_rad
        ):
            return None, None, np.hstack((output_image, mask_bgr))

        if not self._accept_temporal(lateral_offset_meters, heading_error_radians, now_ns):
            return None, None, np.hstack((output_image, mask_bgr))

        for canvas in (output_image, mask_bgr):
            cv2.line(
                canvas,
                (robot_center_x, roi_height),
                (robot_center_x, 0),
                (255, 0, 0),
                2,
            )
            cv2.line(
                canvas,
                (bottom_lane_center_x, bottom_row_y),
                (top_lane_center_x, top_row_y),
                (0, 255, 255),
                3,
            )
            cv2.circle(canvas, (bottom_lane_center_x, bottom_row_y), 6, (0, 0, 255), -1)
            cv2.circle(canvas, (top_lane_center_x, top_row_y), 6, (0, 0, 255), -1)

        debug_image = np.hstack((output_image, mask_bgr))
        return lateral_offset_meters, heading_error_radians, debug_image

    def _accept_temporal(self, lat: float, hdg: float, now_ns: int = 0) -> bool:
        """Reject single-frame outlier spikes; require 2 agreeing frames for large jumps."""
        if (
            self._last_accept_ns is not None
            and now_ns > 0
            and (now_ns - self._last_accept_ns) > 1_000_000_000
        ):
            self._prev_lat = None
            self._prev_hdg = None
            self._cand_lat = None
            self._cand_hdg = None

        if self._prev_lat is not None:
            jump_lat = abs(lat - self._prev_lat) > self.max_lateral_jump_m
            jump_hdg = abs(hdg - self._prev_hdg) > self.max_heading_jump_rad
            if jump_lat or jump_hdg:
                if (
                    self._cand_lat is not None
                    and abs(lat - self._cand_lat) <= self.max_lateral_jump_m
                    and abs(hdg - self._cand_hdg) <= self.max_heading_jump_rad
                ):
                    self._prev_lat = lat
                    self._prev_hdg = hdg
                    self._cand_lat = None
                    self._cand_hdg = None
                    if now_ns > 0:
                        self._last_accept_ns = now_ns
                    return True
                self._cand_lat = lat
                self._cand_hdg = hdg
                return False

        self._prev_lat = lat
        self._prev_hdg = hdg
        self._cand_lat = None
        self._cand_hdg = None
        if now_ns > 0:
            self._last_accept_ns = now_ns
        return True

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        now_ns = self.get_clock().now().nanoseconds
        lateral_offset, heading_error, debug_img = self._process_frame(frame, now_ns)

        if lateral_offset is not None and heading_error is not None:
            result_msg = Float32MultiArray()
            result_msg.data = [float(lateral_offset), float(heading_error)]
            self.result_pub.publish(result_msg)

        if self.publish_debug_image and self.debug_img_publisher.get_subscription_count() > 0:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_img_publisher.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneLogicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
