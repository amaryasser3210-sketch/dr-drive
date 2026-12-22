# amr_perception

**Owner:** Perception and sensing. Lane detection and obstacle detection.

## Nodes

| Node | Subscribes | Publishes |
|---|---|---|
| `lane_detection_node` | `/camera/image_raw` (`sensor_msgs/Image`), `/perception/internal/lane_result` (`std_msgs/Float32MultiArray`) | `/perception/internal/lane_image` (`sensor_msgs/Image`), `/perception/lane` (`amr_interfaces/LaneDetection`) |
| `lane_logic_node` (executable `lane_logic`) | `/perception/internal/lane_image` (`sensor_msgs/Image`) | `/perception/internal/lane_result` (`std_msgs/Float32MultiArray`), `/lane_debug_image` (`sensor_msgs/Image`) |
| `obstacle_detection_node` | `/range` (`sensor_msgs/Range`), `/state_estimate` (`nav_msgs/Odometry`, optional) | `/perception/obstacles` (`amr_interfaces/ObstacleArray`) |

`lane_detection_node` is a low-latency ROS bridge. `lane_logic_node` performs the OpenCV work and returns `[lateral_offset, heading_error]`.

## I/O definitions

- `LaneDetection`: `lateral_offset` (m, +right), `heading_error` (rad), `confidence` (0..1).
- `Obstacle`: `range` (m), `bearing` (rad, +left), `lane` (0/1/2), `distance_from_start`, `confidence`.

## Lane detection

- Algorithm: grayscale + Gaussian blur + binary inverse threshold, ROI crop, two-row scan (bottom row for lateral offset / px-to-m scale, top row for heading).
- A `LaneDetection` message is published only when a valid lane is detected (`confidence=1.0`).
- `lane_logic_node` publishes the annotated ROI and threshold mask side-by-side on `/lane_debug_image` when a subscriber is present.
- Camera-based lane detection only — **IR line sensors are prohibited**.
- All queue sizes are 1 so the stack always processes the newest camera frame.

## Tuning / SSOT

- Lane-detection parameters live in `config/lane_detection.yaml` (ROS 2 params format, SSOT). There are **no hardcoded defaults** in the lane nodes — they fail fast if a required parameter is missing.
- `lane_detection_node` uses the `lane_detection_node: ros__parameters:` group for topic routing only.
- `lane_logic_node` uses the `lane_logic_node: ros__parameters:` group for all vision tuning.
- Key params: `real_lane_width_meters` (must match `track.lane_width` in `config/lane_geometry.yaml`), `black_thresh`, ROI fractions, `min_vertical_gap_px`, `row_step_px`, `min_line_gap_px`, `min_group_pixels`, `resize_width`/`resize_height`, and `camera_hfov_rad`.
- Obstacle-detection parameters live in `config/obstacle_detection.yaml` (ROS 2 params format, SSOT; no hardcoded defaults): `min_valid_range_m`, `detect_distance_m`, `filter_window`, `confirm_hits`, `clear_misses`, `lane_divider_y_m`, and topic names.
- Camera mount/topic settings live in `config/sensor_params.yaml`.

## Run

Normally both lane nodes are started by `amr_bringup` (`core.launch.py`).

```bash
# lane bridge (loads SSOT params)
ros2 run amr_perception lane_detection_node --ros-args --params-file <path-to-config>/lane_detection.yaml

# lane logic (loads SSOT params)
ros2 run amr_perception lane_logic --ros-args --params-file <path-to-config>/lane_detection.yaml

# obstacle detector (loads SSOT params)
ros2 run amr_perception obstacle_detection_node --ros-args --params-file <path-to-config>/obstacle_detection.yaml

# dev helper: publish a static test image
ros2 run amr_perception test_camera_pub --ros-args -p image_path:=/abs/path/to/image.png

# dev helper: print incoming LaneDetection messages
ros2 run amr_perception test_lane_sub
```

## Notes

- Keep the node name `lane_logic_node` when launching the `lane_logic` executable; the SSOT config group is named after the node, not the executable.
- `obstacle_detection_node` uses a median filter + consecutive hit/miss debounce (`UltrasonicObstacleFilter`) on `/range` and enriches `lane` / `distance_from_start` from `/state_estimate` when available.
- Log detection reliability to `docs/logs/`.
