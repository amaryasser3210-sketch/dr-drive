# amr_bringup

**Owner:** ROS2 software architecture. Top-level launch and node composition.

## Build

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Full hardware launch

`hardware.launch.py` starts every enabled hardware driver, the perception/localization/control
stack, and (by default) the camera web viewer. It does not start Gazebo.

```bash
ros2 launch amr_bringup hardware.launch.py
```

The launch defaults to the repository `config/` directory. To use another complete SSOT config
directory, pass its absolute path; disable the optional viewer with `web_viewer:=false`:

```bash
ros2 launch amr_bringup hardware.launch.py \
  config_dir:=/absolute/path/to/dr-drive/config web_viewer:=false
```

Before running on a robot, check `sensors.camera.device` and `sensors.esp32_bridge.port` in
`config/sensor_params.yaml` against the connected devices. Drivers are enabled according to that
file. The default camera path is for the team's Logitech C270; change it if using another camera.
With the viewer enabled, open `http://localhost:8080/` to see `/camera/image_raw` and
`/lane_debug_image`.

## Data flow

| Node | Publishes | Subscribes |
|---|---|---|
| `esp32_bridge` | `/hw/esp32/packet` | `/hw/esp32/motor_cmd` |
| `camera_driver` | `/camera/image_raw`, `/camera/camera_info` | — |
| `lane_detection_node` | `/perception/internal/lane_image`, `/perception/lane` | `/camera/image_raw`, `/perception/internal/lane_result` |
| `lane_logic_node` | `/perception/internal/lane_result`, `/lane_debug_image` | `/perception/internal/lane_image` |
| `imu_driver` | `/imu/data` | `/hw/esp32/packet` |
| `range_driver` | `/range` | `/hw/esp32/packet` |
| `wheel_encoder_driver` | `/joint_states` | `/hw/esp32/packet` |
| `localization_node` | `/odom`, `/state_estimate`, `/tf` | `/joint_states`, `/imu/data` |
| `obstacle_detection_node` | `/perception/obstacles` | `/range`, `/state_estimate` |
| `mission_fsm_node` | `/mission/state` | `/perception/lane`, `/perception/obstacles`, `/state_estimate` |
| `motion_controller_node` | `/cmd_vel` (`geometry_msgs/Twist`) | `/perception/lane`, `/perception/obstacles`, `/state_estimate`, `/mission/state` |
| `motor_driver` | `/hw/esp32/motor_cmd` | `/cmd_vel` |
| `web_image_viewer` | — | `/lane_debug_image`, `/camera/image_raw` |

The lane-following path is **camera → lane detector/logic → `/perception/lane` → mission FSM and
motion controller → `/cmd_vel` → motor driver → ESP32**. Localization and obstacle detection feed
the controller/FSM through `/state_estimate` and `/perception/obstacles`.

## Safe smoke tests

To test the closed-loop controller without camera, sensors, or motor hardware:

```bash
ros2 launch amr_bringup fake_world.launch.py task:=1
ros2 topic echo /cmd_vel
```

To exercise camera-image processing and the lane-following command path, use three terminals. The
test camera publishes the bundled sample images; the IMU command below supplies synthetic, stationary
measurements to localization:

```bash
# Terminal 1: software stack only (no hardware drivers)
ros2 launch amr_bringup core.launch.py \
  config_dir:=/absolute/path/to/dr-drive/config

# Terminal 2: test images on /camera/image_raw
ros2 run amr_perception test_camera_pub --ros-args -p publish_period_s:=0.1

# Terminal 3: synthetic stationary IMU input
ros2 topic pub -r 50 /imu/data sensor_msgs/msg/Imu \
  "{header: {frame_id: imu_link}, orientation: {w: 1.0}}"
```

In another terminal, inspect the resulting lane measurements and controller output:

```bash
ros2 topic echo /perception/lane
ros2 topic echo /cmd_vel
```

The FSM waits for its configured startup delay before following. `core.launch.py` does not start
hardware drivers; the test image publisher and synthetic IMU above supply those inputs for this
smoke test.
