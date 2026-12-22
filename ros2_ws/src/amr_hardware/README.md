# amr_hardware

**Owner:** Hardware integration. ROS2 sensor and actuator drivers for the physical vehicle (Raspberry Pi 4 + ESP32).

## Nodes
| Node | Role | Subscribes | Publishes |
|---|---|---|---|
| `camera_driver` | USB Logitech C270HD via OpenCV | — | `/camera/image_raw`, `/camera/camera_info` |
| `esp32_bridge` | Single UART owner for ESP32 telemetry RX & motor TX | `/hw/esp32/motor_cmd` (`std_msgs/String` JSON) | `/hw/esp32/packet` (`std_msgs/String` JSON) |
| `imu_driver` | IMU from decoded ESP32 packet | `/hw/esp32/packet` | `/imu/data` (`sensor_msgs/Imu`) |
| `range_driver` | Ultrasonic from decoded ESP32 packet | `/hw/esp32/packet` | `/range` (`sensor_msgs/Range`) |
| `wheel_encoder_driver` | Encoders from decoded ESP32 packet | `/hw/esp32/packet` | `/joint_states` (`sensor_msgs/JointState`) |
| `motor_driver` | `/cmd_vel` `(v, w)` → differential wheel duties | `/cmd_vel` (`geometry_msgs/Twist`) | `/hw/esp32/motor_cmd` (`std_msgs/String` JSON) |

## SSOT Configuration
- All ports, baud rates, topics, frame IDs, resolution/FPS, covariances, range limits, joint names, and the ESP32 frame schema load from `config/sensor_params.yaml` (and `encoder_ticks_per_rev` from `config/robot_params.yaml`).
- **No hardcoded hardware parameters** in nodes. Missing keys fail fast at startup.
- Frame contract mirror: `../../firmware/protocol/esp32_frame_v1.md`.

## Run
```bash
# Install pyserial on Pi4 if not present
sudo apt install python3-serial

# Build & launch all enabled hardware drivers (ROS 2)
cd ros2_ws && colcon build --symlink-install --packages-select amr_hardware && source install/setup.bash
ros2 launch amr_hardware hardware_drivers.launch.py

# Standalone (no ROS 2 required) ESP32 bench test — uses /dev/serial0 from config/sensor_params.yaml
sudo apt install -y python3-yaml python3-serial
python3 ros2_ws/src/amr_hardware/amr_hardware/esp32_bridge.py --standalone
python3 ros2_ws/src/amr_hardware/amr_hardware/esp32_bridge.py --cmd 0.4,0.4 --duration 2.0
python3 ros2_ws/src/amr_hardware/amr_hardware/esp32_bridge.py --interactive
```

### Pi 4 GPIO UART One-Time Setup (Ubuntu 22.04)
- Enable `enable_uart=1` (and optionally `dtoverlay=disable-bt` for PL011 `/dev/ttyAMA0`) in `/boot/firmware/config.txt`.
- Remove any `console=serial0,115200` / `console=ttyS0,115200` from `/boot/firmware/cmdline.txt`.
- Disable serial console and grant UART access, then reboot:
  ```bash
  sudo systemctl disable --now serial-getty@ttyS0.service serial-getty@ttyAMA0.service 2>/dev/null || true
  sudo usermod -aG dialout $USER
  ```

## Related
- Embedded firmware & protocol: `../../firmware/`
- Electronics/schematics: `../../hardware/electronics/`
