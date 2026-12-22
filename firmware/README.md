# firmware/ — embedded code

**Owner:** Hardware integration. Code for the ESP32 microcontroller that reads the MPU6050 IMU, HC-SR04 ultrasonic sensor, and Hiwonder I2C encoder motor driver, and bridges telemetry/motor commands over UART0 to the Raspberry Pi 4.

## Contents
| Path | Purpose |
|---|---|
| `src/main.cpp` | PlatformIO firmware source (bench test + Pi 4 UART bridge) |
| `include/config.h` | Pin map, I2C addresses, Hiwonder config, `FW_MODE_BENCH_TEST` switch |
| `include/protocol.h` | Packed binary frame structs (`0xAA 0x55` telemetry, `0xBB 0x66` motor cmd) |
| `arduino/amr_esp32_bridge/` | Self-contained Arduino IDE sketch copy (no external libraries required) |
| `protocol/` | Serial protocol contract (`esp32_frame_v1.md`) |

## Hardware Pin Map (ESP32 Dev Module)
| Peripheral | Interface / Addr | ESP32 Pins | Notes |
|---|---|---|---|
| **HC-SR04 Ultrasonic** | Digital + Echo ISR | `Trig = GPIO 32`, `Echo = GPIO 35` | GPIO 35 is input-only; use 5V→3.3V divider on `Echo` |
| **MPU6050 IMU** | I2C `0x68` | `SDA = GPIO 21`, `SCL = GPIO 22` | Shared I2C bus @ 100 kHz |
| **Hiwonder 4-Ch Driver** | I2C `0x34` | `SDA = GPIO 21`, `SCL = GPIO 22` | `M1 = Left`, `M2 = Right`, encoders via reg `0x3C`. Share GND only (do NOT tie 5V pins) |
| **Pi 4 UART Bridge** | `UART0` (`115200` 8N1) | `TX = GPIO 1`, `RX = GPIO 3` | Disconnect Pi 4 wires while flashing or using USB Serial Monitor |

## Upload via Arduino IDE (e.g. from another PC)
1. Copy the folder `firmware/arduino/amr_esp32_bridge/` to the PC.
2. Open `amr_esp32_bridge.ino` in Arduino IDE (`Board: ESP32 Dev Module`, `Upload Speed: 115200`).
3. In `config.h`, set `#define FW_MODE_BENCH_TEST 1` for bench testing (or `0` for Pi 4 UART binary mode).
4. Disconnect Pi 4 UART wires from GPIO 1/3, click **Upload**, and open **Serial Monitor** at `115200` baud (`Newline`).

### Bench Test Serial Monitor Commands (`FW_MODE_BENCH_TEST 1`)
- `i` — Scan I2C bus & re-init MPU6050 (`0x68`) + Hiwonder (`0x34`)
- `s` — Toggle 5 Hz live sensor readout (IMU, ultrasonic, encoders, battery)
- `r` — Print one sensor snapshot
- `z` — Zero Hiwonder encoder counts
- `l` / `k` — Spin Left / Right motor only (`+40%` duty)
- `w` / `x` / `a` / `d` — Forward / Reverse / Spin Left / Spin Right (`40%` duty)
- `m <L> <R>` — Custom motor duty in `[-1.0, 1.0]` (e.g. `m 0.3 -0.3`)
- `0` or empty line — Immediate motor STOP (auto-stops after 3 s)

## Build & Flash (PlatformIO)
```bash
cd firmware
pio run -e esp32dev_bench            # compile bench test mode
pio run -e esp32dev_pi4              # compile Pi 4 binary bridge mode
pio run -e esp32dev_bench -t upload  # flash bench test mode
pio device monitor -b 115200
```

## Protocol contract
Keep `include/protocol.h` and `protocol/esp32_frame_v1.md` in sync with `config/sensor_params.yaml` and `ros2_ws/src/amr_hardware`.
