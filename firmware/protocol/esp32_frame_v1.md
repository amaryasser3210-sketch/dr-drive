# ESP32 → Pi 4 UART Telemetry Frame Protocol (v1, Simple / No CRC)

> **Shared contract:** Keep this document in sync with `config/sensor_params.yaml` (`sensors.esp32_bridge.frame`) and `ros2_ws/src/amr_hardware/amr_hardware/esp32_bridge.py`.

## Link Settings (from `config/sensor_params.yaml`)
- **Transport:** Pi 4 GPIO UART (`/dev/serial0`, GPIO 14 TX / GPIO 15 RX; `/dev/ttyUSB0` for USB-serial bench fallback)
- **Baud rate:** `115200` (8N1)
- **Endianness:** Little-endian (`little_endian: true`)

---

## Binary Frame Layout (`format: binary`)

```
+--------+--------+---------+-------------+--------------------+
| 0xAA   | 0x55   | version | payload_len | payload (N bytes)  |
| (u8)   | (u8)   | (u8)    | (u8)        | packed fields      |
+--------+--------+---------+-------------+--------------------+
|<--- header --->|
```

- **`header`**: 2 bytes (`0xAA`, `0x55`). Used by the receiver to sync on stream start or after noise.
- **`version`**: `uint8`, currently `1`.
- **`payload_len`**: `uint8`, exact byte length of `payload` (currently `38` bytes for the v1 fields below).
- **`payload`**: packed C struct (`__attribute__((packed))`) matching `sensors.esp32_bridge.frame.fields` in order.

### v1 Payload Fields (`38` bytes total)

| Offset | Field Name | Type | Size (B) | Unit |
|---:|---|---|---:|---|
| 0 | `imu.ax` | `float32` | 4 | m/s² |
| 4 | `imu.ay` | `float32` | 4 | m/s² |
| 8 | `imu.az` | `float32` | 4 | m/s² |
| 12 | `imu.gx` | `float32` | 4 | rad/s |
| 16 | `imu.gy` | `float32` | 4 | rad/s |
| 20 | `imu.gz` | `float32` | 4 | rad/s |
| 24 | `range.distance_m` | `float32` | 4 | m |
| 28 | `encoders.left_ticks` | `int32` | 4 | ticks |
| 32 | `encoders.right_ticks` | `int32` | 4 | ticks |
| 36 | `encoders.dt_ms` | `uint16` | 2 | ms |

---

## ASCII CSV Mode (`format: ascii_csv`)

For quick bench debugging, set `format: ascii_csv` in `config/sensor_params.yaml` (and `FRAME_FORMAT_ASCII_CSV 1` in `firmware/include/config.h`). Each line is newline-terminated (`\n`) with comma-separated values in the exact order of `fields`:

```text
0.01,-0.02,9.81,0.0,0.0,0.05,1.25,1024,1020,20
```

---

## Pi 4 → ESP32 Motor Command Frame (v1, Simple / No CRC)

Sent over the same `115200` baud (8N1, little-endian) UART bridge to drive the dual H-bridge motors. Uses a distinct 2-byte sync header (`0xBB`, `0x66`) to avoid confusion with telemetry frames (`0xAA`, `0x55`).

```
+--------+--------+---------+-------------+--------------------+
| 0xBB   | 0x66   | version | payload_len | payload (9 bytes)  |
| (u8)   | (u8)   | (u8)    | (u8)        | packed fields      |
+--------+--------+---------+-------------+--------------------+
|<--- header --->|
```

- **`header`**: 2 bytes (`0xBB`, `0x66`).
- **`version`**: `uint8`, currently `1`.
- **`payload_len`**: `uint8`, exact byte length of `payload` (`9` bytes).

### v1 Command Payload Fields (`9` bytes total)

| Offset | Field Name | Type | Size (B) | Range / Meaning |
|---:|---|---|---:|---|
| 0 | `left_duty` | `float32` | 4 | `[-1.0, 1.0]` normalized duty (`+` forward, `-` reverse) |
| 4 | `right_duty` | `float32` | 4 | `[-1.0, 1.0]` normalized duty (`+` forward, `-` reverse) |
| 8 | `flags` | `uint8` | 1 | Bitmask: bit 0 (`0x01`) = E-STOP (immediate brake), bit 1 (`0x02`) = active brake on zero duty (`0` = coast) |

- **Watchdog:** If no valid command frame is received within `500 ms` (`CMD_TIMEOUT_MS` in `firmware/include/config.h`), the ESP32 automatically stops both motors.
- **ASCII bench debug mode:** When `FRAME_FORMAT_ASCII_CSV` is `1`, send `CMD,<left_duty>,<right_duty>,<flags>\n` (e.g. `CMD,0.50,0.50,0\n` or `CMD,0.0,0.0,1\n`).

---

## Updating the Frame Later
To reorder, add, or change field types:
1. Update the packed struct in ESP32 firmware.
2. Update `sensors.esp32_bridge.frame.fields` (and bump `version` if breaking) in `config/sensor_params.yaml`.
3. Update the table above. No Python driver rewrite is needed as long as field names in `sensors.<sensor>.fields` still match.
