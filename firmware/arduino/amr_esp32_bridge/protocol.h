#pragma once

#include <stddef.h>
#include <stdint.h>

// =============================================================================
// AMR-LNS UART Bridge Binary Protocol (v1, Simple / No CRC, Little-Endian)
// Shared contract — keep in sync with:
//   - firmware/protocol/esp32_frame_v1.md
//   - config/sensor_params.yaml (sensors.esp32_bridge.frame)
//   - ros2_ws/src/amr_hardware/amr_hardware/esp32_bridge.py
// =============================================================================

namespace amr_proto {

constexpr uint8_t PROTOCOL_VERSION = 1;

// --- ESP32 -> Pi 4 Telemetry Frame ---
// Wire layout: [0xAA][0x55][version:u8][payload_len:u8][TelemetryPayload (38 B)]
constexpr uint8_t TELEM_HDR_0 = 0xAA;
constexpr uint8_t TELEM_HDR_1 = 0x55;

struct __attribute__((packed)) TelemetryPayload {
    float ax;            // offset  0: m/s^2
    float ay;            // offset  4: m/s^2
    float az;            // offset  8: m/s^2
    float gx;            // offset 12: rad/s
    float gy;            // offset 16: rad/s
    float gz;            // offset 20: rad/s
    float distance_m;    // offset 24: m
    int32_t left_ticks;  // offset 28: cumulative ticks
    int32_t right_ticks; // offset 32: cumulative ticks
    uint16_t dt_ms;      // offset 36: ms since previous frame
};

static_assert(sizeof(TelemetryPayload) == 38,
              "TelemetryPayload must be exactly 38 bytes (esp32_frame_v1.md)");

struct __attribute__((packed)) TelemetryFrame {
    uint8_t hdr0;
    uint8_t hdr1;
    uint8_t version;
    uint8_t payload_len;
    TelemetryPayload payload;
};

static_assert(sizeof(TelemetryFrame) == 42,
              "TelemetryFrame must be 4-byte header + 38-byte payload");

// --- Pi 4 -> ESP32 Motor Command Frame ---
// Wire layout: [0xBB][0x66][version:u8][payload_len:u8][MotorCmdPayload (9 B)]
constexpr uint8_t CMD_HDR_0 = 0xBB;
constexpr uint8_t CMD_HDR_1 = 0x66;

constexpr uint8_t CMD_FLAG_ESTOP = 0x01; // bit 0: immediate stop
constexpr uint8_t CMD_FLAG_BRAKE = 0x02; // bit 1: 1 = active brake, 0 = coast

struct __attribute__((packed)) MotorCmdPayload {
    float left_duty;  // offset 0: normalized [-1.0, 1.0] (+ forward, - reverse)
    float right_duty; // offset 4: normalized [-1.0, 1.0] (+ forward, - reverse)
    uint8_t flags;    // offset 8: bitmask (CMD_FLAG_ESTOP, CMD_FLAG_BRAKE)
};

static_assert(sizeof(MotorCmdPayload) == 9,
              "MotorCmdPayload must be exactly 9 bytes");

} // namespace amr_proto
