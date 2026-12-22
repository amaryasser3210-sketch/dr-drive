#pragma once

#include <Arduino.h>
#include <stdint.h>

// =============================================================================
// AMR-LNS ESP32 Firmware Configuration & Pin Map
// Keep pin assignments in sync with hardware/electronics/ schematics and
// link/frame parameters in sync with config/sensor_params.yaml.
// =============================================================================

// --- Firmware Operating Mode ---
//   1 = Interactive USB Serial Monitor Bench Test (I2C scan, live sensors,
//       keyboard motor tests). Disconnect Pi 4 UART wires while testing!
//   0 = Pi 4 UART Bridge Mode (50 Hz binary telemetry 0xAA 0x55 + motor cmds 0xBB 0x66).
// Guarded with #ifndef so PlatformIO build_flags can override it per environment.
#ifndef FW_MODE_BENCH_TEST
#define FW_MODE_BENCH_TEST      0
#endif

// --- UART Bridge (UART0 / Serial -> Pi 4, matches config/sensor_params.yaml) ---
// NOTE: GPIO 1 (TX0) and GPIO 3 (RX0) are shared with the USB-UART bridge.
//       Disconnect Pi 4 TX/RX when flashing or running USB bench tests.
#define PIN_UART_TX             1
#define PIN_UART_RX             3
#define UART_BAUD_RATE          115200
#define FRAME_FORMAT_ASCII_CSV  0       // 0 = binary (default), 1 = ASCII CSV debug
#define TELEMETRY_PERIOD_MS     20      // 50 Hz telemetry loop (dt_ms ~ 20 ms)
#define CMD_TIMEOUT_MS          500     // Safety watchdog: stop motors if no cmd for 500 ms

// --- I2C0 Bus (MPU6050 0x68) & I2C1 Bus (Hiwonder Motor Driver 0x34) ---
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define PIN_HW_SDA              25
#define PIN_HW_SCL              26
#define I2C_CLOCK_HZ            100000  // 100 kHz for reliable I2C communication

// --- MPU6050 IMU (I2C) ---
#define MPU6050_ADDR            0x68    // 0x68 (AD0=GND) or 0x69 (AD0=VCC)
#define IMU_REINIT_INTERVAL_MS  2000

// --- Ultrasonic Range Sensor (HC-SR04) ---
// NOTE: GPIO 35 is INPUT-ONLY on ESP32, so Trig uses GPIO 32 (bidirectional)
//       and Echo uses GPIO 35 (input-only).
//       HC-SR04 ECHO outputs 5V — use a voltage divider (e.g. 1k / 2k) to 3.3V!
#define PIN_US_TRIG             32
#define PIN_US_ECHO             35
#define ULTRASONIC_PERIOD_MS    60      // ~16.7 Hz trigger rate (avoids echo overlap)
#define ULTRASONIC_TIMEOUT_US   25000UL // ~4.29 m max echo wait
#define ULTRASONIC_MIN_RANGE_M  0.02f   // Matches config/sensor_params.yaml
#define ULTRASONIC_MAX_RANGE_M  4.00f   // Matches config/sensor_params.yaml
#define ULTRASONIC_OOR_M        5.00f   // Value > max_range -> ROS2 range_driver maps to +inf

// --- Hiwonder 4-Channel Encoder Motor Driver (I2C 0x34) ---
// Power Isolation: Power Hiwonder from its battery terminal and ESP32 via USB/5V.
//                  Share common GND + SDA (21) + SCL (22) only (do NOT tie 5V pins).
#define HIWONDER_I2C_ADDR           0x34
#define HIWONDER_MOTOR_TYPE         3       // 1=520, 2=310, 3=JGB37-520/TT code disc, 4=TT DC, 5=L-520
#define HIWONDER_ENCODER_POLARITY   0       // 0 or 1 (board-wide encoder polarity)
#define HIWONDER_USE_FIXED_PWM      0       // 1 = 0x1F open-loop PWM (-100..100), 0 = 0x33 fixed speed
#define HIWONDER_LEFT_CH            3       // M4 = index 3
#define HIWONDER_RIGHT_CH           2       // M3 = index 2
#define HIWONDER_REINIT_INTERVAL_MS 2000

#define MOTOR_LEFT_INVERT           0       // Set to 1 to reverse left motor direction
#define MOTOR_RIGHT_INVERT          0       // Set to 1 to reverse right motor direction
#define ENC_LEFT_INVERT             0       // Set to 1 if forward rotation decrements left ticks
#define ENC_RIGHT_INVERT            0       // Set to 1 if forward rotation decrements right ticks
#define MOTOR_DUTY_DEADBAND         0.01f   // Duties with |duty| < deadband -> stop

// --- Interactive Bench Test Settings (used when FW_MODE_BENCH_TEST == 1) ---
#define BENCH_PRINT_PERIOD_MS       200     // 5 Hz live sensor printout
#define BENCH_MOTOR_TIMEOUT_MS      3000    // Auto-stop motors after 3 s without new key
#define BENCH_TEST_DUTY             0.40f   // Default 40% duty for w/x/a/d/l/k motor tests
