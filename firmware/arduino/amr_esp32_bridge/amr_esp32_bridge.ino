// =============================================================================
// AMR-LNS ESP32 Sensor & Motor Bridge Firmware
//
// Hardware Configuration:
//   - HC-SR04 Ultrasonic:          Trig = GPIO 32, Echo = GPIO 35 (input-only, 3.3V divider)
//   - MPU6050 IMU (I2C0 0x68):     SDA = GPIO 21, SCL = GPIO 22
//   - Hiwonder 4-Ch Driver (I2C1 0x34): SDA = GPIO 25, SCL = GPIO 26 (M4=Left, M3=Right + Encoders)
//   - Raspberry Pi 4 UART0:        TX = GPIO 1, RX = GPIO 3 (115200 8N1)
//
// Operating Modes (set FW_MODE_BENCH_TEST in config.h):
//   - FW_MODE_BENCH_TEST = 1: Interactive USB Serial Monitor test menu
//   - FW_MODE_BENCH_TEST = 0: Pi 4 binary UART telemetry & motor command bridge
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "protocol.h"

namespace {

// -----------------------------------------------------------------------------
// 1. MPU6050 IMU (Direct I2C register driver — SI units: m/s^2, rad/s)
// -----------------------------------------------------------------------------
constexpr uint8_t MPU_REG_CONFIG = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_REG_WHO_AM_I = 0x75;

// +/-4 g -> 8192 LSB/g; +/-500 deg/s -> 65.5 LSB/(deg/s)
constexpr float ACCEL_LSB_TO_MS2 = 9.80665f / 8192.0f;
constexpr float GYRO_LSB_TO_RADS = (static_cast<float>(DEG_TO_RAD)) / 65.5f;

bool g_imu_ok = false;
uint32_t g_last_imu_init_ms = 0;

bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool mpuInit() {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU_REG_WHO_AM_I);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(static_cast<uint8_t>(MPU6050_ADDR), static_cast<uint8_t>(1)) != 1) {
        return false;
    }
    const uint8_t who = Wire.read();
    if (who == 0x00 || who == 0xFF) {
        return false;
    }

    // Wake up, enable DLPF (~44 Hz), set +/-500 deg/s gyro and +/-4 g accel.
    if (!mpuWriteReg(MPU_REG_PWR_MGMT_1, 0x00)) return false;
    delay(10);
    if (!mpuWriteReg(MPU_REG_CONFIG, 0x03)) return false;
    if (!mpuWriteReg(MPU_REG_GYRO_CONFIG, 0x08)) return false;
    if (!mpuWriteReg(MPU_REG_ACCEL_CONFIG, 0x08)) return false;
    return true;
}

bool mpuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
    if (!g_imu_ok) {
        const uint32_t now_ms = millis();
        if (now_ms - g_last_imu_init_ms >= IMU_REINIT_INTERVAL_MS) {
            g_last_imu_init_ms = now_ms;
            g_imu_ok = mpuInit();
        }
        if (!g_imu_ok) {
            ax = ay = az = 0.0f;
            gx = gy = gz = 0.0f;
            return false;
        }
    }

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU_REG_ACCEL_XOUT_H);
    if (Wire.endTransmission(false) != 0) {
        g_imu_ok = false;
        ax = ay = az = gx = gy = gz = 0.0f;
        return false;
    }

    constexpr uint8_t kBurstLen = 14;
    if (Wire.requestFrom(static_cast<uint8_t>(MPU6050_ADDR), kBurstLen) != kBurstLen) {
        g_imu_ok = false;
        ax = ay = az = gx = gy = gz = 0.0f;
        return false;
    }

    auto readInt16 = []() -> int16_t {
        const uint8_t hi = Wire.read();
        const uint8_t lo = Wire.read();
        return static_cast<int16_t>((hi << 8) | lo);
    };

    const int16_t raw_ax = readInt16();
    const int16_t raw_ay = readInt16();
    const int16_t raw_az = readInt16();
    (void)readInt16(); // temperature (unused)
    const int16_t raw_gx = readInt16();
    const int16_t raw_gy = readInt16();
    const int16_t raw_gz = readInt16();

    ax = static_cast<float>(raw_ax) * ACCEL_LSB_TO_MS2;
    ay = static_cast<float>(raw_ay) * ACCEL_LSB_TO_MS2;
    az = static_cast<float>(raw_az) * ACCEL_LSB_TO_MS2;
    gx = static_cast<float>(raw_gx) * GYRO_LSB_TO_RADS;
    gy = static_cast<float>(raw_gy) * GYRO_LSB_TO_RADS;
    gz = static_cast<float>(raw_gz) * GYRO_LSB_TO_RADS;
    return true;
}

// -----------------------------------------------------------------------------
// 2. HC-SR04 Ultrasonic Rangefinder (Non-blocking ISR measurement)
//    Trig = GPIO 32 (output), Echo = GPIO 35 (input-only)
// -----------------------------------------------------------------------------
portMUX_TYPE g_us_mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t g_us_echo_start_us = 0;
volatile uint32_t g_us_echo_dur_us = 0;
volatile bool g_us_echo_active = false;
volatile bool g_us_echo_ready = false;

uint32_t g_us_last_trig_ms = 0;
uint32_t g_us_trig_time_us = 0;
bool g_us_waiting_echo = false;
float g_last_distance_m = ULTRASONIC_OOR_M;

void IRAM_ATTR isrUltrasonicEcho() {
    const uint32_t now_us = micros();
    if (digitalRead(PIN_US_ECHO) == HIGH) {
        portENTER_CRITICAL_ISR(&g_us_mux);
        g_us_echo_start_us = now_us;
        g_us_echo_active = true;
        portEXIT_CRITICAL_ISR(&g_us_mux);
    } else {
        portENTER_CRITICAL_ISR(&g_us_mux);
        if (g_us_echo_active) {
            g_us_echo_dur_us = now_us - g_us_echo_start_us;
            g_us_echo_active = false;
            g_us_echo_ready = true;
        }
        portEXIT_CRITICAL_ISR(&g_us_mux);
    }
}

void ultrasonicInit() {
    pinMode(PIN_US_TRIG, OUTPUT);
    digitalWrite(PIN_US_TRIG, LOW);
    pinMode(PIN_US_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), isrUltrasonicEcho, CHANGE);
}

void ultrasonicUpdate(uint32_t now_ms) {
    bool ready = false;
    uint32_t dur_us = 0;

    portENTER_CRITICAL(&g_us_mux);
    if (g_us_echo_ready) {
        ready = true;
        dur_us = g_us_echo_dur_us;
        g_us_echo_ready = false;
    }
    portEXIT_CRITICAL(&g_us_mux);

    if (ready) {
        g_us_waiting_echo = false;
        if (dur_us == 0 || dur_us > ULTRASONIC_TIMEOUT_US) {
            g_last_distance_m = ULTRASONIC_OOR_M;
        } else {
            // Speed of sound ~343 m/s -> 0.000343 m/us, round-trip / 2
            const float dist_m = static_cast<float>(dur_us) * 0.0001715f;
            if (dist_m > ULTRASONIC_MAX_RANGE_M) {
                g_last_distance_m = ULTRASONIC_OOR_M;
            } else {
                g_last_distance_m = dist_m;
            }
        }
    } else if (g_us_waiting_echo && (micros() - g_us_trig_time_us > ULTRASONIC_TIMEOUT_US)) {
        g_us_waiting_echo = false;
        g_last_distance_m = ULTRASONIC_OOR_M;
    }

    if (now_ms - g_us_last_trig_ms >= ULTRASONIC_PERIOD_MS) {
        g_us_last_trig_ms = now_ms;
        portENTER_CRITICAL(&g_us_mux);
        g_us_echo_active = false;
        g_us_echo_ready = false;
        portEXIT_CRITICAL(&g_us_mux);

        digitalWrite(PIN_US_TRIG, LOW);
        delayMicroseconds(2);
        digitalWrite(PIN_US_TRIG, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_US_TRIG, LOW);

        g_us_trig_time_us = micros();
        g_us_waiting_echo = true;
    }
}

// -----------------------------------------------------------------------------
// 3. Hiwonder 4-Channel Encoder Motor Driver (I2C 0x34)
//    Channels: M4 = Left (index 3), M3 = Right (index 2) on Wire1 (SDA=25, SCL=26)
// -----------------------------------------------------------------------------
constexpr uint8_t HW_REG_ADC_BAT = 0x00;
constexpr uint8_t HW_REG_MOTOR_TYPE = 0x14;
constexpr uint8_t HW_REG_ENC_POLARITY = 0x15;
constexpr uint8_t HW_REG_FIXED_PWM = 0x1F;
constexpr uint8_t HW_REG_FIXED_SPEED = 0x33;
constexpr uint8_t HW_REG_ENCODER_TOTAL = 0x3C;

bool g_hw_ok = false;
uint32_t g_last_hw_init_ms = 0;
bool g_motors_active = false;
uint32_t g_last_cmd_ms = 0;
int32_t g_last_left_ticks = 0;
int32_t g_last_right_ticks = 0;

bool hiwonderWriteBytes(uint8_t reg, const uint8_t *data, size_t len) {
    Wire1.beginTransmission(static_cast<uint8_t>(HIWONDER_I2C_ADDR));
    Wire1.write(reg);
    for (size_t i = 0; i < len; ++i) {
        Wire1.write(data[i]);
    }
    return Wire1.endTransmission(true) == 0;
}

bool hiwonderReadBytes(uint8_t reg, uint8_t *buf, size_t len) {
    // Hiwonder's MCU I2C slave expects a full STOP before the read transaction.
    Wire1.beginTransmission(static_cast<uint8_t>(HIWONDER_I2C_ADDR));
    Wire1.write(reg);
    if (Wire1.endTransmission(true) != 0) {
        return false;
    }

    const uint8_t received = Wire1.requestFrom(
        static_cast<uint8_t>(HIWONDER_I2C_ADDR), static_cast<uint8_t>(len));
    if (received != len) {
        while (Wire1.available() > 0) {
            (void)Wire1.read();
        }
        return false;
    }

    for (size_t i = 0; i < len; ++i) {
        buf[i] = static_cast<uint8_t>(Wire1.read());
    }
    return true;
}

int8_t dutyToHiwonderCmd(float duty, bool invert) {
    if (!isfinite(duty)) {
        return 0;
    }
    if (duty > 1.0f) duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;
    if (fabsf(duty) < MOTOR_DUTY_DEADBAND) {
        return 0;
    }
    if (invert) {
        duty = -duty;
    }
    long scaled = lroundf(duty * 100.0f);
    if (scaled > 100L) scaled = 100L;
    if (scaled < -100L) scaled = -100L;
    return static_cast<int8_t>(scaled);
}

bool hiwonderWriteMotorArray(int8_t m0, int8_t m1, int8_t m2, int8_t m3) {
    const uint8_t raw[4] = {
        static_cast<uint8_t>(m0),
        static_cast<uint8_t>(m1),
        static_cast<uint8_t>(m2),
        static_cast<uint8_t>(m3),
    };
#if HIWONDER_USE_FIXED_PWM
    constexpr uint8_t kMotorReg = HW_REG_FIXED_PWM;
#else
    constexpr uint8_t kMotorReg = HW_REG_FIXED_SPEED;
#endif
    return hiwonderWriteBytes(kMotorReg, raw, sizeof(raw));
}

bool hiwonderInit() {
    const uint8_t motor_type = static_cast<uint8_t>(HIWONDER_MOTOR_TYPE);
    const uint8_t enc_pol = static_cast<uint8_t>(HIWONDER_ENCODER_POLARITY);

    if (!hiwonderWriteBytes(HW_REG_MOTOR_TYPE, &motor_type, 1)) {
        return false;
    }
    delay(5);
    if (!hiwonderWriteBytes(HW_REG_ENC_POLARITY, &enc_pol, 1)) {
        return false;
    }
    delay(5);
    if (!hiwonderWriteMotorArray(0, 0, 0, 0)) {
        return false;
    }
    return true;
}

bool hiwonderEnsureReady(uint32_t now_ms) {
    if (g_hw_ok) {
        return true;
    }
    if (now_ms - g_last_hw_init_ms >= HIWONDER_REINIT_INTERVAL_MS) {
        g_last_hw_init_ms = now_ms;
        g_hw_ok = hiwonderInit();
    }
    return g_hw_ok;
}

bool hiwonderSetMotors(float left_duty, float right_duty, uint32_t now_ms) {
    if (!hiwonderEnsureReady(now_ms)) {
        g_motors_active = false;
        return false;
    }

    int8_t cmds[4] = {0, 0, 0, 0};
    const int8_t left_cmd = dutyToHiwonderCmd(left_duty, MOTOR_LEFT_INVERT != 0);
    const int8_t right_cmd = dutyToHiwonderCmd(right_duty, MOTOR_RIGHT_INVERT != 0);

    cmds[HIWONDER_LEFT_CH] = left_cmd;
    cmds[HIWONDER_RIGHT_CH] = right_cmd;

    if (!hiwonderWriteMotorArray(cmds[0], cmds[1], cmds[2], cmds[3])) {
        g_hw_ok = false;
        g_motors_active = false;
        return false;
    }

    g_motors_active = (left_cmd != 0) || (right_cmd != 0);
    return true;
}

void stopMotors(uint32_t now_ms) {
    (void)hiwonderSetMotors(0.0f, 0.0f, now_ms);
    g_motors_active = false;
}

bool hiwonderReadEncoders(int32_t &left, int32_t &right, uint32_t now_ms) {
    if (!hiwonderEnsureReady(now_ms)) {
        left = g_last_left_ticks;
        right = g_last_right_ticks;
        return false;
    }

    uint8_t raw[16] = {0};
    if (!hiwonderReadBytes(HW_REG_ENCODER_TOTAL, raw, sizeof(raw))) {
        g_hw_ok = false;
        left = g_last_left_ticks;
        right = g_last_right_ticks;
        return false;
    }

    int32_t totals[4] = {0, 0, 0, 0};
    memcpy(totals, raw, sizeof(totals));

    int32_t l_ticks = totals[HIWONDER_LEFT_CH];
    int32_t r_ticks = totals[HIWONDER_RIGHT_CH];
#if ENC_LEFT_INVERT
    l_ticks = -l_ticks;
#endif
#if ENC_RIGHT_INVERT
    r_ticks = -r_ticks;
#endif

    g_last_left_ticks = l_ticks;
    g_last_right_ticks = r_ticks;
    left = l_ticks;
    right = r_ticks;
    return true;
}

#if FW_MODE_BENCH_TEST
// -----------------------------------------------------------------------------
// 4A. Interactive Bench Test Mode (USB Serial Monitor, 115200 baud)
// -----------------------------------------------------------------------------
bool g_bench_stream = false;
uint32_t g_last_bench_print_ms = 0;
char g_bench_line[64];
size_t g_bench_line_len = 0;

bool hiwonderResetEncoders(uint32_t now_ms) {
    if (!hiwonderEnsureReady(now_ms)) {
        return false;
    }
    const uint8_t zeros[16] = {0};
    if (!hiwonderWriteBytes(HW_REG_ENCODER_TOTAL, zeros, sizeof(zeros))) {
        g_hw_ok = false;
        return false;
    }
    g_last_left_ticks = 0;
    g_last_right_ticks = 0;
    return true;
}

bool hiwonderReadBatteryMv(uint16_t &mv, uint32_t now_ms) {
    if (!hiwonderEnsureReady(now_ms)) {
        mv = 0;
        return false;
    }
    uint8_t raw[2] = {0, 0};
    if (!hiwonderReadBytes(HW_REG_ADC_BAT, raw, sizeof(raw))) {
        g_hw_ok = false;
        mv = 0;
        return false;
    }
    mv = static_cast<uint16_t>(raw[0] | (static_cast<uint16_t>(raw[1]) << 8));
    return true;
}

void printI2cScan() {
    Serial.printf("\n[I2C] Scanning SDA=%d, SCL=%d @ %lu Hz...\n",
                  PIN_I2C_SDA, PIN_I2C_SCL, static_cast<unsigned long>(I2C_CLOCK_HZ));
    int count = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission(true) == 0) {
            const char *tag = "";
            if (addr == MPU6050_ADDR) {
                tag = "  <-- MPU6050 IMU";
            } else if (addr == HIWONDER_I2C_ADDR) {
                tag = "  <-- Hiwonder Motor Driver";
            }
            Serial.printf("  Found 0x%02X%s\n", addr, tag);
            ++count;
        }
    }
    if (count == 0) {
        Serial.println("  No I2C0 devices found! Check SDA(21), SCL(22), GND, and power.");
    } else {
        Serial.printf("  Total I2C0 devices: %d\n", count);
    }

    Serial.printf("\n[I2C1] Scanning SDA=%d, SCL=%d @ %lu Hz...\n",
                  PIN_HW_SDA, PIN_HW_SCL, static_cast<unsigned long>(I2C_CLOCK_HZ));
    int count1 = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        Wire1.beginTransmission(addr);
        if (Wire1.endTransmission(true) == 0) {
            Serial.printf("  Found 0x%02X%s\n", addr,
                          (addr == HIWONDER_I2C_ADDR) ? "  <-- Hiwonder Motor Driver" : "");
            ++count1;
        }
    }
    if (count1 == 0) {
        Serial.println("  No I2C1 devices found! Check SDA(25), SCL(26), GND, and power.");
    } else {
        Serial.printf("  Total I2C1 devices: %d\n", count1);
    }
}

void printBenchMenu() {
    Serial.println("\n============================================================");
    Serial.println("  AMR-LNS ESP32 BENCH TEST MODE (115200 baud, Newline)");
    Serial.printf("  US: Trig=%d Echo=%d | I2C: SDA=%d SCL=%d | UART0: TX=%d RX=%d\n",
                  PIN_US_TRIG, PIN_US_ECHO, PIN_I2C_SDA, PIN_I2C_SCL,
                  PIN_UART_TX, PIN_UART_RX);
    Serial.printf("  Hiwonder 0x%02X: type=%d, mode=%s, L=M%d, R=M%d\n",
                  HIWONDER_I2C_ADDR, HIWONDER_MOTOR_TYPE,
                  HIWONDER_USE_FIXED_PWM ? "PWM(0x1F)" : "SPEED(0x33)",
                  HIWONDER_LEFT_CH + 1, HIWONDER_RIGHT_CH + 1);
    Serial.println("------------------------------------------------------------");
    Serial.println("  i         : Scan I2C bus & re-init MPU6050 + Hiwonder");
    Serial.println("  s         : Toggle live sensor stream (5 Hz)");
    Serial.println("  r         : Print one sensor snapshot");
    Serial.println("  z         : Zero Hiwonder encoder counts");
    Serial.println("  l / k     : Test Left motor / Right motor (+40% duty)");
    Serial.println("  w / x     : Drive Forward (+40%) / Reverse (-40%)");
    Serial.println("  a / d     : Spin Left / Spin Right (40%)");
    Serial.println("  m <L> <R> : Custom motor duty [-1.0 .. 1.0], e.g. m 0.3 -0.3");
    Serial.println("  0 / SPACE : STOP motors immediately");
    Serial.println("  h         : Show this help menu");
    Serial.printf("  (Safety: motors auto-stop after %u ms without new command)\n",
                  static_cast<unsigned int>(BENCH_MOTOR_TIMEOUT_MS));
    Serial.println("============================================================\n");
}

void printSensorSnapshot(uint32_t now_ms) {
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    int32_t left_ticks = 0, right_ticks = 0;
    uint16_t vbat_mv = 0;

    const bool imu_ok = mpuRead(ax, ay, az, gx, gy, gz);
    const bool enc_ok = hiwonderReadEncoders(left_ticks, right_ticks, now_ms);
    const bool bat_ok = hiwonderReadBatteryMv(vbat_mv, now_ms);

    Serial.printf("IMU[%s] a=(%6.2f,%6.2f,%6.2f) g=(%6.2f,%6.2f,%6.2f) | "
                  "US=%5.3fm | HW[%s] L=%ld R=%ld | Vbat=%s%.2fV\n",
                  imu_ok ? "OK" : "--", ax, ay, az, gx, gy, gz,
                  g_last_distance_m,
                  enc_ok ? "OK" : "--",
                  static_cast<long>(left_ticks), static_cast<long>(right_ticks),
                  bat_ok ? "" : "~",
                  static_cast<float>(vbat_mv) * 0.001f);
}

void benchDrive(float left_duty, float right_duty, const char *label, uint32_t now_ms) {
    g_last_cmd_ms = now_ms;
    const bool ok = hiwonderSetMotors(left_duty, right_duty, now_ms);
    Serial.printf("[MOTOR] %s (L=%.2f, R=%.2f) -> %s\n",
                  label, left_duty, right_duty, ok ? "OK" : "I2C FAIL (check 0x34)");
}

void handleBenchCommand(const char *line, uint32_t now_ms) {
    while (*line == ' ' || *line == '\t') {
        ++line;
    }

    // Empty line or '0' -> immediate STOP
    if (*line == '\0' || strcmp(line, "0") == 0) {
        stopMotors(now_ms);
        Serial.println("[MOTOR] STOP");
        return;
    }

    if (line[0] == 'm' || line[0] == 'M') {
        float l = 0.0f, r = 0.0f;
        if (sscanf(line + 1, "%f %f", &l, &r) == 2) {
            benchDrive(l, r, "CUSTOM", now_ms);
        } else {
            Serial.println("[ERR] Usage: m <left_duty> <right_duty>  (e.g. m 0.35 -0.35)");
        }
        return;
    }

    switch (line[0]) {
        case 'h':
        case 'H':
        case '?':
            printBenchMenu();
            break;

        case 'i':
        case 'I':
            printI2cScan();
            g_imu_ok = mpuInit();
            g_last_imu_init_ms = now_ms;
            g_hw_ok = hiwonderInit();
            g_last_hw_init_ms = now_ms;
            Serial.printf("[INIT] MPU6050(0x%02X)=%s | Hiwonder(0x%02X)=%s\n",
                          MPU6050_ADDR, g_imu_ok ? "OK" : "FAIL",
                          HIWONDER_I2C_ADDR, g_hw_ok ? "OK" : "FAIL");
            break;

        case 's':
        case 'S':
            g_bench_stream = !g_bench_stream;
            Serial.printf("[STREAM] Live sensor printout: %s\n",
                          g_bench_stream ? "ON" : "OFF");
            break;

        case 'r':
        case 'R':
            printSensorSnapshot(now_ms);
            break;

        case 'z':
        case 'Z':
            Serial.printf("[ENC] Reset -> %s\n",
                          hiwonderResetEncoders(now_ms) ? "OK" : "I2C FAIL");
            break;

        case 'w':
        case 'W':
            benchDrive(BENCH_TEST_DUTY, BENCH_TEST_DUTY, "FORWARD", now_ms);
            break;

        case 'x':
        case 'X':
            benchDrive(-BENCH_TEST_DUTY, -BENCH_TEST_DUTY, "REVERSE", now_ms);
            break;

        case 'a':
        case 'A':
            benchDrive(-BENCH_TEST_DUTY, BENCH_TEST_DUTY, "SPIN LEFT", now_ms);
            break;

        case 'd':
        case 'D':
            benchDrive(BENCH_TEST_DUTY, -BENCH_TEST_DUTY, "SPIN RIGHT", now_ms);
            break;

        case 'l':
        case 'L':
            benchDrive(BENCH_TEST_DUTY, 0.0f, "LEFT ONLY", now_ms);
            break;

        case 'k':
        case 'K':
            benchDrive(0.0f, BENCH_TEST_DUTY, "RIGHT ONLY", now_ms);
            break;

        default:
            Serial.printf("[ERR] Unknown command '%s'. Type 'h' for help.\n", line);
            break;
    }
}

void pollBenchSerial(uint32_t now_ms) {
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            g_bench_line[g_bench_line_len] = '\0';
            handleBenchCommand(g_bench_line, now_ms);
            g_bench_line_len = 0;
        } else if (g_bench_line_len < sizeof(g_bench_line) - 1) {
            g_bench_line[g_bench_line_len++] = c;
        } else {
            g_bench_line_len = 0;
        }
    }
}

#else
// -----------------------------------------------------------------------------
// 4B. Pi 4 UART Bridge Mode (Binary 0xAA 0x55 Telemetry + 0xBB 0x66 Commands)
// -----------------------------------------------------------------------------
void applyMotorCommand(const amr_proto::MotorCmdPayload &cmd, uint32_t now_ms) {
    const bool estop = (cmd.flags & amr_proto::CMD_FLAG_ESTOP) != 0;

    g_last_cmd_ms = now_ms;
    if (estop) {
        stopMotors(now_ms);
        return;
    }
    (void)hiwonderSetMotors(cmd.left_duty, cmd.right_duty, now_ms);
}

#if FRAME_FORMAT_ASCII_CSV
char g_rx_line[64];
size_t g_rx_line_len = 0;

void pollMotorCommands(uint32_t now_ms) {
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            g_rx_line[g_rx_line_len] = '\0';
            if (strncmp(g_rx_line, "CMD,", 4) == 0) {
                float left = 0.0f;
                float right = 0.0f;
                unsigned int flags = 0;
                const int parsed = sscanf(g_rx_line + 4, "%f,%f,%u", &left, &right, &flags);
                if (parsed >= 2) {
                    amr_proto::MotorCmdPayload cmd{};
                    cmd.left_duty = left;
                    cmd.right_duty = right;
                    cmd.flags = static_cast<uint8_t>(flags & 0xFFu);
                    applyMotorCommand(cmd, now_ms);
                }
            }
            g_rx_line_len = 0;
        } else if (g_rx_line_len < sizeof(g_rx_line) - 1) {
            g_rx_line[g_rx_line_len++] = c;
        } else {
            g_rx_line_len = 0; // overflow: drop malformed line
        }
    }
}
#else
enum class RxState : uint8_t {
    WAIT_HDR0,
    WAIT_HDR1,
    WAIT_VERSION,
    WAIT_LENGTH,
    READ_PAYLOAD,
};

RxState g_rx_state = RxState::WAIT_HDR0;
uint8_t g_rx_payload[sizeof(amr_proto::MotorCmdPayload)];
size_t g_rx_idx = 0;

void pollMotorCommands(uint32_t now_ms) {
    while (Serial.available() > 0) {
        const uint8_t b = static_cast<uint8_t>(Serial.read());
        switch (g_rx_state) {
            case RxState::WAIT_HDR0:
                if (b == amr_proto::CMD_HDR_0) {
                    g_rx_state = RxState::WAIT_HDR1;
                }
                break;

            case RxState::WAIT_HDR1:
                if (b == amr_proto::CMD_HDR_1) {
                    g_rx_state = RxState::WAIT_VERSION;
                } else if (b != amr_proto::CMD_HDR_0) {
                    g_rx_state = RxState::WAIT_HDR0;
                }
                break;

            case RxState::WAIT_VERSION:
                if (b == amr_proto::PROTOCOL_VERSION) {
                    g_rx_state = RxState::WAIT_LENGTH;
                } else {
                    g_rx_state = (b == amr_proto::CMD_HDR_0) ? RxState::WAIT_HDR1 : RxState::WAIT_HDR0;
                }
                break;

            case RxState::WAIT_LENGTH:
                if (b == sizeof(amr_proto::MotorCmdPayload)) {
                    g_rx_idx = 0;
                    g_rx_state = RxState::READ_PAYLOAD;
                } else {
                    g_rx_state = (b == amr_proto::CMD_HDR_0) ? RxState::WAIT_HDR1 : RxState::WAIT_HDR0;
                }
                break;

            case RxState::READ_PAYLOAD:
                g_rx_payload[g_rx_idx++] = b;
                if (g_rx_idx >= sizeof(amr_proto::MotorCmdPayload)) {
                    amr_proto::MotorCmdPayload cmd{};
                    memcpy(&cmd, g_rx_payload, sizeof(cmd));
                    applyMotorCommand(cmd, now_ms);
                    g_rx_state = RxState::WAIT_HDR0;
                }
                break;
        }
    }
}
#endif

uint32_t g_last_telem_ms = 0;

void sendTelemetry(uint32_t now_ms) {
    const uint32_t dt_raw = now_ms - g_last_telem_ms;
    g_last_telem_ms = now_ms;

    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    int32_t left_ticks = 0, right_ticks = 0;

    mpuRead(ax, ay, az, gx, gy, gz);
    hiwonderReadEncoders(left_ticks, right_ticks, now_ms);

    amr_proto::TelemetryPayload p{};
    p.ax = ax;
    p.ay = ay;
    p.az = az;
    p.gx = gx;
    p.gy = gy;
    p.gz = gz;
    p.distance_m = g_last_distance_m;
    p.left_ticks = left_ticks;
    p.right_ticks = right_ticks;
    p.dt_ms = (dt_raw > 65535UL) ? 65535u : static_cast<uint16_t>(dt_raw);

#if FRAME_FORMAT_ASCII_CSV
    Serial.printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%ld,%ld,%u\n",
                  p.ax, p.ay, p.az, p.gx, p.gy, p.gz, p.distance_m,
                  static_cast<long>(p.left_ticks), static_cast<long>(p.right_ticks),
                  static_cast<unsigned int>(p.dt_ms));
#else
    amr_proto::TelemetryFrame frame{};
    frame.hdr0 = amr_proto::TELEM_HDR_0;
    frame.hdr1 = amr_proto::TELEM_HDR_1;
    frame.version = amr_proto::PROTOCOL_VERSION;
    frame.payload_len = sizeof(amr_proto::TelemetryPayload);
    frame.payload = p;
    Serial.write(reinterpret_cast<const uint8_t *>(&frame), sizeof(frame));
#endif
}
#endif // FW_MODE_BENCH_TEST

} // namespace

// =============================================================================
// Arduino Entry Points
// =============================================================================
void setup() {
    Serial.begin(UART_BAUD_RATE);
    Wire.setTimeOut(50);
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    Wire1.setTimeOut(50);
    Wire1.begin(PIN_HW_SDA, PIN_HW_SCL, I2C_CLOCK_HZ);

    ultrasonicInit();

    const uint32_t now_ms = millis();
    g_imu_ok = mpuInit();
    g_last_imu_init_ms = now_ms;

    g_hw_ok = hiwonderInit();
    g_last_hw_init_ms = now_ms;
    g_last_cmd_ms = now_ms;

#if FW_MODE_BENCH_TEST
    delay(300);
    printBenchMenu();
    printI2cScan();
    Serial.printf("[INIT] MPU6050(0x%02X)=%s | Hiwonder(0x%02X)=%s\n\n",
                  MPU6050_ADDR, g_imu_ok ? "OK" : "FAIL",
                  HIWONDER_I2C_ADDR, g_hw_ok ? "OK" : "FAIL");
    g_last_bench_print_ms = millis();
#else
    g_last_telem_ms = now_ms;
#endif
}

void loop() {
    const uint32_t now_ms = millis();

    // Non-blocking ultrasonic trigger & echo processing (both modes)
    ultrasonicUpdate(now_ms);

#if FW_MODE_BENCH_TEST
    pollBenchSerial(now_ms);

    if (g_motors_active && (now_ms - g_last_cmd_ms > BENCH_MOTOR_TIMEOUT_MS)) {
        stopMotors(now_ms);
        Serial.println("[MOTOR] Auto-stop (bench safety timeout)");
    }

    if (g_bench_stream && (now_ms - g_last_bench_print_ms >= BENCH_PRINT_PERIOD_MS)) {
        g_last_bench_print_ms = now_ms;
        printSensorSnapshot(now_ms);
    }
#else
    // 1. Poll incoming motor commands from Pi 4
    pollMotorCommands(now_ms);

    // 2. Safety watchdog: stop motors if command stream times out
    if (g_motors_active && (now_ms - g_last_cmd_ms > CMD_TIMEOUT_MS)) {
        stopMotors(now_ms);
    }

    // 3. Periodic 50 Hz sensor telemetry transmission
    if (now_ms - g_last_telem_ms >= TELEMETRY_PERIOD_MS) {
        sendTelemetry(now_ms);
    }
#endif
}
