// Rotating multizone ToF head.
//
//   VL53L5CX (4x4 zones @ 60 Hz)  --I2C1-->  ESP32-S3
//   AS5600 magnetic encoder (head angle, 12-bit absolute) on the same I2C1 bus
//   N20 gearmotor via DRV8833 (two PWM inputs) sweeps the head +/-135 deg
//
// The head sweeps back and forth (no slip ring: the cable only ever winds
// +/-135 deg). Each ranging frame is stamped with the head angle and the
// ESP timestamp at the *middle* of its integration window, then sent to the
// dock on UDP port 5010. The dock does all geometry (tilt, zone beams, pose).
#include <Arduino.h>
#include <Wire.h>
#include <WiFiUdp.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "protocol.h"

static constexpr uint8_t PIN_I2C1_SDA   = 38;
static constexpr uint8_t PIN_I2C1_SCL   = 39;
static constexpr uint8_t PIN_HEAD_IN1   = 40;  // DRV8833 AIN1
static constexpr uint8_t PIN_HEAD_IN2   = 41;  // DRV8833 AIN2
static constexpr uint32_t HEAD_PWM_HZ  = 20000;  // DRV8833 PWM (max 50 kHz)
static constexpr uint8_t PIN_TOF_LPN    = 42;  // VL53L5CX LPn (low = sensor off)
static constexpr uint8_t AS5600_ADDR    = 0x36;
static constexpr uint16_t TOF_UDP_PORT  = 5010;

static constexpr float SWEEP_LIMIT_DEG  = 135.0f;
static constexpr float SWEEP_RATE_DPS   = 180.0f;
static constexpr float HEAD_KP          = 0.012f;   // PWM fraction per deg/s of rate error
static constexpr float HEAD_KF          = 0.0035f;  // feed-forward PWM fraction per deg/s
static constexpr int   TOF_RATE_HZ      = 60;
static constexpr int   TOF_RESOLUTION   = 16;       // 4x4; use 64 for 8x8 @ 15 Hz

// Set once on the bench: raw AS5600 reading (0..4095) when the head looks straight ahead.
static constexpr uint16_t AS5600_ZERO_RAW = 0;
static constexpr int8_t   AS5600_DIR      = 1;      // -1 if CCW head motion decreases the reading

static TwoWire s_i2c1 = TwoWire(1);
static SparkFun_VL53L5CX s_tof;
static VL53L5CX_ResultsData s_res;
static WiFiUDP s_udp;
static IPAddress s_dock;
static uint32_t s_seq = 0;
static bool s_ok = false;

static volatile float s_head_deg = 0.0f;
static float s_prev_deg = 0.0f;
static int8_t s_dir = 1;

static float as5600_read_deg() {
    s_i2c1.beginTransmission(AS5600_ADDR);
    s_i2c1.write(0x0C);  // RAW ANGLE
    if (s_i2c1.endTransmission(false) != 0) return s_head_deg;
    s_i2c1.requestFrom(AS5600_ADDR, static_cast<uint8_t>(2));
    if (s_i2c1.available() < 2) return s_head_deg;
    uint16_t raw = ((s_i2c1.read() & 0x0F) << 8) | s_i2c1.read();
    int32_t d = static_cast<int32_t>(raw) - AS5600_ZERO_RAW;
    float deg = AS5600_DIR * d * (360.0f / 4096.0f);
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

static void head_drive(float u) {  // u in [-1, 1]
    u = constrain(u, -1.0f, 1.0f);
    int pwm = static_cast<int>(fabsf(u) * 255.0f);
    // DRV8833 slow-decay drive: one input PWM-low, the other held high
    if (u >= 0) { analogWrite(PIN_HEAD_IN1, 255); analogWrite(PIN_HEAD_IN2, 255 - pwm); }
    else        { analogWrite(PIN_HEAD_IN1, 255 - pwm); analogWrite(PIN_HEAD_IN2, 255); }
}

// 500 Hz: read the encoder, reverse at the limits, PI-free rate loop with feed-forward.
static void head_task(void*) {
    TickType_t last = xTaskGetTickCount();
    s_prev_deg = as5600_read_deg();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(2));
        float deg = as5600_read_deg();
        float rate = (deg - s_prev_deg) / 0.002f;
        s_prev_deg = deg;
        s_head_deg = deg;
        if (deg >= SWEEP_LIMIT_DEG) s_dir = -1;
        else if (deg <= -SWEEP_LIMIT_DEG) s_dir = 1;
        if (!s_ok) { head_drive(0); continue; }
        float target = s_dir * SWEEP_RATE_DPS;
        head_drive(HEAD_KF * target + HEAD_KP * (target - rate));
    }
}

static void tof_task(void*) {
    static uint8_t buf[sizeof(ToFFrameHeader) + TOF_MAX_ZONES * 2 + 1];
    const uint64_t half_window_us = 1000000ULL / (2 * TOF_RATE_HZ);
    float prev_angle = s_head_deg;
    for (;;) {
        if (!s_ok || !s_tof.isDataReady()) { vTaskDelay(pdMS_TO_TICKS(2)); continue; }
        uint64_t t_ready = static_cast<uint64_t>(esp_timer_get_time());
        float a_now = s_head_deg;
        if (!s_tof.getRangingData(&s_res)) continue;
        // Head angle at mid-integration ~ mean of the angle at the previous and this data-ready.
        float a_mid = 0.5f * (a_now + prev_angle);
        prev_angle = a_now;

        ToFFrameHeader h{};
        h.header = HDR_TOF;
        h.seq = ++s_seq;
        h.rover_timestamp_us = t_ready - half_window_us;
        h.angle_cdeg = static_cast<int16_t>(lroundf(a_mid * 100.0f));
        h.n_zones = TOF_RESOLUTION;
        memcpy(buf, &h, sizeof(h));
        size_t off = sizeof(h);
        for (int i = 0; i < TOF_RESOLUTION; ++i) {
            // target_status 5 = valid, 9 = valid with large pulse; anything else -> 0 (no target)
            uint8_t st = s_res.target_status[i];
            uint16_t mm = (st == 5 || st == 9) ? static_cast<uint16_t>(max<int16_t>(0, s_res.distance_mm[i])) : 0;
            memcpy(buf + off, &mm, 2);
            off += 2;
        }
        buf[off] = crc8_maxim(buf, off);
        off += 1;
        s_udp.beginPacket(s_dock, TOF_UDP_PORT);
        s_udp.write(buf, off);
        s_udp.endPacket();
    }
}

bool tof_head_init(const char* dock_ip) {
    s_dock.fromString(dock_ip);
    s_udp.begin(TOF_UDP_PORT);
    pinMode(PIN_HEAD_IN1, OUTPUT);
    pinMode(PIN_HEAD_IN2, OUTPUT);
    // 20 kHz PWM: the N20's L/R is 0.125 ms, so the core's 1 kHz default gives ~20x the current ripple
    // and an audible whine (hardware/tof_head/spice/head_motor.cir: 70 mA p-p at 20 kHz, d = 0.5).
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    analogWriteFrequency(PIN_HEAD_IN1, HEAD_PWM_HZ);
    analogWriteFrequency(PIN_HEAD_IN2, HEAD_PWM_HZ);
#else
    analogWriteFrequency(HEAD_PWM_HZ);   // core 2.x: one setting for all analogWrite pins (TB6612 is fine to 100 kHz)
#endif
    head_drive(0);
    pinMode(PIN_TOF_LPN, OUTPUT);
    digitalWrite(PIN_TOF_LPN, HIGH);
    s_i2c1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 1000000);  // VL53L5CX firmware upload wants 1 MHz

    s_ok = s_tof.begin(0x29, s_i2c1)       // uploads ~90 KB sensor firmware, takes ~3-10 s
        && s_tof.setResolution(TOF_RESOLUTION)
        && s_tof.setRangingFrequency(TOF_RATE_HZ)
        && s_tof.startRanging();
    if (!s_ok) {
        Serial.println("[tof] VL53L5CX init failed; head parked");
    }
    xTaskCreatePinnedToCore(head_task, "tof_head", 4096, nullptr, 2, nullptr, 1);
    xTaskCreatePinnedToCore(tof_task, "tof_read", 6144, nullptr, 2, nullptr, 0);
    return s_ok;
}

void tof_head_stop() {
    s_ok = false;
    head_drive(0);
}
