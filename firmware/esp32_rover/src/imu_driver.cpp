#include <Arduino.h>
#include <Wire.h>

static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr uint8_t PIN_I2C_SDA = 1;
static constexpr uint8_t PIN_I2C_SCL = 2;

void imu_init() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1
    Wire.write(0x00); // Wake up
    Wire.endTransmission();
}

void imu_read(float* out_gyro_z_rads, float* out_accel_z_ms2) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3F); // ACCEL_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, static_cast<uint8_t>(10), true);

    if (Wire.available() < 10) {
        *out_gyro_z_rads = 0.0f;
        *out_accel_z_ms2 = 9.81f;
        return;
    }
    int16_t az_raw = (Wire.read() << 8) | Wire.read();
    // Skip temp (2B), gx (2B), gy (2B)
    for (int i = 0; i < 6; ++i) Wire.read();
    int16_t gz_raw = (Wire.read() << 8) | Wire.read();

    *out_accel_z_ms2 = (static_cast<float>(az_raw) / 16384.0f) * 9.80665f;
    *out_gyro_z_rads = (static_cast<float>(gz_raw) / 131.0f) * (PI / 180.0f);
}
