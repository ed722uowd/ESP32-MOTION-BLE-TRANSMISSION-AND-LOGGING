#include <stdint.h>
#include <Wire.h>
#include <esp_log.h>
#include <Arduino.h>

#include "imu.h"

#include "config.h"
#include "types.h"
#include "ring_buffer.h"
#include "jitter.h"

static const char *TAG = "IMU";

// MPU-6050 I2C address
static const uint8_t MPU_ADDR = 0x68;

// ── Register map ──────────────────────────────────────────────────────────────
static const uint8_t REG_ACCEL_XOUT_H   = 0x3B;
static const uint8_t REG_GYRO_XOUT_H    = 0x43;
static const uint8_t REG_PWR_MGMT_1     = 0x6B;
static const uint8_t REG_DLPF_CFG       = 0x1A;
static const uint8_t REG_GYRO_CFG       = 0x1B;
static const uint8_t REG_ACCEL_CFG      = 0x1C;

// ── I2C helpers ───────────────────────────────────────────────────────────────
bool mpu_write_register(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool mpu_read_registers(uint8_t reg_start, uint8_t *buf, uint8_t len)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg_start);
    if (Wire.endTransmission() != 0) return false;

    Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)len);
    if (Wire.available() < len) return false;

    for (uint8_t i = 0; i < len; i++)
        buf[i] = Wire.read();
    return true;
}

// ── MPU-6050 initialisation ────────────────────────────────────────────────────
bool init_mpu()
{
    // Wake up (clear sleep bit in PWR_MGMT_1)
    if (!mpu_write_register(REG_PWR_MGMT_1, 0x00)) {
        ESP_LOGE(TAG, "Failed to wake MPU-6055");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    // Set accelerometer range to ±4 g (0x08)
    if (!mpu_write_register(REG_ACCEL_CFG, 0x08)) {
        ESP_LOGE(TAG, "Failed to set accel range");
        return false;
    }

    // Set gyroscope range to ±500 °/s (0x08)
    if (!mpu_write_register(REG_GYRO_CFG, 0x08)) {
        ESP_LOGE(TAG, "Failed to set gyro range");
        return false;
    }

    // Set digital low-pass filter to ~44 Hz (DLPF_CFG = 0x03)
    if (!mpu_write_register(REG_DLPF_CFG, 0x03)) {
        ESP_LOGE(TAG, "Failed to set DLPF");
        return false;
    }

    // Verify by reading back WHO_AM_I register (should be 0x68)
    uint8_t who_am_i;
    if (!mpu_read_registers(0x75, &who_am_i, 1)) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I");
        return false;
    }
    if (who_am_i != 0x70) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: got 0x%02X, expected 0x68", who_am_i);
        return false;
    }

    ESP_LOGI(TAG, "MPU-6050 initialised OK (WHO_AM_I=0x%02X)", who_am_i);
    return true;
}

// ── Read 6-axis motion data ────────────────────────────────────────────────────
bool read_imu(int16_t *ax, int16_t *ay, int16_t *az,
                     int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];
    if (!mpu_read_registers(REG_ACCEL_XOUT_H, buf, 6))
        return false;

    // Big-endian (MSB first) int16
    *ax = (int16_t)((buf[0] << 8) | buf[1]) - accel_bias_x;
    *ay = (int16_t)((buf[2] << 8) | buf[3]) - accel_bias_y;
    *az = (int16_t)((buf[4] << 8) | buf[5]) - accel_bias_z;
    
    if (!mpu_read_registers(REG_GYRO_XOUT_H, buf, 6))
        return false;

    *gx = (int16_t)((buf[0] << 8) | buf[1]) - gyro_bias_x;
    *gy = (int16_t)((buf[2] << 8) | buf[3]) - gyro_bias_y;
    *gz = (int16_t)((buf[4] << 8) | buf[5]) - gyro_bias_z;
    return true;
}