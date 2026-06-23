#pragma once

#include <stdint.h>



bool mpu_write_register(uint8_t reg, uint8_t val);
bool mpu_read_registers(uint8_t reg_start, uint8_t *buf, uint8_t len);
bool init_mpu();
bool read_imu(int16_t *ax, int16_t *ay, int16_t *az,
                     int16_t *gx, int16_t *gy, int16_t *gz);
