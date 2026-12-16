#pragma once

#include <stdint.h>

#define LSM6DSV_NO_INT 0xFF

struct lsm6dsv_data {
    float accel_g[3] = {0}; // x, y, z
    float gyro_dps[3] = {0}; // x, y, z
    uint32_t time_us = 0;
    bool clipped = false; // true if any accel or gyro axis was at the limit of its range
};

bool lsm6dsv_init(uint8_t pin, uint8_t int_pin = LSM6DSV_NO_INT);
bool lsm6dsv_data_ready(void);
lsm6dsv_data lsm6dsv_read(void);
