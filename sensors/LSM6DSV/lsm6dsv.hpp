#pragma once

#include <stdint.h>

struct lsm6dsv_data {
    float accel_g[3]; // x, y, z
    float gyro_dps[3]; // x, y, z
    uint32_t time_us;
};

bool lsm6dsv_init(uint8_t pin); 

lsm6dsv_data lsm6dsv_read(void);