#include "lsm6dsv.hpp"
#include <Arduino.h>
#include <SPI.h>

#define LSM6DSV_SPI_READ 0x80
#define LSM6DSV_REG_WHO_AM_I 0x0F
#define LSM6DSV_WHO_AM_I_VAL 0x70
#define LSM6DSV_REG_CTRL1 0x10 // accel rate + mode
#define LSM6DSV_REG_CTRL2 0x11 // gyro rate + mode
#define LSM6DSV_REG_CTRL3 0x12 // reset
#define LSM6DSV_REG_CTRL6 0x15 // gyro range
#define LSM6DSV_REG_CTRL8 0x17 // accel range

#define LSM6DSV_REG_OUTX_L_G 0x22

#define LSM6DSV_ACCEL_16G 0x03
#define ACCEL_G_PER_LSB 0.000488f // ±16 g range
#define LSM6DSV_GYRO_2000DPS 0x04
#define GYRO_DPS_PER_LSB 0.07f // ±2000 dps range

#define LSM6DSV_SW_RESET 0x01
#define LSM6DSV_ACCEL_ODR_120HZ 0x06
#define LSM6DSV_GYRO_ODR_120HZ 0x06

#define WHOAMI_ATTEMPTS 10

static const SPISettings spi_settings(8000000, MSBFIRST, SPI_MODE0);
static uint8_t cs_pin;

static void imu_read_regs(uint8_t reg, uint8_t *buf, size_t len) {
    SPI.beginTransaction(spi_settings);
    digitalWrite(cs_pin, LOW);

    SPI.transfer(reg | LSM6DSV_SPI_READ);

    for (size_t i = 0; i < len; i++) {
        buf[i] = SPI.transfer(0x00);
    }

    digitalWrite(cs_pin, HIGH);
    SPI.endTransaction();
}

static uint8_t imu_read_reg(uint8_t reg) {
    uint8_t value = 0;
    imu_read_regs(reg, &value, 1);
    return value;
}

static void imu_write_reg(uint8_t reg, uint8_t val) {
    SPI.beginTransaction(spi_settings);
    digitalWrite(cs_pin, LOW);

    SPI.transfer(reg);
    SPI.transfer(val);

    digitalWrite(cs_pin, HIGH);
    SPI.endTransaction();
}

static bool imu_write_reg_checked(uint8_t reg, uint8_t val) {
    imu_write_reg(reg, val);
    return imu_read_reg(reg) == val;
}

bool lsm6dsv_init(uint8_t pin) {
    cs_pin = pin;
    pinMode(cs_pin, OUTPUT);
    digitalWrite(cs_pin, HIGH);
    SPI.begin();

    bool found = false;
    for (int i = 0; i < WHOAMI_ATTEMPTS; i++) {
        if (imu_read_reg(LSM6DSV_REG_WHO_AM_I) == LSM6DSV_WHO_AM_I_VAL) {
            found = true;
            break;
        }
        delay(10);
    }

    if (!found) return false;

    // software reset
    imu_write_reg(LSM6DSV_REG_CTRL3, LSM6DSV_SW_RESET);
    delay(10);

    return imu_write_reg_checked(LSM6DSV_REG_CTRL6, LSM6DSV_GYRO_2000DPS)
        && imu_write_reg_checked(LSM6DSV_REG_CTRL8, LSM6DSV_ACCEL_16G)
        && imu_write_reg_checked(LSM6DSV_REG_CTRL1, LSM6DSV_ACCEL_ODR_120HZ)
        && imu_write_reg_checked(LSM6DSV_REG_CTRL2, LSM6DSV_GYRO_ODR_120HZ);
}
/*
 * buf[0..5] gyro X, Y, Z (0x22-0x27)
 * buf[6..11] accel X, Y, Z (0x28-0x2D)
 */
lsm6dsv_data lsm6dsv_read(void) {
    lsm6dsv_data data;
    uint8_t buf[12]; // six int16_t (6 * 2 = 12)

    data.time_us = micros();
    imu_read_regs(LSM6DSV_REG_OUTX_L_G, buf, sizeof(buf));

    for (int i = 0; i < 3; i++) {
        int16_t gyro = (int16_t)(buf[2*i + 1] << 8 | buf[2*i]);
        data.gyro_dps[i] = gyro * GYRO_DPS_PER_LSB;

        int16_t accel = (int16_t)(buf[2*i + 7] << 8 | buf[2*i + 6]);
        data.accel_g[i] = accel * ACCEL_G_PER_LSB;
    }

    return data;
}
