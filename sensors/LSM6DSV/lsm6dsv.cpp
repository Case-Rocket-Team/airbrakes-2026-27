#include "lsm6dsv.hpp"
#include <Arduino.h>
#include <SPI.h>

// SPI
#define LSM6DSV_SPI_READ         0x80   // top bit set == read

// Registers
#define LSM6DSV_REG_INT1_CTRL    0x0D   // INT1 pin events
#define LSM6DSV_REG_WHO_AM_I     0x0F   // chip ID
#define LSM6DSV_REG_CTRL1        0x10   // accel rate + mode
#define LSM6DSV_REG_CTRL2        0x11   // gyro rate + mode
#define LSM6DSV_REG_CTRL3        0x12   // reset
#define LSM6DSV_REG_CTRL4        0x13   // data-ready pulse mode
#define LSM6DSV_REG_CTRL6        0x15   // gyro range
#define LSM6DSV_REG_CTRL8        0x17   // accel range
#define LSM6DSV_REG_STATUS       0x1E   // new-data flags
#define LSM6DSV_REG_OUTX_L_G     0x22   // gyro + accel data (12 bytes)

// Register values
#define LSM6DSV_WHO_AM_I_VAL     0x70
#define LSM6DSV_SW_RESET         0x01   // CTRL3
#define LSM6DSV_DRDY_PULSED      0x02   // CTRL4: short pulse for every sample
#define LSM6DSV_INT1_DRDY_XL     0x01   // INT1_CTRL: accel data ready
#define LSM6DSV_STATUS_DRDY      0x03   // STATUS: bit 0 = accel, bit 1 = gyro

// Output data rates
#define LSM6DSV_ACCEL_ODR_120HZ  0x06   // CTRL1
#define LSM6DSV_GYRO_ODR_120HZ   0x06   // CTRL2

// Ranges (each scale must match its range)
#define LSM6DSV_ACCEL_32G        0x03       // CTRL8: ±32 g (LSM6DSV32X; ±16 g on the plain LSM6DSV)
#define ACCEL_G_PER_LSB          0.000976f
#define LSM6DSV_GYRO_2000DPS     0x04       // CTRL6: ±2000 dps
#define GYRO_DPS_PER_LSB         0.07f

// Driver settings
#define WHOAMI_ATTEMPTS          10

static const SPISettings spi_settings(8000000, MSBFIRST, SPI_MODE0);

static uint8_t cs_pin = 0;
static uint8_t irq_pin = LSM6DSV_NO_INT;

static volatile bool drdy = false;
static volatile uint32_t drdy_time_us = 0;

static void lsm6dsv_isr(void) {
    drdy_time_us = micros();
    drdy = true;
}

static void read_regs(uint8_t reg, uint8_t *buf, size_t len) {
    SPI.beginTransaction(spi_settings);
    digitalWrite(cs_pin, LOW);

    SPI.transfer(reg | LSM6DSV_SPI_READ);

    for (size_t i = 0; i < len; i++) {
        buf[i] = SPI.transfer(0x00);
    }

    digitalWrite(cs_pin, HIGH);
    SPI.endTransaction();
}

static uint8_t read_reg(uint8_t reg) {
    uint8_t value = 0;
    read_regs(reg, &value, 1);
    return value;
}

static void write_reg(uint8_t reg, uint8_t val) {
    SPI.beginTransaction(spi_settings);
    digitalWrite(cs_pin, LOW);

    SPI.transfer(reg);
    SPI.transfer(val);

    digitalWrite(cs_pin, HIGH);
    SPI.endTransaction();
}

static bool write_reg_checked(uint8_t reg, uint8_t val) {
    write_reg(reg, val);
    return read_reg(reg) == val;
}

bool lsm6dsv_init(uint8_t pin, uint8_t int_pin) {
    cs_pin = pin;
    pinMode(cs_pin, OUTPUT);
    digitalWrite(cs_pin, HIGH);
    SPI.begin();

    bool found = false;
    for (int i = 0; i < WHOAMI_ATTEMPTS; i++) {
        if (read_reg(LSM6DSV_REG_WHO_AM_I) == LSM6DSV_WHO_AM_I_VAL) {
            found = true;
            break;
        }
        delay(10);
    }

    if (!found) return false;

    // software reset
    write_reg(LSM6DSV_REG_CTRL3, LSM6DSV_SW_RESET);
    delay(10);

    irq_pin = int_pin;
    if (irq_pin != LSM6DSV_NO_INT) {
        drdy = false;
        pinMode(irq_pin, INPUT);
        attachInterrupt(digitalPinToInterrupt(irq_pin), lsm6dsv_isr, RISING);

        // Unable to setup interrupts
        if (!write_reg_checked(LSM6DSV_REG_CTRL4, LSM6DSV_DRDY_PULSED)) return false;
        if (!write_reg_checked(LSM6DSV_REG_INT1_CTRL, LSM6DSV_INT1_DRDY_XL)) return false;
    }

    return write_reg_checked(LSM6DSV_REG_CTRL6, LSM6DSV_GYRO_2000DPS)
        && write_reg_checked(LSM6DSV_REG_CTRL8, LSM6DSV_ACCEL_32G)
        && write_reg_checked(LSM6DSV_REG_CTRL1, LSM6DSV_ACCEL_ODR_120HZ)
        && write_reg_checked(LSM6DSV_REG_CTRL2, LSM6DSV_GYRO_ODR_120HZ);
}

/*
 * buf[0..5] gyro X, Y, Z (0x22-0x27)
 * buf[6..11] accel X, Y, Z (0x28-0x2D)
 */
lsm6dsv_data lsm6dsv_read(void) {
    lsm6dsv_data data = {};
    uint8_t buf[12] = {0}; // six int16_t (6 * 2 = 12)

    if (irq_pin == LSM6DSV_NO_INT) {
        data.time_us = micros();
    } else {
        drdy = false;
        data.time_us = drdy_time_us;
    }

    read_regs(LSM6DSV_REG_OUTX_L_G, buf, sizeof(buf));

    for (int i = 0; i < 3; i++) {
        int16_t gyro = (int16_t)(buf[2*i + 1] << 8 | buf[2*i]);
        data.gyro_dps[i] = gyro * GYRO_DPS_PER_LSB;

        int16_t accel = (int16_t)(buf[2*i + 7] << 8 | buf[2*i + 6]);
        data.accel_g[i] = accel * ACCEL_G_PER_LSB;

        if (abs(gyro) > 32700 || abs(accel) > 32700) data.clipped = true;
    }

    return data;
}

static uint8_t get_status(void) {
    return read_reg(LSM6DSV_REG_STATUS);
}

bool lsm6dsv_data_ready(void) {
    if (irq_pin == LSM6DSV_NO_INT) {
        return (get_status() & LSM6DSV_STATUS_DRDY) == LSM6DSV_STATUS_DRDY;
    } else return drdy;
}
