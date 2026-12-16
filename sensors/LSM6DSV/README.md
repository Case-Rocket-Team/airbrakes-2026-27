# LSM6DSV32X SPI Driver

This folder contains a simple SPI driver for the LSM6DSV32X IMU.

## Usage

### Initialization

```cpp
bool lsm6dsv_init(uint8_t pin, uint8_t int_pin = LSM6DSV_NO_INT);
```

- `pin`: chip select pin
- `int_pin`: Teensy pin connected to the IMU's INT1 pin (optional)

Checks that the `WHO_AM_I` register (`0x0F`) reads `0x70`, resets the sensor,
and configures it for ±32 g, ±2000 dps, and 120 Hz. Returns `false` if the
sensor isn't found or a config setting can't be applied.

If `int_pin` is given, new samples are detected and timestamped with the
data-ready interrupt. Otherwise, the driver polls the status register.

### Reading data

```cpp
bool lsm6dsv_data_ready(void);
lsm6dsv_data lsm6dsv_read(void);
```

```cpp
struct lsm6dsv_data {
    float    accel_g[3];   // acceleration along x, y, z (g)
    float    gyro_dps[3];  // rotation rate around x, y, z (degrees per second)
    uint32_t time_us;      // sample time from the Teensy's micros()
    bool     clipped;      // true if any axis was at the limit of its range
};
```

### Example

```cpp
#include "lsm6dsv.hpp"

void setup() {
    Serial.begin(115200);
    if (!lsm6dsv_init(IMU_CS_PIN)) {
        Serial.println("IMU init failed");
        while (true) {}
    }
}

void loop() {
    if (lsm6dsv_data_ready()) {
        lsm6dsv_data imu = lsm6dsv_read();
        Serial.printf("accel z: %.2f g\n", imu.accel_g[2]);
    }
}
```

## Notes

- In polling mode, `time_us` is when the sample was read. In interrupt mode,
  it is when the sample became ready.

See the [datasheet](https://www.st.com/resource/en/datasheet/lsm6dsv32x.pdf) for
further info.