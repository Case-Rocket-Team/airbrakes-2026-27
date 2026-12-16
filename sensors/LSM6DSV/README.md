# LSM6DSV SPI Driver

This folder contains a simple SPI driver for the LSM6DSV IMU.


## Usage

The sensor can be initalized using `bool lsm6dsv_init(uint8_t pin)`. When called, lsm6dsv_init will attempt to read the `WHO_AM_I` register (0x70) to determine if the imu is working correctly.

Once initalized, accel (Gs) and the rotational rate (Degrees Per Second) on each axis can be retrieved using `lsm6dsv_data lsm6dsv_read(void)`. 

```cpp
struct lsm6dsv_data {
    float accel_g[3]; // x, y, z
    float gyro_dps[3]; // x, y, z
    uint32_t time_us;
};
```

See the [datasheet](https://www.st.com/resource/en/datasheet/lsm6dsv.pdf) for furthur info.