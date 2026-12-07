#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* LSM6DSM (U5) on the shared sensor SPI bus. Polled: its INT1 and INT2
   pins are unconnected on this board revision, so there is no
   data-ready signal to wait on. */

typedef struct {
    int16_t ax, ay, az;   /* raw accelerometer counts */
    int16_t gx, gy, gz;   /* raw gyroscope counts     */
} imu_sample_t;

/* Scale at the configured full scale: IMU_ACCEL_SCALE_MG and
   IMU_GYRO_SCALE_MDPS in protocol.h, the one copy the Pi mirrors.
   imu_driver.c asserts at compile time that the CTRL1_XL / CTRL2_G values
   it writes select exactly those full scales. (This header used to carry
   a second, unused copy of the two numbers; removed so they cannot drift.) */

esp_err_t imu_driver_init(void);

/* Reads all six axes in one burst. Returns ESP_OK and fills *out, or an
   error with *out untouched. */
esp_err_t imu_driver_read(imu_sample_t *out);

/* WHO_AM_I as read at init. 0x6A means the part answered correctly;
   0x00 or 0xFF almost always means the bus or the CS line is wrong. */
uint8_t imu_driver_whoami(void);

#endif /* IMU_DRIVER_H */