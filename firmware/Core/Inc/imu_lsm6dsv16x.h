#ifndef IMU_LSM6DSV16X_H
#define IMU_LSM6DSV16X_H

#include "stm32f7xx_hal.h"
#include <stdbool.h>

typedef struct {
    float ax_mg;
    float ay_mg;
    float az_mg;
    float gx_dps;
    float gy_dps;
    float gz_dps;
} lsm6dsv16x_sample_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t i2c_addr;
    uint8_t who_am_i;
    bool initialized;
} lsm6dsv16x_t;

bool lsm6dsv16x_init(lsm6dsv16x_t *imu, I2C_HandleTypeDef *hi2c);
bool lsm6dsv16x_read_sample(lsm6dsv16x_t *imu, lsm6dsv16x_sample_t *out);

#endif /* IMU_LSM6DSV16X_H */
