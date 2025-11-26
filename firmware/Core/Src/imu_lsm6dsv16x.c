#include "imu_lsm6dsv16x.h"
#include <string.h>
#include <stdio.h>

#define LSM6DSV16X_I2C_TIMEOUT_MS 100U

#define LSM6DSV16X_REG_WHO_AM_I 0x0F
#define LSM6DSV16X_WHO_AM_I_VAL 0x70

#define LSM6DSV16X_REG_CTRL1_XL 0x10
#define LSM6DSV16X_REG_CTRL2_G  0x11
#define LSM6DSV16X_REG_CTRL3_C  0x12
#define LSM6DSV16X_REG_CTRL6_G  0x15
#define LSM6DSV16X_REG_CTRL8_XL 0x17
#define LSM6DSV16X_REG_STATUS   0x1E

#define LSM6DSV16X_REG_OUTX_L_G 0x22
#define LSM6DSV16X_REG_OUTX_L_A 0x28

#define LSM6DSV16X_ADDR_SA0_LOW  0x6A
#define LSM6DSV16X_ADDR_SA0_HIGH 0x6B

/* Sensitivities from typical LSM6 family values */
#define LSM6DSV16X_ACCEL_SENS_2G_MG   0.061f  /* mg/LSB */
#define LSM6DSV16X_GYRO_SENS_2000DPS  70.0f   /* mdps/LSB */

static HAL_StatusTypeDef lsm6dsv16x_wait_ready(I2C_HandleTypeDef *hi2c)
{
    uint32_t start = HAL_GetTick();
    while (HAL_I2C_GetState(hi2c) != HAL_I2C_STATE_READY) {
        if ((HAL_GetTick() - start) > LSM6DSV16X_I2C_TIMEOUT_MS) {
            return HAL_TIMEOUT;
        }
        HAL_Delay(1);
    }
    return (HAL_I2C_GetError(hi2c) == HAL_I2C_ERROR_NONE) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef lsm6dsv16x_read_reg_blocking(I2C_HandleTypeDef *hi2c, uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(hi2c, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, buf, len, LSM6DSV16X_I2C_TIMEOUT_MS);
    if (st != HAL_OK) {
        printf("I2C Mem Read (blocking) failed reg=0x%02X err=0x%08lX state=%u mode=%u\r\n",
               reg, hi2c->ErrorCode, (unsigned int)hi2c->State, (unsigned int)hi2c->Mode);
    }
    return st;
}

static HAL_StatusTypeDef lsm6dsv16x_read_reg(I2C_HandleTypeDef *hi2c, uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    /* Prefer DMA, but fall back to blocking if it fails */
    if (HAL_I2C_Mem_Read_DMA(hi2c, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, buf, len) == HAL_OK) {
        HAL_StatusTypeDef st = lsm6dsv16x_wait_ready(hi2c);
        if (st == HAL_OK) {
            return HAL_OK;
        }
        printf("I2C Mem Read wait failed reg=0x%02X err=0x%08lX state=%u mode=%u (fallback to blocking)\r\n",
               reg, hi2c->ErrorCode, (unsigned int)hi2c->State, (unsigned int)hi2c->Mode);
    } else {
        printf("I2C Mem Read start failed reg=0x%02X err=0x%08lX state=%u mode=%u (fallback to blocking)\r\n",
               reg, hi2c->ErrorCode, (unsigned int)hi2c->State, (unsigned int)hi2c->Mode);
    }

    /* Blocking fallback to get data and more diagnostics */
    return lsm6dsv16x_read_reg_blocking(hi2c, addr, reg, buf, len);
}

static HAL_StatusTypeDef lsm6dsv16x_write_reg(I2C_HandleTypeDef *hi2c, uint8_t addr, uint8_t reg, uint8_t value)
{
    if (HAL_I2C_Mem_Write_DMA(hi2c, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1) == HAL_OK) {
        HAL_StatusTypeDef st = lsm6dsv16x_wait_ready(hi2c);
        if (st == HAL_OK) {
            return HAL_OK;
        }
        printf("I2C Mem Write wait failed reg=0x%02X err=0x%08lX state=%u mode=%u (fallback to blocking)\r\n",
               reg, hi2c->ErrorCode, (unsigned int)hi2c->State, (unsigned int)hi2c->Mode);
    } else {
        printf("I2C Mem Write start failed reg=0x%02X err=0x%08lX state=%u mode=%u (fallback to blocking)\r\n",
               reg, hi2c->ErrorCode, (unsigned int)hi2c->State, (unsigned int)hi2c->Mode);
    }

    /* Blocking fallback */
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(hi2c, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, LSM6DSV16X_I2C_TIMEOUT_MS);
    if (st != HAL_OK) {
        printf("I2C Mem Write (blocking) failed reg=0x%02X err=0x%08lX state=%u mode=%u\r\n",
               reg, hi2c->ErrorCode, (unsigned int)hi2c->State, (unsigned int)hi2c->Mode);
    }
    return st;
}

static bool lsm6dsv16x_configure(lsm6dsv16x_t *imu)
{
    /* BDU=1, auto-increment enabled for multi-byte reads, IF_INC=1 */
    if (lsm6dsv16x_write_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL3_C, 0x44) != HAL_OK) {
        return false;
    }

    /* Gyro full-scale: 2000 dps (FS_G bits in CTRL6) */
    if (lsm6dsv16x_write_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL6_G, 0x04) != HAL_OK) {
        return false;
    }

    /* Accel full-scale: 2 g (FS_XL bits in CTRL8) */
    if (lsm6dsv16x_write_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL8_XL, 0x00) != HAL_OK) {
        return false;
    }

    /* Accelerometer: 120 Hz, high-performance mode (ODR bits are [3:0]) */
    if (lsm6dsv16x_write_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL1_XL, 0x06) != HAL_OK) {
        return false;
    }

    /* Gyro: 120 Hz, high-performance mode (ODR bits are [3:0]) */
    if (lsm6dsv16x_write_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL2_G, 0x06) != HAL_OK) {
        return false;
    }

    /* Read-back diagnostics */
    uint8_t regs[6] = {0};
    lsm6dsv16x_read_reg_blocking(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL3_C, &regs[0], 1);
    lsm6dsv16x_read_reg_blocking(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL1_XL, &regs[1], 1);
    lsm6dsv16x_read_reg_blocking(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL2_G, &regs[2], 1);
    lsm6dsv16x_read_reg_blocking(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL6_G, &regs[3], 1);
    lsm6dsv16x_read_reg_blocking(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_CTRL8_XL, &regs[4], 1);
    lsm6dsv16x_read_reg_blocking(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_STATUS, &regs[5], 1);
    printf("IMU config readback CTRL3_C=0x%02X CTRL1_XL=0x%02X CTRL2_G=0x%02X CTRL6_G=0x%02X CTRL8_XL=0x%02X STATUS=0x%02X\r\n",
           regs[0], regs[1], regs[2], regs[3], regs[4], regs[5]);

    HAL_Delay(20);
    return true;
}

bool lsm6dsv16x_init(lsm6dsv16x_t *imu, I2C_HandleTypeDef *hi2c)
{
    if (imu == NULL || hi2c == NULL) {
        return false;
    }

    memset(imu, 0, sizeof(*imu));
    imu->hi2c = hi2c;

    const uint8_t possible_addrs[] = {LSM6DSV16X_ADDR_SA0_LOW, LSM6DSV16X_ADDR_SA0_HIGH};
    uint8_t who = 0;

    for (uint32_t i = 0; i < (sizeof(possible_addrs) / sizeof(possible_addrs[0])); i++) {
        uint8_t addr = possible_addrs[i];
        if (lsm6dsv16x_read_reg(hi2c, addr, LSM6DSV16X_REG_WHO_AM_I, &who, 1) == HAL_OK && who == LSM6DSV16X_WHO_AM_I_VAL) {
            imu->i2c_addr = addr;
            imu->who_am_i = who;
            break;
        }
    }

    if (imu->i2c_addr == 0) {
        return false;
    }

    if (!lsm6dsv16x_configure(imu)) {
        return false;
    }

    imu->initialized = true;
    return true;
}

bool lsm6dsv16x_read_sample(lsm6dsv16x_t *imu, lsm6dsv16x_sample_t *out)
{
    // printf("Reading IMU sample...\r\n");
    if (imu == NULL || out == NULL || !imu->initialized) {
        return false;
    }

    uint8_t raw_gyro[6] = {0};
    uint8_t raw_accel[6] = {0};
    // uint8_t status = 0;

    // if (lsm6dsv16x_read_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_STATUS, &status, 1) == HAL_OK) {
    //     printf("STATUS_REG=0x%02X\r\n", status);
    // }

    if (lsm6dsv16x_read_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_OUTX_L_G, raw_gyro, sizeof(raw_gyro)) != HAL_OK) {
        
        printf("Failed to read gyro data\r\n");
        return false;
    }

    if (lsm6dsv16x_read_reg(imu->hi2c, imu->i2c_addr, LSM6DSV16X_REG_OUTX_L_A, raw_accel, sizeof(raw_accel)) != HAL_OK) {
        printf("Failed to read accel data\r\n");
        return false;
    }

    // printf("RAW GYR: %02X %02X %02X %02X %02X %02X | RAW ACC: %02X %02X %02X %02X %02X %02X\r\n",
    //        raw_gyro[0], raw_gyro[1], raw_gyro[2], raw_gyro[3], raw_gyro[4], raw_gyro[5],
    //        raw_accel[0], raw_accel[1], raw_accel[2], raw_accel[3], raw_accel[4], raw_accel[5]);

    int16_t gx_raw = (int16_t)((raw_gyro[1] << 8) | raw_gyro[0]);
    int16_t gy_raw = (int16_t)((raw_gyro[3] << 8) | raw_gyro[2]);
    int16_t gz_raw = (int16_t)((raw_gyro[5] << 8) | raw_gyro[4]);

    int16_t ax_raw = (int16_t)((raw_accel[1] << 8) | raw_accel[0]);
    int16_t ay_raw = (int16_t)((raw_accel[3] << 8) | raw_accel[2]);
    int16_t az_raw = (int16_t)((raw_accel[5] << 8) | raw_accel[4]);

    out->gx_dps = (gx_raw * LSM6DSV16X_GYRO_SENS_2000DPS) / 1000.0f;
    out->gy_dps = (gy_raw * LSM6DSV16X_GYRO_SENS_2000DPS) / 1000.0f;
    out->gz_dps = (gz_raw * LSM6DSV16X_GYRO_SENS_2000DPS) / 1000.0f;

    out->ax_mg = ax_raw * LSM6DSV16X_ACCEL_SENS_2G_MG;
    out->ay_mg = ay_raw * LSM6DSV16X_ACCEL_SENS_2G_MG;
    out->az_mg = az_raw * LSM6DSV16X_ACCEL_SENS_2G_MG;

    return true;
}
