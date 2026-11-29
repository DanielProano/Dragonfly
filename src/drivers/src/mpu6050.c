#include "mpu6050.h"
#include "i2c.h"

#define MPU6050_I2C_ADDR            0x68U

#define MPU6050_REG_SMPLRT_DIV      0x19U
#define MPU6050_REG_CONFIG          0x1AU
#define MPU6050_REG_GYRO_CONFIG     0x1BU
#define MPU6050_REG_ACCEL_CONFIG    0x1CU
#define MPU6050_REG_INT_PIN_CFG     0x37U
#define MPU6050_REG_INT_ENABLE      0x38U
#define MPU6050_REG_INT_STATUS      0x3AU
#define MPU6050_REG_ACCEL_XOUT_H    0x3BU
#define MPU6050_REG_SIGNAL_PATH_RST 0x68U
#define MPU6050_REG_PWR_MGMT_1      0x6BU
#define MPU6050_REG_WHO_AM_I        0x75U

#define MPU6050_PWR_RESET           0x80U
#define MPU6050_PWR_CLK_PLL_GYRO_X  0x01U
#define MPU6050_SIGNAL_PATH_RST_ALL 0x07U
#define MPU6050_DLPF_98HZ           0x02U
#define MPU6050_GYRO_FS_2000DPS     0x18U
#define MPU6050_ACCEL_FS_8G         0x10U
#define MPU6050_INT_ACTIVE_LOW      0x80U
#define MPU6050_INT_DATA_RDY_EN     0x01U
#define MPU6050_INT_DATA_RDY        0x01U

#define MPU6050_SAMPLE_RATE_DIV     3U

#define MPU6050_GYRO_LSB_PER_DPS    16.4f
#define MPU6050_ACCEL_LSB_PER_G     4096.0f
#define MPU6050_TEMP_LSB_PER_C      340.0f
#define MPU6050_TEMP_OFFSET_C       36.53f

#define MPU6050_BURST_LENGTH        14U
#define MPU6050_DATA_READY_POLLS    10000U
#define MPU6050_RESET_DELAY_LOOPS   4000000U

static float gyro_bias_dps[3];

static void mpu6050_delay(void) {
    for (volatile uint32_t i = 0; i < MPU6050_RESET_DELAY_LOOPS; i++) {
    }
}

static int16_t s16_be(const uint8_t *p) {
    return (int16_t) (((uint16_t) p[0] << 8) | p[1]);
}

static bool mpu6050_wait_data_ready(void) {
    uint8_t status;

    for (uint32_t i = 0; i < MPU6050_DATA_READY_POLLS; i++) {
        if (!i2c_read_regs(MPU6050_I2C_ADDR, MPU6050_REG_INT_STATUS, &status, 1U)) {
            return false;
        }

        if (status & MPU6050_INT_DATA_RDY) {
            return true;
        }
    }

    return false;
}

static bool mpu6050_read_raw(int16_t accel[3], int16_t *temperature, int16_t gyro[3]) {
    uint8_t raw[MPU6050_BURST_LENGTH];

    if (!i2c_read_regs(MPU6050_I2C_ADDR, MPU6050_REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
        return false;
    }

    for (uint8_t axis = 0; axis < 3U; axis++) {
        accel[axis] = s16_be(&raw[axis * 2U]);
        gyro[axis] = s16_be(&raw[8U + axis * 2U]);
    }

    *temperature = s16_be(&raw[6]);

    return true;
}

bool mpu6050_read_who_am_i(uint8_t *id) {
    return i2c_read_regs(MPU6050_I2C_ADDR, MPU6050_REG_WHO_AM_I, id, 1U);
}

bool mpu6050_init(void) {
    bool ok = true;
    uint8_t id;

    i2c_init();

    for (uint8_t axis = 0; axis < 3U; axis++) {
        gyro_bias_dps[axis] = 0.0f;
    }

    if (!mpu6050_read_who_am_i(&id)) {
        return false;
    }

    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_RESET);
    mpu6050_delay();
    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_SIGNAL_PATH_RST, MPU6050_SIGNAL_PATH_RST_ALL);
    mpu6050_delay();

    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_CLK_PLL_GYRO_X);
    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_CONFIG, MPU6050_DLPF_98HZ);
    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_SMPLRT_DIV, MPU6050_SAMPLE_RATE_DIV);
    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_GYRO_CONFIG, MPU6050_GYRO_FS_2000DPS);
    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_FS_8G);
    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_INT_PIN_CFG, MPU6050_INT_ACTIVE_LOW);
    ok = ok && i2c_write_reg(MPU6050_I2C_ADDR, MPU6050_REG_INT_ENABLE, MPU6050_INT_DATA_RDY_EN);

    return ok;
}

bool mpu6050_calibrate_gyro(uint16_t sample_count) {
    float sum[3] = {0.0f, 0.0f, 0.0f};
    int16_t accel[3];
    int16_t gyro[3];
    int16_t temperature;

    if (sample_count == 0U) {
        return false;
    }

    for (uint16_t i = 0; i < sample_count; i++) {
        if (!mpu6050_wait_data_ready() || !mpu6050_read_raw(accel, &temperature, gyro)) {
            return false;
        }

        for (uint8_t axis = 0; axis < 3U; axis++) {
            sum[axis] += (float) gyro[axis] / MPU6050_GYRO_LSB_PER_DPS;
        }
    }

    for (uint8_t axis = 0; axis < 3U; axis++) {
        gyro_bias_dps[axis] = sum[axis] / (float) sample_count;
    }

    return true;
}

bool mpu6050_read(mpu6050_sample *out) {
    int16_t accel[3];
    int16_t gyro[3];
    int16_t temperature;

    if (!mpu6050_read_raw(accel, &temperature, gyro)) {
        return false;
    }

    for (uint8_t axis = 0; axis < 3U; axis++) {
        out->accel_g[axis] = (float) accel[axis] / MPU6050_ACCEL_LSB_PER_G;
        out->gyro_dps[axis] = (float) gyro[axis] / MPU6050_GYRO_LSB_PER_DPS - gyro_bias_dps[axis];
    }

    out->temperature_c = (float) temperature / MPU6050_TEMP_LSB_PER_C + MPU6050_TEMP_OFFSET_C;

    return true;
}
