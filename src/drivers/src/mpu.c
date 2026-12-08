#include "mpu.h"
#include "i2c.h"
#include "imu_interrupt.h"
#include "scheduler.h"

#define MPU_I2C_ADDR            0x68U

#define MPU_REG_SMPLRT_DIV      0x19U
#define MPU_REG_CONFIG          0x1AU
#define MPU_REG_GYRO_CONFIG     0x1BU
#define MPU_REG_ACCEL_CONFIG    0x1CU
#define MPU_REG_INT_PIN_CFG     0x37U
#define MPU_REG_INT_ENABLE      0x38U
#define MPU_REG_ACCEL_XOUT_H    0x3BU
#define MPU_REG_SIGNAL_PATH_RST 0x68U
#define MPU_REG_PWR_MGMT_1      0x6BU
#define MPU_REG_WHO_AM_I        0x75U

#define MPU_PWR_RESET           0x80U
#define MPU_PWR_CLK_PLL_GYRO_X  0x01U
#define MPU_SIGNAL_PATH_RST_ALL 0x07U
#define MPU_DLPF_98HZ           0x02U
#define MPU_GYRO_FS_2000DPS     0x18U
#define MPU_ACCEL_FS_8G         0x10U
#define MPU_INT_ACTIVE_LOW      0x80U
#define MPU_INT_DATA_RDY_EN     0x01U

#define MPU_SAMPLE_RATE_DIV     3U

#define MPU_GYRO_LSB_PER_DPS    16.4f
#define MPU_ACCEL_LSB_PER_G     4096.0f
#define MPU_TEMP_LSB_PER_C      340.0f
#define MPU_TEMP_OFFSET_C       36.53f

#define MPU_BURST_LENGTH        14U
#define MPU_RESET_DELAY_MS      100U
#define MPU_CALIBRATION_MAX_ERRORS 50U

static float gyro_bias_dps[3];

static int16_t s16_be(const uint8_t *p) {
    return (int16_t) (((uint16_t) p[0] << 8) | p[1]);
}

bool mpu_read_who_am_i(uint8_t *id) {
    return i2c_read_regs(MPU_I2C_ADDR, MPU_REG_WHO_AM_I, id, 1U);
}

bool mpu_init(void) {
    bool ok = true;

    for (uint8_t axis = 0; axis < 3U; axis++) {
        gyro_bias_dps[axis] = 0.0f;
    }

    task_delay(MPU_RESET_DELAY_MS);

    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_PWR_MGMT_1, MPU_PWR_RESET);
    task_delay(MPU_RESET_DELAY_MS);
    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_SIGNAL_PATH_RST, MPU_SIGNAL_PATH_RST_ALL);
    task_delay(MPU_RESET_DELAY_MS);

    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_PWR_MGMT_1, MPU_PWR_CLK_PLL_GYRO_X);
    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_CONFIG, MPU_DLPF_98HZ);
    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_SMPLRT_DIV, MPU_SAMPLE_RATE_DIV);
    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_GYRO_CONFIG, MPU_GYRO_FS_2000DPS);
    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_ACCEL_CONFIG, MPU_ACCEL_FS_8G);
    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_INT_PIN_CFG, MPU_INT_ACTIVE_LOW);
    ok = ok && i2c_write_reg(MPU_I2C_ADDR, MPU_REG_INT_ENABLE, MPU_INT_DATA_RDY_EN);

    return ok;
}

bool mpu_calibrate_gyro(uint16_t sample_count) {
    float sum[3] = {0.0f, 0.0f, 0.0f};
    mpu_sample sample;

    if (sample_count == 0U) {
        return false;
    }

    uint16_t collected = 0;
    uint16_t errors = 0;

    while (collected < sample_count) {
        imu_interrupt_wait();

        if (!mpu_read(&sample)) {
            errors++;
            if (errors > MPU_CALIBRATION_MAX_ERRORS) {
                return false;
            }
            continue;
        }

        for (uint8_t axis = 0; axis < 3U; axis++) {
            sum[axis] += sample.gyro_dps[axis];
        }
        collected++;
    }

    for (uint8_t axis = 0; axis < 3U; axis++) {
        gyro_bias_dps[axis] = sum[axis] / (float) sample_count;
    }

    return true;
}

bool mpu_read(mpu_sample *out) {
    uint8_t raw[MPU_BURST_LENGTH];

    if (!i2c_read_regs(MPU_I2C_ADDR, MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
        return false;
    }

    for (uint8_t axis = 0; axis < 3U; axis++) {
        out->accel_g[axis] = (float) s16_be(&raw[axis * 2U]) / MPU_ACCEL_LSB_PER_G;
        out->gyro_dps[axis] = (float) s16_be(&raw[8U + axis * 2U]) / MPU_GYRO_LSB_PER_DPS - gyro_bias_dps[axis];
    }

    out->temperature_c = (float) s16_be(&raw[6]) / MPU_TEMP_LSB_PER_C + MPU_TEMP_OFFSET_C;

    return true;
}
