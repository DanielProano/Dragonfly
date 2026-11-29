#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float temperature_c;
} mpu6050_sample;

bool mpu6050_init(void);
bool mpu6050_read_who_am_i(uint8_t *id);
bool mpu6050_calibrate_gyro(uint16_t sample_count);
bool mpu6050_read(mpu6050_sample *out);

#endif
