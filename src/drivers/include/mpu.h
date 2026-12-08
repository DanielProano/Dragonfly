#ifndef MPU_H
#define MPU_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float temperature_c;
} mpu_sample;

bool mpu_init(void);
bool mpu_read_who_am_i(uint8_t *id);
bool mpu_calibrate_gyro(uint16_t sample_count);
bool mpu_read(mpu_sample *out);

#endif
