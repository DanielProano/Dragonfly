#ifndef IMU_TASK_H
#define IMU_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "mpu.h"

void imu_init(void);
void imu_task(void);
uint8_t imu_get_who_am_i(void);
bool imu_get_latest(mpu_sample *out, uint32_t *sample_count);

#endif
