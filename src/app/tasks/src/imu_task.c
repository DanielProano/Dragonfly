#include "imu_task.h"
#include "imu_interrupt.h"
#include "scheduler.h"
#include "mutex.h"

#define IMU_GYRO_CALIBRATION_SAMPLES 500U
#define IMU_INIT_ATTEMPTS 5U

static bool imu_ready;
static uint8_t imu_who_am_i;
static uint32_t imu_sample_count;
static mpu_sample imu_latest;
static Mutex imu_mutex;

void imu_init(void) {
    mutex_init(&imu_mutex);
    imu_interrupt_init();

    imu_who_am_i = 0;
    imu_sample_count = 0;
    imu_ready = false;
}

static void imu_start_sensor(void) {
    for (uint8_t attempt = 0; attempt < IMU_INIT_ATTEMPTS && !imu_ready; attempt++) {
        bool found = mpu_init();
        mpu_read_who_am_i(&imu_who_am_i);
        imu_ready = found && mpu_calibrate_gyro(IMU_GYRO_CALIBRATION_SAMPLES);
    }
}

void imu_task(void) {
    imu_start_sensor();

    for (;;) {
        mpu_sample sample;
        bool ok;

        imu_interrupt_wait();

        if (!imu_ready) {
            continue;
        }

        ok = mpu_read(&sample);

        if (!ok) {
            continue;
        }

        mutex_lock(&imu_mutex);
        imu_latest = sample;
        imu_sample_count++;
        mutex_unlock(&imu_mutex);
    }
}

uint8_t imu_get_who_am_i(void) {
    return imu_who_am_i;
}

bool imu_get_latest(mpu_sample *out, uint32_t *sample_count) {
    mutex_lock(&imu_mutex);
    *out = imu_latest;
    *sample_count = imu_sample_count;
    mutex_unlock(&imu_mutex);

    return imu_ready;
}
