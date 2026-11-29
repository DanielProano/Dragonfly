#include "imu_task.h"
#include "imu_interrupt.h"
#include "scheduler.h"
#include "mutex.h"
#include "semaphore.h"
#include "i2c.h"

#define IMU_GYRO_CALIBRATION_SAMPLES 500U

static bool imu_ready;
static uint8_t imu_who_am_i;
static uint32_t imu_sample_count;
static mpu6050_sample imu_latest;
static Mutex imu_mutex;
static Semaphore imu_new_sample;

void imu_init(void) {
    bool found;

    mutex_init(&imu_mutex);
    semaphore_init(&imu_new_sample, 1);
    imu_interrupt_init();

    imu_who_am_i = 0;
    imu_sample_count = 0;

    found = mpu6050_init();
    mpu6050_read_who_am_i(&imu_who_am_i);

    imu_ready = found && mpu6050_calibrate_gyro(IMU_GYRO_CALIBRATION_SAMPLES);
}

void imu_task(void) {
    for (;;) {
        mpu6050_sample sample;
        bool ok;

        imu_interrupt_wait();

        if (!imu_ready) {
            continue;
        }

        i2c_lock();
        ok = mpu6050_read(&sample);
        i2c_unlock();

        if (!ok) {
            continue;
        }

        mutex_lock(&imu_mutex);
        imu_latest = sample;
        imu_sample_count++;
        mutex_unlock(&imu_mutex);

        semaphore_signal(&imu_new_sample);
    }
}

uint8_t imu_get_who_am_i(void) {
    return imu_who_am_i;
}

bool imu_get_latest(mpu6050_sample *out, uint32_t *sample_count) {
    mutex_lock(&imu_mutex);
    *out = imu_latest;
    *sample_count = imu_sample_count;
    mutex_unlock(&imu_mutex);

    return imu_ready;
}

bool imu_wait_sample(mpu6050_sample *out, uint32_t *sample_count) {
    semaphore_wait(&imu_new_sample);

    return imu_get_latest(out, sample_count);
}
