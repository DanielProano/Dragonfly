#include "mahony.h"
#include <math.h>

#define RAD_TO_DEG_F 57.29577951308232f

#define MAHONY_ACCEL_MIN_G 0.85f
#define MAHONY_ACCEL_MAX_G 1.15f

static void mahony_normalize(mahony_t *filter) {
    float norm = sqrtf(filter->w * filter->w + filter->x * filter->x + filter->y * filter->y + filter->z * filter->z);

    if (norm <= 0.0f) {
        filter->w = 1.0f;
        filter->x = 0.0f;
        filter->y = 0.0f;
        filter->z = 0.0f;
        return;
    }

    filter->w /= norm;
    filter->x /= norm;
    filter->y /= norm;
    filter->z /= norm;
}

void mahony_init(mahony_t *filter, float kp, float ki) {
    filter->w = 1.0f;
    filter->x = 0.0f;
    filter->y = 0.0f;
    filter->z = 0.0f;
    filter->kp = kp;
    filter->ki = ki;

    for (int axis = 0; axis < 3; axis++) {
        filter->integral[axis] = 0.0f;
    }
}

void mahony_align(mahony_t *filter, const float accel_g[3]) {
    float down_x = -accel_g[0];
    float down_y = -accel_g[1];
    float down_z = -accel_g[2];
    float roll = atan2f(down_y, down_z);
    float pitch = atan2f(-down_x, sqrtf(down_y * down_y + down_z * down_z));
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);

    filter->w = cr * cp;
    filter->x = sr * cp;
    filter->y = cr * sp;
    filter->z = -sr * sp;

    for (int axis = 0; axis < 3; axis++) {
        filter->integral[axis] = 0.0f;
    }

    mahony_normalize(filter);
}

void mahony_update(mahony_t *filter, const float gyro_rps[3], const float accel_g[3], float dt) {
    float w = filter->w;
    float x = filter->x;
    float y = filter->y;
    float z = filter->z;
    float gx = gyro_rps[0];
    float gy = gyro_rps[1];
    float gz = gyro_rps[2];
    float down_x = -accel_g[0];
    float down_y = -accel_g[1];
    float down_z = -accel_g[2];
    float accel_norm = sqrtf(down_x * down_x + down_y * down_y + down_z * down_z);

    if (accel_norm > MAHONY_ACCEL_MIN_G && accel_norm < MAHONY_ACCEL_MAX_G) {
        down_x /= accel_norm;
        down_y /= accel_norm;
        down_z /= accel_norm;

        float est_x = 2.0f * (x * z - w * y);
        float est_y = 2.0f * (w * x + y * z);
        float est_z = w * w - x * x - y * y + z * z;

        float error[3] = {
            down_y * est_z - down_z * est_y,
            down_z * est_x - down_x * est_z,
            down_x * est_y - down_y * est_x,
        };

        for (int axis = 0; axis < 3; axis++) {
            filter->integral[axis] += filter->ki * error[axis] * dt;
        }

        gx += filter->kp * error[0] + filter->integral[0];
        gy += filter->kp * error[1] + filter->integral[1];
        gz += filter->kp * error[2] + filter->integral[2];
    }

    float half_dt = 0.5f * dt;

    filter->w = w + (-x * gx - y * gy - z * gz) * half_dt;
    filter->x = x + (w * gx + y * gz - z * gy) * half_dt;
    filter->y = y + (w * gy - x * gz + z * gx) * half_dt;
    filter->z = z + (w * gz + x * gy - y * gx) * half_dt;

    mahony_normalize(filter);
}

void mahony_get_euler_deg(const mahony_t *filter, float *roll, float *pitch, float *yaw) {
    float w = filter->w;
    float x = filter->x;
    float y = filter->y;
    float z = filter->z;
    float sin_pitch = 2.0f * (w * y - x * z);

    if (sin_pitch > 1.0f) {
        sin_pitch = 1.0f;
    } else if (sin_pitch < -1.0f) {
        sin_pitch = -1.0f;
    }

    *roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD_TO_DEG_F;
    *pitch = asinf(sin_pitch) * RAD_TO_DEG_F;
    *yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD_TO_DEG_F;
}
