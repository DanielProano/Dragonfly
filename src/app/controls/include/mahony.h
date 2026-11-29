#ifndef MAHONY_H
#define MAHONY_H

typedef struct {
    float w;
    float x;
    float y;
    float z;
    float integral[3];
    float kp;
    float ki;
} mahony_t;

void mahony_init(mahony_t *filter, float kp, float ki);
void mahony_align(mahony_t *filter, const float accel_g[3]);
void mahony_update(mahony_t *filter, const float gyro_rps[3], const float accel_g[3], float dt);
void mahony_get_euler_deg(const mahony_t *filter, float *roll, float *pitch, float *yaw);

#endif
