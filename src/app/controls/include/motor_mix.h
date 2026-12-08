#ifndef MOTOR_MIX_H
#define MOTOR_MIX_H

typedef enum {
    MOTOR_REAR_RIGHT,
    MOTOR_FRONT_RIGHT,
    MOTOR_FRONT_LEFT,
    MOTOR_REAR_LEFT,
    NUM_MOTORS
} motor_position_t;

typedef struct {
    float motors[NUM_MOTORS];
} motor_outputs_t;

motor_outputs_t motor_mix_compute(float throttle, float roll, float pitch, float yaw, float idle);

#endif
