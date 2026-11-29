#include "motor_mix.h"

#define MOTOR_SPIN_CCW 1.0f
#define MOTOR_SPIN_CW -1.0f

typedef struct {
    float roll;
    float pitch;
    float yaw;
} motor_mix_factor_t;

static const motor_mix_factor_t MOTOR_MIX[NUM_MOTORS] = {
    [MOTOR_FRONT_RIGHT] = { .roll = -1.0f, .pitch =  1.0f, .yaw = MOTOR_SPIN_CCW },
    [MOTOR_REAR_RIGHT]  = { .roll = -1.0f, .pitch = -1.0f, .yaw = MOTOR_SPIN_CW },
    [MOTOR_REAR_LEFT]   = { .roll =  1.0f, .pitch = -1.0f, .yaw = MOTOR_SPIN_CCW },
    [MOTOR_FRONT_LEFT]  = { .roll =  1.0f, .pitch =  1.0f, .yaw = MOTOR_SPIN_CW },
};

static float motor_mix_clamp(float value, float idle) {
    if (value < idle) {
        return idle;
    }

    if (value > 1.0f) {
        return 1.0f;
    }

    return value;
}

motor_outputs_t motor_mix_compute(float throttle, float roll, float pitch, float yaw, float idle) {
    motor_outputs_t outputs;
    float highest = 0.0f;

    for (int motor = 0; motor < NUM_MOTORS; motor++) {
        float value = throttle
            + MOTOR_MIX[motor].roll * roll
            + MOTOR_MIX[motor].pitch * pitch
            + MOTOR_MIX[motor].yaw * yaw;

        outputs.motors[motor] = value;

        if (motor == 0 || value > highest) {
            highest = value;
        }
    }

    float shift = (highest > 1.0f) ? (highest - 1.0f) : 0.0f;

    for (int motor = 0; motor < NUM_MOTORS; motor++) {
        outputs.motors[motor] = motor_mix_clamp(outputs.motors[motor] - shift, idle);
    }

    return outputs;
}
