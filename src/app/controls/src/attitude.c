#include "attitude.h"
#include "pid.h"

#define ANGLE_RATE_LIMIT_DPS 150.0f

#define ROLL_PITCH_OUTPUT_LIMIT 0.25f
#define YAW_OUTPUT_LIMIT 0.15f

#define ANGLE_KP 5.0f

#define ROLL_RATE_KP 0.0010f
#define ROLL_RATE_KI 0.0020f
#define ROLL_RATE_KD 0.0f

#define PITCH_RATE_KP 0.0010f
#define PITCH_RATE_KI 0.0020f
#define PITCH_RATE_KD 0.0f

#define YAW_RATE_KP 0.0020f
#define YAW_RATE_KI 0.0020f
#define YAW_RATE_KD 0.0f

static pid_t roll_angle_pid;
static pid_t pitch_angle_pid;
static pid_t roll_rate_pid;
static pid_t pitch_rate_pid;
static pid_t yaw_rate_pid;

void attitude_init(void) {
    pid_init(&roll_angle_pid, ANGLE_KP, 0.0f, 0.0f, -ANGLE_RATE_LIMIT_DPS, ANGLE_RATE_LIMIT_DPS);
    pid_init(&pitch_angle_pid, ANGLE_KP, 0.0f, 0.0f, -ANGLE_RATE_LIMIT_DPS, ANGLE_RATE_LIMIT_DPS);
    pid_init(&roll_rate_pid, ROLL_RATE_KP, ROLL_RATE_KI, ROLL_RATE_KD, -ROLL_PITCH_OUTPUT_LIMIT, ROLL_PITCH_OUTPUT_LIMIT);
    pid_init(&pitch_rate_pid, PITCH_RATE_KP, PITCH_RATE_KI, PITCH_RATE_KD, -ROLL_PITCH_OUTPUT_LIMIT, ROLL_PITCH_OUTPUT_LIMIT);
    pid_init(&yaw_rate_pid, YAW_RATE_KP, YAW_RATE_KI, YAW_RATE_KD, -YAW_OUTPUT_LIMIT, YAW_OUTPUT_LIMIT);
}

void attitude_reset(void) {
    pid_reset(&roll_angle_pid);
    pid_reset(&pitch_angle_pid);
    pid_reset(&roll_rate_pid);
    pid_reset(&pitch_rate_pid);
    pid_reset(&yaw_rate_pid);
}

attitude_output_t attitude_update(
    bool angle_mode,
    float roll_setpoint,
    float pitch_setpoint,
    float yaw_rate_setpoint,
    const attitude_state_t *state,
    float dt
) {
    attitude_output_t output;
    float roll_rate_setpoint;
    float pitch_rate_setpoint;

    if (angle_mode) {
        roll_rate_setpoint = pid_update(&roll_angle_pid, roll_setpoint, state->roll_deg, dt);
        pitch_rate_setpoint = pid_update(&pitch_angle_pid, pitch_setpoint, state->pitch_deg, dt);
    } else {
        roll_rate_setpoint = roll_setpoint;
        pitch_rate_setpoint = pitch_setpoint;
    }

    output.roll = pid_update(&roll_rate_pid, roll_rate_setpoint, state->gyro_roll_dps, dt);
    output.pitch = pid_update(&pitch_rate_pid, pitch_rate_setpoint, state->gyro_pitch_dps, dt);
    output.yaw = pid_update(&yaw_rate_pid, yaw_rate_setpoint, state->gyro_yaw_dps, dt);

    return output;
}
