#include "control_task.h"
#include "attitude.h"
#include "esc.h"
#include "imu_task.h"
#include "mahony.h"
#include "motor_mix.h"
#include "mutex.h"
#include "scheduler.h"
#include "stm32f4xx_hal.h"
#include <math.h>

#define DEG_TO_RAD_F 0.017453292519943f

#define CONTROL_NOMINAL_DT_S 0.004f
#define CONTROL_MAX_DT_S 0.02f

#define BOARD_ALIGN_ROLL_DEG 6.0f
#define BOARD_ALIGN_PITCH_DEG 18.5f

#define MAHONY_KP 0.5f
#define MAHONY_KI 0.0f

#define ESC_STARTUP_HOLD_MS 10000U
#define CONTROL_LOOP_INTERVAL_MS 2U
#define COMMAND_TIMEOUT_MS 500U
#define IMU_STALE_MS 50U
#define ARMED_IDLE_TIMEOUT_MS 10000U
#define ARM_MAX_TILT_DEG 15.0f
#define CRASH_TILT_DEG 60.0f

#define RC_CH_ROLL 0
#define RC_CH_PITCH 1
#define RC_CH_THROTTLE 2
#define RC_CH_YAW 3

#define RC_RAW_MIN 172.0f
#define RC_RAW_MID 992.0f
#define RC_RAW_MAX 1811.0f
#define RC_THROTTLE_DEADBAND 0.01f

#define MAX_ANGLE_DEG 15.0f
#define MAX_YAW_RATE_DPS 90.0f

#define MOTOR_IDLE 0.05f
#define INTEGRATOR_ENABLE_THROTTLE 0.15f

static const uint8_t IMU_TO_BODY_AXIS[3] = { 1, 0, 2 };
static const float IMU_TO_BODY_SIGN[3] = { 1.0f, -1.0f, 1.0f };

static Mutex control_mutex;
static mahony_t estimator;
static control_status_t control_status;
static bool attitude_valid;
static float command_roll_deg;
static float command_pitch_deg;
static float command_yaw_rate_dps;
static float command_throttle;
static uint32_t command_last_tick;
static uint32_t armed_idle_since_tick;
static bool rc_link_active;

static float control_clamp(float value, float low, float high) {
    if (value < low) {
        return low;
    }

    if (value > high) {
        return high;
    }

    return value;
}

static float rc_to_bipolar(int16_t raw) {
    return control_clamp(((float) raw - RC_RAW_MID) / (RC_RAW_MAX - RC_RAW_MID), -1.0f, 1.0f);
}

static float rc_to_throttle(int16_t raw) {
    float throttle = control_clamp(((float) raw - RC_RAW_MIN) / (RC_RAW_MAX - RC_RAW_MIN), 0.0f, 1.0f);

    return (throttle < RC_THROTTLE_DEADBAND) ? 0.0f : throttle;
}

static void control_clear_command(void) {
    command_roll_deg = 0.0f;
    command_pitch_deg = 0.0f;
    command_yaw_rate_dps = 0.0f;
    command_throttle = 0.0f;
}

static void control_align_board(float vector[3]) {
    float cr = cosf(BOARD_ALIGN_ROLL_DEG * DEG_TO_RAD_F);
    float sr = sinf(BOARD_ALIGN_ROLL_DEG * DEG_TO_RAD_F);
    float cp = cosf(BOARD_ALIGN_PITCH_DEG * DEG_TO_RAD_F);
    float sp = sinf(BOARD_ALIGN_PITCH_DEG * DEG_TO_RAD_F);
    float x = vector[0];
    float y = cr * vector[1] - sr * vector[2];
    float z = sr * vector[1] + cr * vector[2];

    vector[0] = cp * x + sp * z;
    vector[1] = y;
    vector[2] = -sp * x + cp * z;
}

static void control_imu_to_body(const mpu_sample *sample, float gyro_dps[3], float accel_g[3]) {
    for (int axis = 0; axis < 3; axis++) {
        gyro_dps[axis] = IMU_TO_BODY_SIGN[axis] * sample->gyro_dps[IMU_TO_BODY_AXIS[axis]];
        accel_g[axis] = IMU_TO_BODY_SIGN[axis] * sample->accel_g[IMU_TO_BODY_AXIS[axis]];
    }

    control_align_board(gyro_dps);
    control_align_board(accel_g);
}

static void control_cycle_counter_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static float control_measure_dt(uint32_t *last_cycles) {
    uint32_t cycles = DWT->CYCCNT;
    float dt = (float) (cycles - *last_cycles) / (float) SystemCoreClock;

    *last_cycles = cycles;

    if (dt <= 0.0f) {
        return CONTROL_NOMINAL_DT_S;
    }

    return (dt > CONTROL_MAX_DT_S) ? CONTROL_MAX_DT_S : dt;
}

static uint32_t control_fraction_to_throttle(float fraction) {
    if (!(fraction > 0.0f)) {
        return 0U;
    }

    if (fraction > 1.0f) {
        return ESC_THROTTLE_MAX;
    }

    return (uint32_t) (fraction * (float) ESC_THROTTLE_MAX);
}

static void control_set_motor(int motor, uint32_t throttle) {
    esc_set_throttle((dshot_channel_t) motor, throttle);

    mutex_lock(&control_mutex);
    control_status.motor_throttle[motor] = throttle;
    mutex_unlock(&control_mutex);
}

static void control_set_all_motors(float fraction) {
    for (int motor = 0; motor < NUM_MOTORS; motor++) {
        control_set_motor(motor, control_fraction_to_throttle(fraction));
    }
}

static void control_fly(
    float throttle,
    float roll_setpoint,
    float pitch_setpoint,
    float yaw_rate_setpoint,
    const attitude_state_t *state,
    float dt
) {
    if (throttle <= 0.0f) {
        attitude_reset();
        control_set_all_motors(MOTOR_IDLE);
        return;
    }

    if (throttle < INTEGRATOR_ENABLE_THROTTLE) {
        attitude_reset();
    }

    attitude_output_t correction = attitude_update(
        true, roll_setpoint, pitch_setpoint, yaw_rate_setpoint, state, dt);
    float collective = MOTOR_IDLE + throttle * (1.0f - MOTOR_IDLE);
    motor_outputs_t outputs = motor_mix_compute(
        collective, correction.roll, correction.pitch, correction.yaw, MOTOR_IDLE);

    for (int motor = 0; motor < NUM_MOTORS; motor++) {
        control_set_motor(motor, control_fraction_to_throttle(outputs.motors[motor]));
    }
}

void control_init(void) {
    mutex_init(&control_mutex);
    mahony_init(&estimator, MAHONY_KP, MAHONY_KI);
    attitude_init();
    esc_init();
    control_cycle_counter_init();

    control_status.roll_deg = 0.0f;
    control_status.pitch_deg = 0.0f;
    control_status.yaw_deg = 0.0f;
    control_status.throttle = 0.0f;
    control_status.flight_state = FLIGHT_DISARMED;
    attitude_valid = false;
    command_last_tick = 0;
    armed_idle_since_tick = 0;
    rc_link_active = false;
    control_clear_command();
}

bool control_arm(void) {
    mutex_lock(&control_mutex);

    uint32_t now = scheduler_get_tick_count();
    bool level = fabsf(control_status.roll_deg) < ARM_MAX_TILT_DEG
        && fabsf(control_status.pitch_deg) < ARM_MAX_TILT_DEG;
    bool allowed = attitude_valid
        && level
        && now >= ESC_STARTUP_HOLD_MS
        && command_throttle <= 0.0f;

    if (allowed) {
        control_status.flight_state = FLIGHT_ARMED;
        armed_idle_since_tick = now;
        rc_link_active = false;
        control_clear_command();
    }

    mutex_unlock(&control_mutex);

    return allowed;
}

void control_disarm(void) {
    mutex_lock(&control_mutex);
    control_status.flight_state = FLIGHT_DISARMED;
    mutex_unlock(&control_mutex);
}

void control_set_rc(const rc_channels_payload *payload) {
    mutex_lock(&control_mutex);
    command_roll_deg = rc_to_bipolar(payload->channels[RC_CH_ROLL]) * MAX_ANGLE_DEG;
    command_pitch_deg = rc_to_bipolar(payload->channels[RC_CH_PITCH]) * MAX_ANGLE_DEG;
    command_yaw_rate_dps = rc_to_bipolar(payload->channels[RC_CH_YAW]) * MAX_YAW_RATE_DPS;
    command_throttle = rc_to_throttle(payload->channels[RC_CH_THROTTLE]);
    command_last_tick = scheduler_get_tick_count();
    rc_link_active = true;
    mutex_unlock(&control_mutex);
}

control_status_t control_get_status(void) {
    mutex_lock(&control_mutex);
    control_status_t status = control_status;
    mutex_unlock(&control_mutex);

    return status;
}

static void control_update_estimate(
    const mpu_sample *sample,
    uint32_t *last_cycles,
    bool *aligned,
    attitude_state_t *state,
    float *yaw_deg,
    float *dt
) {
    float gyro_dps[3];
    float accel_g[3];

    *dt = control_measure_dt(last_cycles);

    control_imu_to_body(sample, gyro_dps, accel_g);

    if (!*aligned) {
        mahony_align(&estimator, accel_g);
        *aligned = true;
    } else {
        float gyro_rps[3] = {
            gyro_dps[0] * DEG_TO_RAD_F,
            gyro_dps[1] * DEG_TO_RAD_F,
            gyro_dps[2] * DEG_TO_RAD_F,
        };

        mahony_update(&estimator, gyro_rps, accel_g, *dt);
    }

    state->gyro_roll_dps = gyro_dps[0];
    state->gyro_pitch_dps = gyro_dps[1];
    state->gyro_yaw_dps = gyro_dps[2];

    mahony_get_euler_deg(&estimator, &state->roll_deg, &state->pitch_deg, yaw_deg);
}

void control_task(void) {
    uint32_t last_cycles = DWT->CYCCNT;
    bool aligned = false;
    bool have_estimate = false;
    uint32_t last_sample_count = 0;
    uint32_t last_sample_tick = 0;
    attitude_state_t state = { 0 };
    float yaw_deg = 0.0f;

    for (;;) {
        mpu_sample sample;
        uint32_t sample_count;
        float dt = 0.0f;
        bool fresh = false;
        bool imu_ready = imu_get_latest(&sample, &sample_count);

        if (imu_ready && sample_count != last_sample_count) {
            last_sample_count = sample_count;
            last_sample_tick = scheduler_get_tick_count();
            control_update_estimate(&sample, &last_cycles, &aligned, &state, &yaw_deg, &dt);
            have_estimate = true;
            fresh = true;
        }

        mutex_lock(&control_mutex);

        uint32_t now = scheduler_get_tick_count();
        bool imu_ok = imu_ready && have_estimate && (now - last_sample_tick) < IMU_STALE_MS;
        bool link_ok = !rc_link_active || (now - command_last_tick) < COMMAND_TIMEOUT_MS;
        bool crashed = fabsf(state.roll_deg) > CRASH_TILT_DEG || fabsf(state.pitch_deg) > CRASH_TILT_DEG;

        if (!link_ok) {
            control_clear_command();
        }

        if (command_throttle > 0.0f) {
            armed_idle_since_tick = now;
        }

        bool idle_expired = (now - armed_idle_since_tick) >= ARMED_IDLE_TIMEOUT_MS;

        if (!link_ok || !imu_ok || crashed || idle_expired) {
            control_status.flight_state = FLIGHT_DISARMED;
        }

        bool armed = control_status.flight_state == FLIGHT_ARMED;
        float throttle = command_throttle;
        float roll_setpoint = command_roll_deg;
        float pitch_setpoint = command_pitch_deg;
        float yaw_rate_setpoint = command_yaw_rate_dps;

        control_status.roll_deg = state.roll_deg;
        control_status.pitch_deg = state.pitch_deg;
        control_status.yaw_deg = yaw_deg;
        control_status.throttle = throttle;
        attitude_valid = imu_ok;

        mutex_unlock(&control_mutex);

        if (!armed) {
            esc_disarm();
            attitude_reset();

            for (int motor = 0; motor < NUM_MOTORS; motor++) {
                control_set_motor(motor, 0U);
            }
        } else if (fresh) {
            esc_arm();
            control_fly(throttle, roll_setpoint, pitch_setpoint, yaw_rate_setpoint, &state, dt);
        }

        esc_send();
        task_delay(CONTROL_LOOP_INTERVAL_MS);
    }
}
