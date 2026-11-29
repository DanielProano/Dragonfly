#include "flight_control.h"

/*

#define CONTROL_LOOP_INTERVAL_MS  10U
#define HEARTBEAT_INTERVAL_MS     500U
#define CRSF_FAILSAFE_TIMEOUT_MS  300U

#define CH_ROLL     0
#define CH_PITCH    1
#define CH_THROTTLE 2
#define CH_YAW      3
#define CH_ARM      4

#define CRSF_RAW_MIN 172.0f
#define CRSF_RAW_MID 992.0f
#define CRSF_RAW_MAX 1811.0f

#define CRSF_ARM_THRESHOLD    1500
#define THROTTLE_ARM_MAX_RAW  300

#define MAX_ANGLE_DEG    30.0f
#define MAX_YAW_RATE_DPS 180.0f
#define IMPACT_ACCEL_THRESHOLD_MPS2 60.0f
#define IDLE_THROTTLE_MAX_PERCENT   3U
#define IDLE_DISARM_TIMEOUT_MS      3000U

static uint8_t control_flight_state;
static uint8_t control_flight_mode;
static uint32_t control_last_heartbeat_tick;
static bool idle_timer_running;
static uint32_t idle_since_tick;

static Queue cmd_queue;

// Private functions

static float crsf_to_bipolar(int16_t raw) {
    float value = ((float) raw - CRSF_RAW_MID) / (CRSF_RAW_MAX - CRSF_RAW_MID);

    if (value > 1.0f) {
        value = 1.0f;
    } else if (value < -1.0f) {
        value = -1.0f;
    }

    return value;
}

static uint8_t crsf_to_throttle_percent(int16_t raw) {
    float value = ((float) raw - CRSF_RAW_MIN) / (CRSF_RAW_MAX - CRSF_RAW_MIN) * 100.0f;

    if (value < 0.0f) {
        value = 0.0f;
    } else if (value > 100.0f) {
        value = 100.0f;
    }

    return (uint8_t) value;
}

// Public functions

bool control_init() {
    control_flight_state = FLIGHT_DISARMED;
    control_flight_mode = FLIGHT_MANUAL;
    control_last_heartbeat_tick = 0;
    idle_timer_running = false;

    gpio_init_pc13();
    //attitude_init();
    //esc_init();
}


uint8_t control_get_flight_state(void) {
    return control_flight_state;
}

uint8_t control_get_flight_mode(void) {
    return control_flight_mode;
}


void control_task(void) {

    for (;;) {
        int16_t channels[CRSF_NUM_CHANNELS];
        uint32_t now = scheduler_get_tick_count();

        if ((now - control_last_heartbeat_tick) >= HEARTBEAT_INTERVAL_MS) {
            gpio_toggle_pc13();
            control_last_heartbeat_tick = now;
        }

        crsf_get_channels(channels);
        control_update_arming(channels);

        if (control_flight_state == FLIGHT_ARMED) {
            control_check_safety_shutdown(crsf_to_throttle_percent(channels[CH_THROTTLE]), now);
        }

        if (control_flight_state == FLIGHT_ARMED) {
            attitude_state_t state = { 0 };
            bool have_quat = mpu_get_quaternion(&state.quat_w, &state.quat_x, &state.quat_y, &state.quat_z);
            bool have_gyro = mpu_get_gyro(&state.gyro_roll_dps, &state.gyro_pitch_dps, &state.gyro_yaw_dps);

            if (have_quat && have_gyro) {
                float roll_setpoint = crsf_to_bipolar(channels[CH_ROLL]) * MAX_ANGLE_DEG;
                float pitch_setpoint = crsf_to_bipolar(channels[CH_PITCH]) * MAX_ANGLE_DEG;
                float yaw_rate_setpoint = crsf_to_bipolar(channels[CH_YAW]) * MAX_YAW_RATE_DPS;
                uint8_t throttle_percent = crsf_to_throttle_percent(channels[CH_THROTTLE]);
                float dt = (float) CONTROL_LOOP_INTERVAL_MS / 1000.0f;
                attitude_output_t correction = attitude_update(
                    true, roll_setpoint, pitch_setpoint, yaw_rate_setpoint, &state, dt);
                motor_outputs_t motors = motor_mix_compute(
                    throttle_percent, correction.roll, correction.pitch, correction.yaw);

                esc_set_throttle(DSHOT_CH1, motors.motors[0]);
                esc_set_throttle(DSHOT_CH2, motors.motors[1]);
                esc_set_throttle(DSHOT_CH3, motors.motors[2]);
                esc_set_throttle(DSHOT_CH4, motors.motors[3]);
            } else {
                esc_stop_all();
            }
        } else {
            esc_stop_all();
        }

        esc_send();

        task_delay(CONTROL_LOOP_INTERVAL_MS);
    }
}


static void control_check_safety_shutdown(uint8_t throttle_percent, uint32_t now) {
    float ax, ay, az;

    if (throttle_percent <= IDLE_THROTTLE_MAX_PERCENT) {
        if (!idle_timer_running) {
            idle_timer_running = true;
            idle_since_tick = now;
        } else if ((now - idle_since_tick) >= IDLE_DISARM_TIMEOUT_MS) {
            control_force_disarm("idle timeout");
            return;
        }
    } else {
        idle_timer_running = false;
    }

    if (mpu_get_acceleration(&ax, &ay, &az) && detect_impact(ax, ay, az)) {
        control_force_disarm("impact detected");
    }
}


static void control_force_disarm(const char *reason) {
    control_flight_state = FLIGHT_DISARMED;
    esc_disarm();
    attitude_reset();
    idle_timer_running = false;
    flight_state_payload state_payload = { .state = control_flight_state };
    log_string_payload log_payload;

    strncpy(log_payload.text, reason, PAYLOAD_TEXT_SIZE - 1);
    log_payload.text[PAYLOAD_TEXT_SIZE - 1] = '\0';

    send_flight_state(&state_payload);
    send_log_string(&log_payload);
}

static bool detect_impact(float ax, float ay, float az) {
    float magnitude_sq = (ax * ax) + (ay * ay) + (az * az);

    return magnitude_sq > (IMPACT_ACCEL_THRESHOLD_MPS2 * IMPACT_ACCEL_THRESHOLD_MPS2);
}

static void control_update_arming(const int16_t *channels) {
    bool switch_high = channels[CH_ARM] > CRSF_ARM_THRESHOLD;
    bool throttle_low = channels[CH_THROTTLE] < THROTTLE_ARM_MAX_RAW;
    bool link_ok = !crsf_is_stale(CRSF_FAILSAFE_TIMEOUT_MS);

    if (control_flight_state == FLIGHT_ARMED) {
        if (!link_ok) {
            control_force_disarm("rc link lost");
        } else if (!switch_high) {
            control_force_disarm("disarm switch");
        }
    } else if (switch_high && throttle_low && link_ok) {
        control_flight_state = FLIGHT_ARMED;
        esc_arm();
        flight_state_payload state_payload = { .state = control_flight_state };
        send_flight_state(&state_payload);
    }
}

*/