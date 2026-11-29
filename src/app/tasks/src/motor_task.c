#include "motor_task.h"
#include "esc.h"
#include "mutex.h"
#include "scheduler.h"
#include <stddef.h>
#include <stdint.h>

#define MOTOR_FRAME_INTERVAL_MS     1U
#define MOTOR_ARM_HOLD_MS           10000U
#define MOTOR_COMMAND_TIMEOUT_MS    500U
#define MOTOR_MAX_PERCENT           20U

typedef enum {
    MOTOR_DISARMED,
    MOTOR_ARMING,
    MOTOR_ARMED,
} motor_state_t;

static Mutex motor_mutex;
static motor_state_t motor_state;
static uint32_t motor_arm_start_tick;
static uint8_t motor_percent[NUM_DSHOT_CHANNELS];
static uint32_t motor_last_command_tick;

static void motor_clear_throttle(void) {
    for (dshot_channel_t channel = DSHOT_CH1; channel < NUM_DSHOT_CHANNELS; channel++) {
        motor_percent[channel] = 0U;
    }
}

static void motor_enter_state(motor_state_t state) {
    esc_disarm();
    motor_clear_throttle();
    motor_state = state;
    motor_arm_start_tick = scheduler_get_tick_count();
}

void motor_init(void) {
    esc_init();
    mutex_init(&motor_mutex);
    motor_enter_state(MOTOR_ARMING);
}

bool motor_set_throttle(const motor_throttle_payload *payload) {
    if (payload == NULL) {
        return false;
    }

    if (mutex_lock(&motor_mutex) != MUTEX_OK) {
        return false;
    }

    bool accepted = (motor_state == MOTOR_ARMED);

    if (accepted) {
        for (dshot_channel_t channel = DSHOT_CH1; channel < NUM_DSHOT_CHANNELS; channel++) {
            uint8_t percent = payload->percent[channel];
            motor_percent[channel] = (percent > MOTOR_MAX_PERCENT) ? MOTOR_MAX_PERCENT : percent;
        }

        motor_last_command_tick = scheduler_get_tick_count();
    }

    mutex_unlock(&motor_mutex);

    return accepted;
}

static bool motor_request_state(motor_state_t state) {
    if (mutex_lock(&motor_mutex) != MUTEX_OK) {
        return false;
    }

    motor_enter_state(state);

    mutex_unlock(&motor_mutex);

    return true;
}

bool motor_rearm(void) {
    return motor_request_state(MOTOR_ARMING);
}

bool motor_disarm(void) {
    return motor_request_state(MOTOR_DISARMED);
}

static void motor_update(void) {
    if (mutex_lock(&motor_mutex) != MUTEX_OK) {
        esc_stop_all();
        return;
    }

    uint32_t now = scheduler_get_tick_count();

    if (motor_state == MOTOR_ARMING && (now - motor_arm_start_tick) >= MOTOR_ARM_HOLD_MS) {
        esc_arm();
        motor_state = MOTOR_ARMED;
    }

    if (motor_state == MOTOR_ARMED) {
        bool stale = (now - motor_last_command_tick) >= MOTOR_COMMAND_TIMEOUT_MS;

        for (dshot_channel_t channel = DSHOT_CH1; channel < NUM_DSHOT_CHANNELS; channel++) {
            esc_set_throttle(channel, stale ? 0U : motor_percent[channel]);
        }
    } else {
        esc_stop_all();
    }

    mutex_unlock(&motor_mutex);
}

void motor_task(void) {
    for (;;) {
        motor_update();
        esc_send();
        task_delay(MOTOR_FRAME_INTERVAL_MS);
    }
}
