#include "esc_test_task.h"
#include "esc.h"
#include "scheduler.h"
#include <stdint.h>

#define ESC_TEST_FRAME_INTERVAL_MS  1U
#define ESC_TEST_ARM_HOLD_MS        10000U
#define ESC_TEST_IDLE_MS            1000U
#define ESC_TEST_THROTTLE_PERCENT   5U

static void esc_test_hold(uint32_t duration_ms) {
    uint32_t start = scheduler_get_tick_count();

    while ((scheduler_get_tick_count() - start) < duration_ms) {
        esc_send();
        task_delay(ESC_TEST_FRAME_INTERVAL_MS);
    }
}

void esc_test_init(void) {
    esc_init();
}

void esc_test_task(void) {
    esc_stop_all();
    esc_test_hold(ESC_TEST_ARM_HOLD_MS);

    esc_arm();

    for (dshot_channel_t channel = DSHOT_CH1; channel < NUM_DSHOT_CHANNELS; channel++) {
        esc_set_throttle(channel, ESC_TEST_THROTTLE_PERCENT * (ESC_THROTTLE_MAX / 100U));
    }

    for (;;) {
        esc_test_hold(ESC_TEST_IDLE_MS);
    }
}
