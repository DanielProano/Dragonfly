#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "protocol.h"
#include "motor_mix.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float throttle;
    uint8_t flight_state;
    uint32_t motor_throttle[NUM_MOTORS];
} control_status_t;

void control_init(void);
void control_task(void);
bool control_arm(void);
void control_disarm(void);
void control_set_rc(const rc_channels_payload *payload);
control_status_t control_get_status(void);

#endif
