#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include "protocol.h"
#include <stdbool.h>

void motor_init(void);
void motor_task(void);
bool motor_set_throttle(const motor_throttle_payload *payload);
bool motor_rearm(void);
bool motor_disarm(void);

#endif
