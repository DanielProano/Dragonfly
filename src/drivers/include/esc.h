#ifndef ESC_H
#define ESC_H

#include "dshot.h"

#define ESC_THROTTLE_MAX 2000U

void esc_init(void);
void esc_arm(void);
void esc_disarm(void);
void esc_set_throttle(dshot_channel_t channel, uint32_t throttle);
void esc_stop_all(void);
void esc_send(void);

#endif
