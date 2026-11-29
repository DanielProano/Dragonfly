#ifndef MSG_PARSE_H
#define MSG_PARSE_H

#include "protocol.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool parse_heartbeat(const frame *in_frame, heartbeat_payload *out);
bool parse_ack(const frame *in_frame, ack_payload *out);
bool parse_nack(const frame *in_frame, nack_payload *out);
bool parse_rc_channels(const frame *in_frame, rc_channels_payload *out);
bool parse_flight_state(const frame *in_frame, flight_state_payload *out);
bool parse_flight_mode(const frame *in_frame, flight_mode_payload *out);
bool parse_bootloader_cmd(const frame *in_frame, bootloader_cmd_payload *out);
bool parse_bootloader_data(const frame *in_frame, bootloader_data_payload *out);
bool parse_telem_imu(const frame *in_frame, telem_imu_payload *out);
bool parse_telem_gps(const frame *in_frame, telem_gps_payload *out);
bool parse_telem_barometer(const frame *in_frame, telem_barometer_payload *out);
bool parse_telem_power(const frame *in_frame, telem_power_payload *out);
bool parse_telem_lidar(const frame *in_frame, telem_lidar_payload *out);
bool parse_log_string(const frame *in_frame, log_string_payload *out);
bool parse_log_value(const frame *in_frame, log_value_payload *out);
bool parse_esp32_status(const frame *in_frame, esp32_status_payload *out);
bool parse_oled(const frame *in_frame, oled_payload *out);
bool parse_motor_throttle(const frame *in_frame, motor_throttle_payload *out);

#endif
