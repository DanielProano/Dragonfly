#ifndef COMMS_PROTOCOL_H
#define COMMS_PROTOCOL_H

#include "protocol.h"
#include <stdbool.h>

bool send_heartbeat(const heartbeat_payload *payload);
bool send_ack(const ack_payload *payload);
bool send_nack(const nack_payload *payload);
bool send_rc_channels(const rc_channels_payload *payload);
bool send_flight_state(const flight_state_payload *payload);
bool send_flight_mode(const flight_mode_payload *payload);
bool send_bootloader_cmd(const bootloader_cmd_payload *payload);
bool send_bootloader_data(const bootloader_data_payload *payload);
bool send_telem_imu(const telem_imu_payload *payload);
bool send_telem_gps(const telem_gps_payload *payload);
bool send_telem_barometer(const telem_barometer_payload *payload);
bool send_telem_power(const telem_power_payload *payload);
bool send_telem_lidar(const telem_lidar_payload *payload);
bool send_log_string(const log_string_payload *payload);
bool send_log_value(const log_value_payload *payload);
bool send_esp32_status(const esp32_status_payload *payload);
bool send_oled(const oled_payload *payload);
bool send_motor_throttle(const motor_throttle_payload *payload);

#endif
