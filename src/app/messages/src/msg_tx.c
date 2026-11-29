#include "msg_tx.h"
#include "comms.h"

bool send_heartbeat(const heartbeat_payload *payload) {
    return comms_send(MSG_HEARTBEAT, payload, (uint8_t) sizeof(*payload));
}

bool send_ack(const ack_payload *payload) {
    return comms_send(MSG_ACK, payload, (uint8_t) sizeof(*payload));
}

bool send_nack(const nack_payload *payload) {
    return comms_send(MSG_NACK, payload, (uint8_t) sizeof(*payload));
}

bool send_rc_channels(const rc_channels_payload *payload) {
    return comms_send(MSG_RC_CHANNELS, payload, (uint8_t) sizeof(*payload));
}

bool send_flight_state(const flight_state_payload *payload) {
    return comms_send(MSG_FLIGHT_STATE, payload, (uint8_t) sizeof(*payload));
}

bool send_flight_mode(const flight_mode_payload *payload) {
    return comms_send(MSG_FLIGHT_MODE, payload, (uint8_t) sizeof(*payload));
}

bool send_bootloader_cmd(const bootloader_cmd_payload *payload) {
    return comms_send(MSG_BOOTLOADER_CMD, payload, (uint8_t) sizeof(*payload));
}

bool send_bootloader_data(const bootloader_data_payload *payload) {
    return comms_send(MSG_BOOTLOADER_DATA, payload, (uint8_t) sizeof(*payload));
}

bool send_telem_imu(const telem_imu_payload *payload) {
    return comms_send(MSG_TELEM_IMU, payload, (uint8_t) sizeof(*payload));
}

bool send_telem_gps(const telem_gps_payload *payload) {
    return comms_send(MSG_TELEM_GPS, payload, (uint8_t) sizeof(*payload));
}

bool send_telem_barometer(const telem_barometer_payload *payload) {
    return comms_send(MSG_TELEM_BAROMETER, payload, (uint8_t) sizeof(*payload));
}

bool send_telem_power(const telem_power_payload *payload) {
    return comms_send(MSG_TELEM_POWER, payload, (uint8_t) sizeof(*payload));
}

bool send_telem_lidar(const telem_lidar_payload *payload) {
    return comms_send(MSG_TELEM_LIDAR, payload, (uint8_t) sizeof(*payload));
}

bool send_log_string(const log_string_payload *payload) {
    return comms_send(MSG_LOG_STRING, payload, (uint8_t) sizeof(*payload));
}

bool send_log_value(const log_value_payload *payload) {
    return comms_send(MSG_LOG_VALUE, payload, (uint8_t) sizeof(*payload));
}

bool send_esp32_status(const esp32_status_payload *payload) {
    return comms_send(MSG_ESP32_STATUS, payload, (uint8_t) sizeof(*payload));
}

bool send_oled(const oled_payload *payload) {
    return comms_send(MSG_OLED, payload, (uint8_t) sizeof(*payload));
}

bool send_motor_throttle(const motor_throttle_payload *payload) {
    return comms_send(MSG_MOTOR_THROTTLE, payload, (uint8_t) sizeof(*payload));
}
