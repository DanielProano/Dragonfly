#include "msg_parse.h"
#include "macros.h"
#include <string.h>

static bool parse_payload(const frame *in_frame, uint8_t id, void *out) {
    RETURN_IF_NULL(in_frame, false);
    RETURN_IF_NULL(out, false);

    if (in_frame->message_id != id) {
        return false;
    }

    if (in_frame->payload_len != MSG_PAYLOAD_SIZE[id]) {
        return false;
    }

    memcpy(out, in_frame->payload, MSG_PAYLOAD_SIZE[id]);

    return true;
}

bool parse_heartbeat(const frame *in_frame, heartbeat_payload *out) {
    return parse_payload(in_frame, MSG_HEARTBEAT, out);
}

bool parse_ack(const frame *in_frame, ack_payload *out) {
    return parse_payload(in_frame, MSG_ACK, out);
}

bool parse_nack(const frame *in_frame, nack_payload *out) {
    return parse_payload(in_frame, MSG_NACK, out);
}

bool parse_rc_channels(const frame *in_frame, rc_channels_payload *out) {
    return parse_payload(in_frame, MSG_RC_CHANNELS, out);
}

bool parse_flight_state(const frame *in_frame, flight_state_payload *out) {
    return parse_payload(in_frame, MSG_FLIGHT_STATE, out);
}

bool parse_flight_mode(const frame *in_frame, flight_mode_payload *out) {
    return parse_payload(in_frame, MSG_FLIGHT_MODE, out);
}

bool parse_bootloader_cmd(const frame *in_frame, bootloader_cmd_payload *out) {
    return parse_payload(in_frame, MSG_BOOTLOADER_CMD, out);
}

bool parse_bootloader_data(const frame *in_frame, bootloader_data_payload *out) {
    return parse_payload(in_frame, MSG_BOOTLOADER_DATA, out);
}

bool parse_telem_imu(const frame *in_frame, telem_imu_payload *out) {
    return parse_payload(in_frame, MSG_TELEM_IMU, out);
}

bool parse_telem_gps(const frame *in_frame, telem_gps_payload *out) {
    return parse_payload(in_frame, MSG_TELEM_GPS, out);
}

bool parse_telem_barometer(const frame *in_frame, telem_barometer_payload *out) {
    return parse_payload(in_frame, MSG_TELEM_BAROMETER, out);
}

bool parse_telem_power(const frame *in_frame, telem_power_payload *out) {
    return parse_payload(in_frame, MSG_TELEM_POWER, out);
}

bool parse_telem_lidar(const frame *in_frame, telem_lidar_payload *out) {
    return parse_payload(in_frame, MSG_TELEM_LIDAR, out);
}

bool parse_log_string(const frame *in_frame, log_string_payload *out) {
    if (!parse_payload(in_frame, MSG_LOG_STRING, out)) {
        return false;
    }

    out->text[PAYLOAD_TEXT_SIZE - 1] = '\0';

    return true;
}

bool parse_log_value(const frame *in_frame, log_value_payload *out) {
    return parse_payload(in_frame, MSG_LOG_VALUE, out);
}

bool parse_esp32_status(const frame *in_frame, esp32_status_payload *out) {
    return parse_payload(in_frame, MSG_ESP32_STATUS, out);
}

bool parse_oled(const frame *in_frame, oled_payload *out) {
    if (!parse_payload(in_frame, MSG_OLED, out)) {
        return false;
    }

    out->text[PAYLOAD_TEXT_SIZE - 1] = '\0';

    return true;
}

bool parse_motor_throttle(const frame *in_frame, motor_throttle_payload *out) {
    return parse_payload(in_frame, MSG_MOTOR_THROTTLE, out);
}
