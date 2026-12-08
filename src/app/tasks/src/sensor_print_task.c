#include "sensor_print_task.h"
#include "crsf.h"
#include "imu_task.h"
#include "control_task.h"
#include "msg_tx.h"
#include "scheduler.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define SENSOR_PRINT_INTERVAL_MS    500U
#define SENSOR_PRINT_LINE_CHARS     17U
#define SENSOR_PRINT_CRSF_STALE_MS  500U
#define SENSOR_PRINT_NUMBER_CHARS   16U

#define CH_ROLL     0
#define CH_PITCH    1
#define CH_THROTTLE 2
#define CH_YAW      3
#define CH_ARM      4

static void sensor_print_clear(void) {
    oled_payload payload = { .cmd = OLED_CLEAR };
    send_oled(&payload);
}

static void sensor_print_line(oled_payload *payload) {
    payload->cmd = OLED_PRINT;
    payload->text[SENSOR_PRINT_LINE_CHARS] = '\0';
    send_oled(payload);
}

static void sensor_print_append_char(oled_payload *payload, uint32_t *length, char c) {
    if (*length + 1U < sizeof(payload->text)) {
        payload->text[*length] = c;
        *length += 1U;
        payload->text[*length] = '\0';
    }
}

static void sensor_print_append(oled_payload *payload, uint32_t *length, const char *text, uint32_t width) {
    for (uint32_t pad = (uint32_t) strlen(text); pad < width; pad++) {
        sensor_print_append_char(payload, length, ' ');
    }

    while (*text != '\0') {
        sensor_print_append_char(payload, length, *text++);
    }
}

static void sensor_print_format_uint(char *out, uint32_t value) {
    char digits[SENSOR_PRINT_NUMBER_CHARS];
    uint32_t count = 0;

    do {
        digits[count++] = (char) ('0' + (value % 10U));
        value /= 10U;
    } while (value > 0U);

    for (uint32_t i = 0; i < count; i++) {
        out[i] = digits[count - 1U - i];
    }

    out[count] = '\0';
}

static void sensor_print_format_int(char out[SENSOR_PRINT_NUMBER_CHARS], int32_t value) {
    if (value < 0) {
        out[0] = '-';
        sensor_print_format_uint(&out[1], (uint32_t) (-(int64_t) value));
    } else {
        sensor_print_format_uint(out, (uint32_t) value);
    }
}

static void sensor_print_format_hex8(char out[SENSOR_PRINT_NUMBER_CHARS], uint8_t value) {
    static const char HEX_DIGITS[] = "0123456789ABCDEF";

    out[0] = HEX_DIGITS[value >> 4];
    out[1] = HEX_DIGITS[value & 0x0FU];
    out[2] = '\0';
}

__attribute__((unused)) static void sensor_print_crsf(void) {
    int16_t channels[CRSF_NUM_CHANNELS];
    bool link_ok = !crsf_is_stale(SENSOR_PRINT_CRSF_STALE_MS);
    oled_payload payload = { 0 };
    char number[SENSOR_PRINT_NUMBER_CHARS];
    uint32_t length = 0;

    crsf_get_channels(channels);

    sensor_print_format_int(number, channels[CH_ROLL]);
    sensor_print_append(&payload, &length, "R", 0U);
    sensor_print_append(&payload, &length, number, 4U);
    sensor_print_format_int(number, channels[CH_PITCH]);
    sensor_print_append(&payload, &length, " P", 0U);
    sensor_print_append(&payload, &length, number, 4U);
    sensor_print_format_int(number, channels[CH_THROTTLE]);
    sensor_print_append(&payload, &length, " T", 0U);
    sensor_print_append(&payload, &length, number, 4U);
    sensor_print_line(&payload);

    length = 0;
    sensor_print_format_int(number, channels[CH_YAW]);
    sensor_print_append(&payload, &length, "Y", 0U);
    sensor_print_append(&payload, &length, number, 4U);
    sensor_print_format_int(number, channels[CH_ARM]);
    sensor_print_append(&payload, &length, " A", 0U);
    sensor_print_append(&payload, &length, number, 4U);
    sensor_print_append(&payload, &length, link_ok ? " OK" : " LOST", 0U);
    sensor_print_line(&payload);
}

static void sensor_print_format_tenths(char out[SENSOR_PRINT_NUMBER_CHARS], float value) {
    float scaled = value * 10.0f;
    int32_t tenths = (int32_t) ((scaled < 0.0f) ? (scaled - 0.5f) : (scaled + 0.5f));
    uint32_t magnitude = (tenths < 0) ? (uint32_t) (-(int64_t) tenths) : (uint32_t) tenths;

    uint32_t length = 0;

    if (tenths < 0) {
        out[length++] = '-';
    }

    sensor_print_format_uint(&out[length], magnitude / 10U);
    length = (uint32_t) strlen(out);
    out[length++] = '.';
    out[length++] = (char) ('0' + (magnitude % 10U));
    out[length] = '\0';
}

static void sensor_print_send_imu_telemetry(const mpu_sample *sample) {
    telem_imu_payload payload = { 0 };

    payload.imu.timestamp = scheduler_get_tick_count();
    payload.imu.acceleration.x = sample->accel_g[0];
    payload.imu.acceleration.y = sample->accel_g[1];
    payload.imu.acceleration.z = sample->accel_g[2];
    payload.imu.gyro.x = sample->gyro_dps[0];
    payload.imu.gyro.y = sample->gyro_dps[1];
    payload.imu.gyro.z = sample->gyro_dps[2];

    send_telem_imu(&payload);
}

static void sensor_print_imu(void) {
    mpu_sample sample;
    uint32_t sample_count;
    bool ready = imu_get_latest(&sample, &sample_count);
    control_status_t status = control_get_status();
    oled_payload payload = { 0 };
    char temperature[SENSOR_PRINT_NUMBER_CHARS];
    char roll[SENSOR_PRINT_NUMBER_CHARS];
    char pitch[SENSOR_PRINT_NUMBER_CHARS];
    char yaw[SENSOR_PRINT_NUMBER_CHARS];
    char number[SENSOR_PRINT_NUMBER_CHARS];
    uint32_t length = 0;

    sensor_print_format_tenths(temperature, sample.temperature_c);
    sensor_print_format_tenths(roll, status.roll_deg);
    sensor_print_format_tenths(pitch, status.pitch_deg);
    sensor_print_format_tenths(yaw, status.yaw_deg);

    sensor_print_format_hex8(number, imu_get_who_am_i());
    sensor_print_append(&payload, &length, "ID", 0U);
    sensor_print_append(&payload, &length, number, 0U);
    sensor_print_append(&payload, &length, ready ? " OK T" : " FAIL T", 0U);
    sensor_print_append(&payload, &length, temperature, 0U);
    sensor_print_line(&payload);

    length = 0;
    sensor_print_append(&payload, &length, "R", 0U);
    sensor_print_append(&payload, &length, roll, 6U);
    sensor_print_append(&payload, &length, " P", 0U);
    sensor_print_append(&payload, &length, pitch, 6U);
    sensor_print_line(&payload);

    length = 0;
    sensor_print_format_int(number, (int32_t) (status.throttle * 100.0f));
    sensor_print_append(&payload, &length, "Y", 0U);
    sensor_print_append(&payload, &length, yaw, 6U);
    sensor_print_append(&payload, &length, " T", 0U);
    sensor_print_append(&payload, &length, number, 3U);
    sensor_print_append(&payload, &length, "%", 0U);
    sensor_print_line(&payload);

    length = 0;
    sensor_print_append(&payload, &length,
        (status.flight_state == FLIGHT_ARMED) ? "ARMED" : "DISARMED", 0U);
    sensor_print_line(&payload);

    if (ready) {
        sensor_print_send_imu_telemetry(&sample);
    }
}

void sensor_print_task(void) {
    for (;;) {
        sensor_print_clear();
        //sensor_print_crsf();
        sensor_print_imu();

        task_delay(SENSOR_PRINT_INTERVAL_MS);
    }
}
