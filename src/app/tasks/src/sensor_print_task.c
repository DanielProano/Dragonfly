#include "sensor_print_task.h"
#include "crsf.h"
#include "imu_task.h"
#include "control_task.h"
#include "msg_tx.h"
#include "scheduler.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define SENSOR_PRINT_INTERVAL_MS    500U
#define SENSOR_PRINT_LINE_CHARS     17U
#define SENSOR_PRINT_CRSF_STALE_MS  500U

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

__attribute__((unused)) static void sensor_print_crsf(void) {
    int16_t channels[CRSF_NUM_CHANNELS];
    bool link_ok = !crsf_is_stale(SENSOR_PRINT_CRSF_STALE_MS);
    oled_payload payload = { 0 };

    crsf_get_channels(channels);

    snprintf(payload.text, sizeof(payload.text), "R%4d P%4d T%4d",
        channels[CH_ROLL], channels[CH_PITCH], channels[CH_THROTTLE]);
    sensor_print_line(&payload);

    snprintf(payload.text, sizeof(payload.text), "Y%4d A%4d %s",
        channels[CH_YAW], channels[CH_ARM], link_ok ? "OK" : "LOST");
    sensor_print_line(&payload);
}

static void sensor_print_send_imu_telemetry(const mpu6050_sample *sample) {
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
    mpu6050_sample sample;
    uint32_t sample_count;
    bool ready = imu_get_latest(&sample, &sample_count);
    control_status_t status = control_get_status();
    oled_payload payload = { 0 };

    snprintf(payload.text, sizeof(payload.text), "ID%02X %s T%.1f",
        imu_get_who_am_i(), ready ? "OK" : "FAIL", sample.temperature_c);
    sensor_print_line(&payload);

    snprintf(payload.text, sizeof(payload.text), "R%6.1f P%6.1f",
        status.roll_deg, status.pitch_deg);
    sensor_print_line(&payload);

    snprintf(payload.text, sizeof(payload.text), "Y%6.1f T%3d%%",
        status.yaw_deg, (int) (status.throttle * 100.0f));
    sensor_print_line(&payload);

    snprintf(payload.text, sizeof(payload.text), "%s",
        (status.flight_state == FLIGHT_ARMED) ? "ARMED" : "DISARMED");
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
