#include "comms_task.h"
#include "comms.h"
#include "protocol.h"
#include "msg_parse.h"
#include "msg_tx.h"
#include "motor_task.h"
#include "control_task.h"

static void reply_nack(uint8_t sequence, error_code error) {
    nack_payload payload = { sequence, (uint8_t) error };
    send_nack(&payload);
}

static void handle_motor_throttle(const frame *incoming_frame) {
    motor_throttle_payload payload;

    if (!parse_motor_throttle(incoming_frame, &payload)) {
        reply_nack(incoming_frame->sequence, ERROR_PAYLOAD_OVERSIZE);
        return;
    }

    if (!motor_set_throttle(&payload)) {
        reply_nack(incoming_frame->sequence, ERROR_INVALID_STATE);
        return;
    }

    ack_payload ack = { incoming_frame->sequence };
    send_ack(&ack);
}

static void handle_flight_state(const frame *incoming_frame) {
    flight_state_payload payload;

    if (!parse_flight_state(incoming_frame, &payload)) {
        reply_nack(incoming_frame->sequence, ERROR_PAYLOAD_OVERSIZE);
        return;
    }

    bool applied;

    switch (payload.state) {
        case FLIGHT_ARMED:
            applied = control_arm();
            break;

        case FLIGHT_DISARMED:
            control_disarm();
            applied = true;
            break;

        default:
            applied = false;
            break;
    }

    if (!applied) {
        reply_nack(incoming_frame->sequence, ERROR_INVALID_STATE);
        return;
    }

    ack_payload ack = { incoming_frame->sequence };
    send_ack(&ack);
}

static void handle_rc_channels(const frame *incoming_frame) {
    rc_channels_payload payload;

    if (!parse_rc_channels(incoming_frame, &payload)) {
        return;
    }

    control_set_rc(&payload);
}

void comms_task(void) {
    for (;;) {
        frame incoming_frame;

        if (!comms_receive(&incoming_frame)) {
            continue;
        }

        switch (incoming_frame.message_id) {
            case MSG_FLIGHT_STATE:
                handle_flight_state(&incoming_frame);
                break;

            case MSG_RC_CHANNELS:
                handle_rc_channels(&incoming_frame);
                break;

            case MSG_MOTOR_THROTTLE:
                handle_motor_throttle(&incoming_frame);
                break;

            default:
                reply_nack(incoming_frame.sequence, ERROR_UNKNOWN_MSG);
                break;
        }
    }
}
