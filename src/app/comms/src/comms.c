#include <string.h>

#include "comms.h"
#include "mutex.h"
#include "protocol.h"
#include "protocol_codec.h"
#include "uart.h"
#include "macros.h"

static Mutex comms_tx_mutex;
static uint8_t comms_sequence;
static bool g_initialized = false;

#define COMMS_UART_ID           UART_2

void comms_init(void) {
    protocol_frame_init();
    uart_init(COMMS_UART_ID);
    mutex_init(&comms_tx_mutex);
    comms_sequence = 0;
    g_initialized = true;
}

bool comms_send(uint8_t msg_id, const void *payload, uint8_t payload_len) {
    RETURN_IF_NULL(payload, false);
    RETURN_IF_EMPTY(payload_len, false);

    if (!g_initialized) {
        return false;
    }

    if (payload_len > PAYLOAD_MAX_SIZE) {
        return false;
    }

    if (mutex_lock(&comms_tx_mutex) != MUTEX_OK) {
        return false;
    }

    frame comms_frame;

    comms_frame.start_byte = PROTOCOL_START_BYTE;
    comms_frame.version = PROTOCOL_VERSION;
    comms_frame.message_id = msg_id;
    comms_frame.sequence = comms_sequence++;
    comms_frame.payload_len = payload_len;
    
    memcpy(comms_frame.payload, payload, payload_len);

    uint8_t buffer[sizeof(frame)];
    int encoded_len = protocol_frame_encode(buffer, sizeof(buffer), &comms_frame);

    if (encoded_len > 0) {
        uart_write(COMMS_UART_ID, buffer, (uint32_t) encoded_len);
    }

    if (mutex_unlock(&comms_tx_mutex) != MUTEX_OK) {
        return false;
    }

    return encoded_len > 0;
}

bool comms_receive(frame *out_frame) {
    RETURN_IF_NULL(out_frame, false);

    if (!g_initialized) {
        return false;
    }

    uint8_t buffer[sizeof(frame)];
    uart_read(COMMS_UART_ID, &buffer[0], 1);

    if (buffer[0] != PROTOCOL_START_BYTE) {
        return false;
    }

    uart_read(COMMS_UART_ID, &buffer[1], TOTAL_HEADER_BYTE_SIZE - 1);

    uint8_t payload_len = buffer[TOTAL_HEADER_BYTE_SIZE - 1];

    if (payload_len > PAYLOAD_MAX_SIZE) {
        return false;
    }

    uint32_t remaining = (uint32_t) payload_len + sizeof(out_frame->crc);

    uart_read(COMMS_UART_ID, &buffer[TOTAL_HEADER_BYTE_SIZE], remaining);

    return protocol_frame_decode(out_frame, buffer, TOTAL_HEADER_BYTE_SIZE + remaining) >= 0;
}
