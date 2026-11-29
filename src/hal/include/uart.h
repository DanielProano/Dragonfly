#ifndef UART_H
#define UART_H

#include <stdint.h>

typedef enum {
    UART_1,
    UART_2,
    NUM_UARTS
} uart_id_t;

void uart_init(uart_id_t id);
void uart_write(uart_id_t id, const uint8_t *data, uint32_t length);
void uart_read(uart_id_t id, uint8_t *data, uint32_t length);

#endif
