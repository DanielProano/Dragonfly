#include "uart.h"
#include "macros.h"
#include "mutex.h"
#include "semaphore.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <usart.h>

#define BUFFER_LEN 256

typedef enum {
    TX_BUFFER,
    RX_BUFFER,
} buffer_t;

typedef struct {
    uint8_t buffer[BUFFER_LEN];
    uint32_t head;
    Semaphore guard;
} uart_buffer_t;

typedef struct {
    UART_HandleTypeDef *handler;
    uart_buffer_t buffer_handler[2];
    Mutex tx_lock;
    Mutex rx_lock;
} uart_t;

static uart_t uarts[NUM_UARTS] = {
    [UART_1] = { .handler = &huart1 },
    [UART_2] = { .handler = &huart2 },
};

static uint32_t uart_rx_write_index(const uart_t *uart) {
    uint32_t remaining = __HAL_DMA_GET_COUNTER(uart->handler->hdmarx);
    return (BUFFER_LEN- remaining) % BUFFER_LEN;
}

bool uart_init(uart_id_t id) {
    uart_t *uart = &uarts[id];

    semaphore_init(&uart->buffer_handler[RX_BUFFER].guard, 1);
    semaphore_init(&uart->buffer_handler[TX_BUFFER].guard, 1);

    // Setup TX Buffer so it can write into buffer
    semaphore_signal(&uart->buffer_handler[TX_BUFFER].guard);

    uart->buffer_handler[RX_BUFFER].head = 0;
    memset(uart->buffer_handler[RX_BUFFER].buffer, 0, BUFFER_LEN);

    uart->buffer_handler[TX_BUFFER].head = 0;
    memset(uart->buffer_handler[TX_BUFFER].buffer, 0, BUFFER_LEN);

    mutex_init(&uart->tx_lock);
    mutex_init(&uart->rx_lock);

    // Point DMA at RX buffer, which internally has a write index it keeeps track of
    if (HAL_UARTEx_ReceiveToIdle_DMA(uart->handler, uart->buffer_handler[RX_BUFFER].buffer, BUFFER_LEN) != HAL_OK) {
        return false;
    }

    return true;
}

/* Write data from memory into uart buffers */
bool uart_write(uart_id_t id, const uint8_t *data, uint32_t data_len) {
    RETURN_IF_NULL(data, false);
    RETURN_IF_EMPTY(data_len, false);

    uart_t *uart = &uarts[id];

    mutex_lock(&uart->tx_lock);

    while (data_len > 0) {
        uint32_t chunk = data_len < BUFFER_LEN ? data_len : BUFFER_LEN;

        semaphore_wait(&uart->buffer_handler[TX_BUFFER].guard);

        memcpy(uart->buffer_handler[TX_BUFFER].buffer, data, chunk);

        if (HAL_UART_Transmit_DMA(uart->handler, uart->buffer_handler[TX_BUFFER].buffer, (uint16_t) chunk) != HAL_OK) {
            semaphore_signal(&uart->buffer_handler[TX_BUFFER].guard);
            mutex_unlock(&uart->tx_lock);
            return false;
        }

        data_len -= chunk;
        data += chunk;
    }

    mutex_unlock(&uart->tx_lock);

    return true;
}

/* Read data from uart buffers into memory */
bool uart_read(uart_id_t id, uint8_t *data, uint32_t data_len) {
    RETURN_IF_NULL(data, false);
    RETURN_IF_EMPTY(data_len, false);

    uart_t *uart = &uarts[id];

    mutex_lock(&uart->rx_lock);
    uint32_t received = 0;

    while (received < data_len) {
        if (uart_rx_write_index(uart) == uart->buffer_handler[RX_BUFFER].head) {
            semaphore_wait(&uart->buffer_handler[RX_BUFFER].guard);
            continue;
        }

        data[received++] = uart->buffer_handler[RX_BUFFER].buffer[uart->buffer_handler[RX_BUFFER].head];
        uart->buffer_handler[RX_BUFFER].head = (uart->buffer_handler[RX_BUFFER].head + 1) % BUFFER_LEN;
    }

    mutex_unlock(&uart->rx_lock);

    return true;
}

// Tx we send full length
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == NULL) {
        return;
    }

    uart_t *uart = NULL;
    for (int i = 0; i < NUM_UARTS; i++) {
        if (huart == uarts[i].handler) {
            uart = &uarts[i];
            break;
        }
    }

    if (uart == NULL) {
        return;
    }

    semaphore_signal(&uart->buffer_handler[TX_BUFFER].guard);
}

// RX we don't know total length, so we use an EventCallback
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
    if (huart == NULL) {
        return;
    }
    (void) size;

    uart_t *uart = NULL;
    for (int i = 0; i < NUM_UARTS; i++) {
        if (huart == uarts[i].handler) {
            uart = &uarts[i];
            break;
        }
    }

    if (uart == NULL) {
        return;
    }

    semaphore_signal(&uart->buffer_handler[RX_BUFFER].guard);
}

// claude written
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    uart_t *uart = NULL;
    for (int i = 0; i < NUM_UARTS; i++) {
        if (huart == uarts[i].handler) {
            uart = &uarts[i];
            break;
        }
    }

    if (uart == NULL) {
        return;
    }

    if (huart->RxState == HAL_UART_STATE_READY) {
        uart->buffer_handler[RX_BUFFER].head = 0;
        HAL_UARTEx_ReceiveToIdle_DMA(uart->handler, uart->buffer_handler[RX_BUFFER].buffer, BUFFER_LEN);
    }

    if (huart->gState == HAL_UART_STATE_READY) {
        semaphore_signal(&uart->buffer_handler[TX_BUFFER].guard);
    }

    semaphore_signal(&uart->buffer_handler[RX_BUFFER].guard);
}