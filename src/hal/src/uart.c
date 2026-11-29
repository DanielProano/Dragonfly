#include "uart.h"
#include "semaphore.h"
#include "Core/Inc/usart.h"
#include <stddef.h>
#include <string.h>

#define UART_RX_BUFFER_SIZE 256U
#define UART_TX_BUFFER_SIZE 256U

typedef struct {
    UART_HandleTypeDef *handle;

    uint8_t rx_buffer[UART_RX_BUFFER_SIZE];
    uint32_t rx_read_index;
    Semaphore rx_ready;

    uint8_t tx_buffer[UART_TX_BUFFER_SIZE];
    Semaphore tx_done;
} uart_t;

static uart_t uarts[NUM_UARTS] = {
    [UART_1] = { .handle = &huart1 },
    [UART_2] = { .handle = &huart2 },
};

static uart_t *uart_from_handle(UART_HandleTypeDef *handle) {
    for (uint32_t id = 0; id < NUM_UARTS; id++) {
        if (uarts[id].handle == handle) {
            return &uarts[id];
        }
    }

    return NULL;
}

static uint32_t uart_rx_write_index(const uart_t *uart) {
    uint32_t remaining = __HAL_DMA_GET_COUNTER(uart->handle->hdmarx);
    return (UART_RX_BUFFER_SIZE - remaining) % UART_RX_BUFFER_SIZE;
}

static void uart_start_rx(uart_t *uart) {
    uart->rx_read_index = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(uart->handle, uart->rx_buffer, UART_RX_BUFFER_SIZE);
}

void uart_init(uart_id_t id) {
    uart_t *uart = &uarts[id];

    semaphore_init(&uart->rx_ready, 1);
    semaphore_init(&uart->tx_done, 1);
    semaphore_signal(&uart->tx_done);

    uart_start_rx(uart);
}

void uart_write(uart_id_t id, const uint8_t *data, uint32_t length) {
    uart_t *uart = &uarts[id];

    while (length > 0) {
        uint32_t chunk = (length < UART_TX_BUFFER_SIZE) ? length : UART_TX_BUFFER_SIZE;

        semaphore_wait(&uart->tx_done);

        memcpy(uart->tx_buffer, data, chunk);

        if (HAL_UART_Transmit_DMA(uart->handle, uart->tx_buffer, (uint16_t) chunk) != HAL_OK) {
            semaphore_signal(&uart->tx_done);
        }

        data += chunk;
        length -= chunk;
    }
}

void uart_read(uart_id_t id, uint8_t *data, uint32_t length) {
    uart_t *uart = &uarts[id];
    uint32_t received = 0;

    while (received < length) {
        if (uart->rx_read_index == uart_rx_write_index(uart)) {
            semaphore_wait(&uart->rx_ready);
            continue;
        }

        data[received++] = uart->rx_buffer[uart->rx_read_index];
        uart->rx_read_index = (uart->rx_read_index + 1) % UART_RX_BUFFER_SIZE;
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *handle, uint16_t size) {
    uart_t *uart = uart_from_handle(handle);
    (void) size;

    if (uart != NULL) {
        semaphore_signal(&uart->rx_ready);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *handle) {
    uart_t *uart = uart_from_handle(handle);

    if (uart != NULL) {
        semaphore_signal(&uart->tx_done);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle) {
    uart_t *uart = uart_from_handle(handle);

    if (uart == NULL) {
        return;
    }

    if (handle->RxState == HAL_UART_STATE_READY) {
        uart_start_rx(uart);
    }

    if (handle->gState == HAL_UART_STATE_READY) {
        semaphore_signal(&uart->tx_done);
    }

    semaphore_signal(&uart->rx_ready);
}
