// #include "my_uart.h"
// #include "macros.h"
// #include "mutex.h"
// #include "semaphore.h"
// #include <stdbool.h>
// #include <stdint.h>
// #include <string.h>
// #include <usart.h>
// 
// #define BUFFER_LEN 256
// 
// typedef enum {
//     TX_BUFFER,
//     RX_BUFFER,
// } buffer_t;
// 
// typedef struct {
//     uint8_t buffer[BUFFER_LEN];
//     uint32_t tail;
//     uint32_t head;
//     Semaphore guard;
// } uart_buffer_t;
// 
// typedef struct {
//     UART_HandleTypeDef *handler;
//     uart_buffer_t buffer_handler[2];
// } uart_t;
// 
// static uart_t uarts[NUM_UARTS] = {
//     [UART_1] = { .handler = &huart1 },
//     [UART_2] = { .handler = &huart2 },
// };
// 
// static Mutex tx_lock;
// static Mutex rx_lock;
// 
// bool uart_init(uart_id_t id) {
//     uart_t *uart = &uarts[id];
// 
//     semaphore_init(&uart->buffer_handler[RX_BUFFER].guard, 1);
//     semaphore_init(&uart->buffer_handler[TX_BUFFER].guard, 1);
// 
//     // Setup TX Buffer so it can write into buffer
//     semaphore_signal(&uart->buffer_handler[TX_BUFFER].guard);
// 
//     uart->buffer_handler[RX_BUFFER].head = 0;
//     uart->buffer_handler[RX_BUFFER].tail = 0;
//     memset(uart->buffer_handler[RX_BUFFER].buffer, 0, BUFFER_LEN);
// 
//     uart->buffer_handler[TX_BUFFER].head = 0;
//     uart->buffer_handler[TX_BUFFER].tail = 0;
//     memset(uart->buffer_handler[TX_BUFFER].buffer, 0, BUFFER_LEN);
// 
//     mutex_init(&tx_lock);
//     mutex_init(&rx_lock);
// 
//     // Point DMA at RX buffer
//     if (HAL_UARTEx_ReceiveToIdle_DMA(uart->handler, uart->buffer_handler[RX_BUFFER].buffer, BUFFER_LEN) != HAL_OK) {
//         return false;
//     }
// 
//     return true;
// }
// 
// /* Write data from memory into uart buffers */
// bool uart_write(uart_id_t id, const uint8_t *data, uint32_t data_len) {
//     RETURN_IF_NULL(data, false);
//     RETURN_IF_EMPTY(data_len, false);
// 
//     mutex_lock(&tx_lock);
// 
//     uart_t *uart = &uarts[id];
// 
//     while (data_len > 0) {
//         uint32_t chunk = data_len < BUFFER_LEN ? data_len : BUFFER_LEN;
// 
//         semaphore_wait(&uart->buffer_handler[TX_BUFFER].guard);
// 
//         memcpy(uart->buffer_handler[TX_BUFFER].buffer, data, chunk);
// 
//         if (HAL_UART_Transmit_DMA(uart->handler, data, (uint16_t) data_len) != HAL_OK) {
//             semaphore_signal(&uart->buffer_handler[TX_BUFFER].guard);
//             return false;
//         }
// 
//         data_len -= chunk;
//         data += chunk;
//     }
// 
//     mutex_unlock(&tx_lock);
// 
//     return true;
// }
// 
// /* Read data from uart buffers into memory */
// bool uart_read(uart_id_t id, uint8_t *data, uint32_t data_len) {
//     RETURN_IF_NULL(data, false);
//     RETURN_IF_EMPTY(data_len, false);
// 
//     mutex_lock(&rx_lock);
// 
//     uart_t *uart = &uarts[id];
// 
//     while (data_len > 0) {
//         uart->handler = 0;
//     }
// 
//     return true;
// }