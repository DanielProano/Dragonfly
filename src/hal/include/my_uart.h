// #ifndef MY_UART_H
// #define MY_UART_H
// 
// #include <stdint.h>
// #include <stdbool.h>
// 
// typedef enum {
//     UART_1,
//     UART_2,
//     NUM_UARTS,
// } uart_id_t;
// 
// bool uart_init(uart_id_t id);
// 
// /* Write data into uart buffers */
// bool uart_write(uart_id_t id, const uint8_t *data_addr, uint32_t data_len);
// 
// /* Read data out of uart buffers */
// bool uart_read(uart_id_t id, uint8_t *data_addr, uint32_t data_len);
// 
// #endif