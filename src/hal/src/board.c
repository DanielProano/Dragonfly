#include "board.h"
#include "Core/Inc/gpio.h"
#include "Core/Inc/dma.h"
#include "Core/Inc/i2c.h"
#include "Core/Inc/tim.h"
#include "Core/Inc/usart.h"

extern TIM_HandleTypeDef htim11;

void SystemClock_Config(void);

void board_init(void) {
    // Taken from vendor main.c

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_I2C1_Init();
    MX_TIM3_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
}

void TIM1_TRG_COM_TIM11_IRQHandler(void) {
    HAL_TIM_IRQHandler(&htim11);
}
