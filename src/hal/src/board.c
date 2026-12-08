#include "board.h"
#include "Core/Inc/gpio.h"
#include "Core/Inc/dma.h"
#include "Core/Inc/i2c.h"
#include "Core/Inc/tim.h"
#include "Core/Inc/usart.h"
#include "scheduler.h"

#define I2C_RECOVERY_CLOCKS 9U
#define I2C_RECOVERY_HALF_PERIOD_LOOPS 200U
#define I2C1_SCL_PIN GPIO_PIN_6
#define I2C1_SDA_PIN GPIO_PIN_7

void SystemClock_Config(void);

static void board_i2c_delay(void) {
    for (volatile uint32_t i = 0; i < I2C_RECOVERY_HALF_PERIOD_LOOPS; i++) {
    }
}

static void board_i2c_bus_recover(void) {
    GPIO_InitTypeDef pins = {0};

    HAL_GPIO_WritePin(GPIOB, I2C1_SCL_PIN | I2C1_SDA_PIN, GPIO_PIN_SET);
    pins.Pin = I2C1_SCL_PIN | I2C1_SDA_PIN;
    pins.Mode = GPIO_MODE_OUTPUT_OD;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &pins);
    board_i2c_delay();

    for (uint32_t clock = 0; clock < I2C_RECOVERY_CLOCKS; clock++) {
        if (HAL_GPIO_ReadPin(GPIOB, I2C1_SDA_PIN) == GPIO_PIN_SET) {
            break;
        }

        HAL_GPIO_WritePin(GPIOB, I2C1_SCL_PIN, GPIO_PIN_RESET);
        board_i2c_delay();
        HAL_GPIO_WritePin(GPIOB, I2C1_SCL_PIN, GPIO_PIN_SET);
        board_i2c_delay();
    }

    HAL_GPIO_WritePin(GPIOB, I2C1_SCL_PIN, GPIO_PIN_RESET);
    board_i2c_delay();
    HAL_GPIO_WritePin(GPIOB, I2C1_SDA_PIN, GPIO_PIN_RESET);
    board_i2c_delay();
    HAL_GPIO_WritePin(GPIOB, I2C1_SCL_PIN, GPIO_PIN_SET);
    board_i2c_delay();
    HAL_GPIO_WritePin(GPIOB, I2C1_SDA_PIN, GPIO_PIN_SET);
    board_i2c_delay();
}

void board_init(void) {
    // Taken from vendor main.c

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    board_i2c_bus_recover();
    MX_I2C1_Init();
    MX_TIM3_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
}

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority) {
    (void) TickPriority;
    return HAL_OK;
}

uint32_t HAL_GetTick(void) {
    return scheduler_get_tick_count();
}
