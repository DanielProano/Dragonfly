#include "imu_interrupt.h"
#include "semaphore.h"
#include "stm32f4xx_hal.h"

/* BNO08x INT pin -> PA0. Sensor drives it push-pull, active low, to
   signal a new report is ready to be read over I2C. */

static Semaphore imu_data_ready;

void imu_interrupt_init(void) {
    semaphore_init(&imu_data_ready, 1);
}

void imu_interrupt_wait(void) {
    semaphore_wait(&imu_data_ready);
}

void HAL_GPIO_EXTI_Callback(uint16_t pin) {
    if (pin == GPIO_PIN_0) {
        semaphore_signal(&imu_data_ready);
    }
}
