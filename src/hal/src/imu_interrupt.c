#include "imu_interrupt.h"
#include "semaphore.h"
#include "stm32f4xx_hal.h"

// The MPU6050 uses an INT interrupt that is configured to active low

static Semaphore imu_data_ready;

void imu_interrupt_init(void) {
    semaphore_init(&imu_data_ready, 1);
}

void imu_interrupt_wait(void) {
    semaphore_wait(&imu_data_ready);
}

// the MPU will drive INT low, signaling new data 
// is ready & triggering an EXTI callback
void HAL_GPIO_EXTI_Callback(uint16_t pin) {
    if (pin == GPIO_PIN_0) {
        semaphore_signal(&imu_data_ready);
    }
}
