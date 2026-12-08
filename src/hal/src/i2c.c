#include "i2c.h"
#include "Core/Inc/i2c.h"
#include <stm32f4xx_hal_i2c.h>

#define I2C_TIMEOUT_MS 2U

// We only need to be able to write registers on MPU6050
bool i2c_write_reg(uint8_t address, uint8_t reg, uint8_t value) {
    // according to hal, address is 7 bits shifted 1 to the left
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t) (address << 1), reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, I2C_TIMEOUT_MS) == HAL_OK;
}

bool i2c_read_regs(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length) {
    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t) (address << 1), reg, I2C_MEMADD_SIZE_8BIT, data, length, I2C_TIMEOUT_MS) == HAL_OK;
}
