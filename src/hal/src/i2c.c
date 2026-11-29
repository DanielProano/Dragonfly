#include "i2c.h"
#include "mutex.h"
#include "Core/Inc/i2c.h"

#define I2C_TIMEOUT_MS 10U

/* I2C1 is a single shared bus (barometer + IMU) read from two different
   tasks. Callers must wrap each full logical transaction - which may
   itself issue more than one i2c_start() for a repeated start - with
   i2c_lock()/i2c_unlock() so one task's transaction can't interleave
   with another's mid-byte. */
static Mutex i2c_mutex;

void i2c_init(void) {
    mutex_init(&i2c_mutex);
}

void i2c_lock(void) {
    mutex_lock(&i2c_mutex);
}

void i2c_unlock(void) {
    mutex_unlock(&i2c_mutex);
}

bool i2c_write(uint8_t address, const uint8_t *data, uint16_t length) {
    return HAL_I2C_Master_Transmit(&hi2c1, (uint16_t) (address << 1), (uint8_t *) data, length, I2C_TIMEOUT_MS) == HAL_OK;
}

bool i2c_read(uint8_t address, uint8_t *data, uint16_t length) {
    return HAL_I2C_Master_Receive(&hi2c1, (uint16_t) (address << 1), data, length, I2C_TIMEOUT_MS) == HAL_OK;
}

bool i2c_write_reg(uint8_t address, uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t) (address << 1), reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, I2C_TIMEOUT_MS) == HAL_OK;
}

bool i2c_read_regs(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length) {
    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t) (address << 1), reg, I2C_MEMADD_SIZE_8BIT, data, length, I2C_TIMEOUT_MS) == HAL_OK;
}
