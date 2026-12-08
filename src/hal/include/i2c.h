#ifndef I2C_H
#define I2C_H

#include <stdbool.h>
#include <stdint.h>

bool i2c_write_reg(uint8_t address, uint8_t reg, uint8_t value);
bool i2c_read_regs(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length);

#endif
