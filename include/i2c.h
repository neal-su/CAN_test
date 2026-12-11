
#ifndef I2C_H
#define I2C_H

#include <stdint.h>

void I2C1_Init(void);

uint8_t I2C1_ReadRegister(
    uint8_t device_address,
    uint8_t register_address,
    uint8_t *data
);

uint8_t I2C1_ReadTwoBytes(
    uint8_t device_address,
    uint8_t register_address,
    uint8_t *data
);

#endif
