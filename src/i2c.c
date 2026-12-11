
#include "ch32fun.h"
#include "i2c.h"
#include <stdint.h>

#define I2C_TIMEOUT 1000000U

// I2C status register flags
#define I2C_SB       (1U << 0)
#define I2C_ADDR     (1U << 1)
#define I2C_BTF      (1U << 2)
#define I2C_RXNE     (1U << 6)
#define I2C_TXE      (1U << 7)

// I2C control register flags
#define I2C_PE       (1U << 0)
#define I2C_START    (1U << 8)
#define I2C_STOP     (1U << 9)
#define I2C_ACK      (1U << 10)
#define I2C_POS      (1U << 11)

// I2C error flags
#define I2C_ERROR_FLAGS ((1U << 8) | (1U << 9) | (1U << 10))


// Wait for a particular I2C status flag
static uint8_t I2C_WaitFlag(uint16_t flag)
{
    uint32_t timeout = I2C_TIMEOUT;

    while (!(I2C1->STAR1 & flag))
    {
        if (I2C1->STAR1 & I2C_ERROR_FLAGS)
            return 0;

        if (--timeout == 0)
            return 0;
    }

    return 1;
}


// Clear I2C error flags
static void I2C_ClearErrors(void)
{
    I2C1->STAR1 &= ~I2C_ERROR_FLAGS;
}


// Wait until the I2C bus is free
static uint8_t I2C_WaitBusFree(void)
{
    uint32_t timeout = I2C_TIMEOUT;

    while (I2C1->STAR2 & (1U << 1))
    {
        if (--timeout == 0)
            return 0;
    }

    return 1;
}


// Initialise I2C1
void I2C1_Init(void)
{
    // Enable GPIOB clock
    RCC->APB2PCENR |= (1U << 3);

    // Enable I2C1 clock
    RCC->APB1PCENR |= (1U << 21);

    // Reset I2C1 peripheral
    RCC->APB1PRSTR |= (1U << 21);
    RCC->APB1PRSTR &= ~(1U << 21);

    // Configure PB6 and PB7 as alternate-function
    // open-drain outputs, 50 MHz
    GPIOB->CFGLR &= ~((0xFU << 24) | (0xFU << 28));
    GPIOB->CFGLR |=  ((0xFU << 24) | (0xFU << 28));

    // Disable I2C before configuration
    I2C1->CTLR1 &= ~I2C_PE;

    // APB1 clock = 36 MHz (HCLK 144 MHz divided by 4).
    I2C1->CTLR2 = 36;

    // Standard mode, 100 kHz: CCR = PCLK1 / (2 * 100 kHz).
    I2C1->CKCFGR = 180;

    // Standard-mode maximum rise time: TRISE = PCLK1(MHz) + 1.
    I2C1->RTR = 37;

    // ACK enabled, POS disabled
    I2C1->CTLR1 &= ~I2C_POS;
    I2C1->CTLR1 |= I2C_ACK;

    // Enable I2C peripheral
    I2C1->CTLR1 |= I2C_PE;
}


// Read one byte from an I2C register
uint8_t I2C1_ReadRegister(
    uint8_t device_address,
    uint8_t register_address,
    uint8_t *data
)
{
    if (!I2C_WaitBusFree())
        return 0;

    I2C_ClearErrors();

    I2C1->CTLR1 &= ~I2C_POS;
    I2C1->CTLR1 |= I2C_ACK;

    // Generate START
    I2C1->CTLR1 |= I2C_START;

    if (!I2C_WaitFlag(I2C_SB))
        goto error;

    // Send slave address + WRITE
    I2C1->DATAR = (device_address << 1);

    if (!I2C_WaitFlag(I2C_ADDR))
        goto error;

    // Clear ADDR flag
    (void)I2C1->STAR1;
    (void)I2C1->STAR2;

    // Send register address
    I2C1->DATAR = register_address;

    if (!I2C_WaitFlag(I2C_BTF))
        goto error;

    // Generate repeated START
    I2C1->CTLR1 |= I2C_START;

    if (!I2C_WaitFlag(I2C_SB))
        goto error;

    // Send slave address + READ
    I2C1->DATAR = (device_address << 1) | 1U;

    if (!I2C_WaitFlag(I2C_ADDR))
        goto error;

    // Disable ACK for single-byte reception
    I2C1->CTLR1 &= ~I2C_ACK;

    // Clear ADDR flag
    (void)I2C1->STAR1;
    (void)I2C1->STAR2;

    // Generate STOP
    I2C1->CTLR1 |= I2C_STOP;

    // Wait for received byte
    if (!I2C_WaitFlag(I2C_RXNE))
        goto error;

    // Read received byte
    *data = (uint8_t)I2C1->DATAR;

    // Restore ACK
    I2C1->CTLR1 |= I2C_ACK;

    return 1;

error:

    I2C1->CTLR1 |= I2C_STOP;
    I2C1->CTLR1 &= ~I2C_POS;
    I2C1->CTLR1 |= I2C_ACK;

    I2C_ClearErrors();

    return 0;
}


// Read two consecutive bytes from an I2C register
uint8_t I2C1_ReadTwoBytes(
    uint8_t device_address,
    uint8_t register_address,
    uint8_t *data
)
{
    if (!I2C_WaitBusFree())
        return 0;

    I2C_ClearErrors();

    // Enable ACK and POS mode for two-byte reception
    I2C1->CTLR1 |= I2C_ACK;
    I2C1->CTLR1 |= I2C_POS;

    // Generate START
    I2C1->CTLR1 |= I2C_START;

    if (!I2C_WaitFlag(I2C_SB))
        goto error;

    // Send slave address + WRITE
    I2C1->DATAR = (device_address << 1);

    if (!I2C_WaitFlag(I2C_ADDR))
        goto error;

    // Clear ADDR flag
    (void)I2C1->STAR1;
    (void)I2C1->STAR2;

    // Send starting register address
    I2C1->DATAR = register_address;

    if (!I2C_WaitFlag(I2C_BTF))
        goto error;

    // Generate repeated START
    I2C1->CTLR1 |= I2C_START;

    if (!I2C_WaitFlag(I2C_SB))
        goto error;

    // Send slave address + READ
    I2C1->DATAR = (device_address << 1) | 1U;

    if (!I2C_WaitFlag(I2C_ADDR))
        goto error;

    // Clear ADDR flag
    (void)I2C1->STAR1;
    (void)I2C1->STAR2;

    // Disable ACK to NACK the second byte
    I2C1->CTLR1 &= ~I2C_ACK;

    // Wait until both bytes have been received
    if (!I2C_WaitFlag(I2C_BTF))
        goto error;

    // Generate STOP before reading the two bytes
    I2C1->CTLR1 |= I2C_STOP;

    // Read first byte
    data[0] = (uint8_t)I2C1->DATAR;

    // Read second byte
    data[1] = (uint8_t)I2C1->DATAR;

    // Restore ACK and disable POS mode
    I2C1->CTLR1 &= ~I2C_POS;
    I2C1->CTLR1 |= I2C_ACK;

    return 1;

error:

    I2C1->CTLR1 |= I2C_STOP;
    I2C1->CTLR1 &= ~I2C_POS;
    I2C1->CTLR1 |= I2C_ACK;

    I2C_ClearErrors();

    return 0;
}


