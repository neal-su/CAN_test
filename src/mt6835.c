#include "ch32fun.h"
#include "spi.h"
#include "mt6835.h"

#define MT6835_CS_PIN 4

// --------------------------------------------------
// CHIP SELECT
// --------------------------------------------------

static void MT6835_CS_Low(void)
{
    GPIOA->BCR = (1U << MT6835_CS_PIN);
}

static void MT6835_CS_High(void)
{
    GPIOA->BSHR = (1U << MT6835_CS_PIN);
}


// --------------------------------------------------
// INITIALIZATION
// --------------------------------------------------

void MT6835_Init(void)
{
    // Initialize SPI and configure CS
    SPI1_Init();

    MT6835_CS_High();
}


// --------------------------------------------------
// ORIGINAL POLLING READ
// --------------------------------------------------

uint32_t MT6835_ReadRawAngle(void)
{
    uint8_t byte1;
    uint8_t byte2;
    uint8_t byte3;
    uint8_t byte4;

    MT6835_CS_Low();

    SPI1_Transfer(0xA0);
    SPI1_Transfer(0x03);

    byte1 = SPI1_Transfer(0x00);
    byte2 = SPI1_Transfer(0x00);
    byte3 = SPI1_Transfer(0x00);
    byte4 = SPI1_Transfer(0x00);

    SPI1_WaitUntilReady();

    MT6835_CS_High();

    uint32_t raw_angle =
        ((uint32_t)byte1 << 13) |
        ((uint32_t)byte2 << 5) |
        ((uint32_t)byte3 >> 3);

    (void)byte4;

    return raw_angle;
}


// --------------------------------------------------
// ORIGINAL ANGLE CONVERSION
// --------------------------------------------------

float MT6835_ReadAngle(void)
{
    uint32_t raw = MT6835_ReadRawAngle();

    return ((float)raw * 360.0f) / 2097152.0f;
}


// --------------------------------------------------
// INTERRUPT-DRIVEN READ
// --------------------------------------------------

static const uint8_t tx_frame[6] =
{
    0xA0,
    0x03,
    0x00,
    0x00,
    0x00,
    0x00
};

static uint8_t rx_frame[6];
static volatile uint8_t read_pending = 0;

// Start one sensor read. A completed but not-yet-consumed sample is kept
// pending, so the 1 ms timer cannot overwrite it before main() reads it.
uint8_t MT6835_TriggerRead(void)
{
    if (read_pending || SPI1_IsBusy())
        return 0;

    if (SPI1_Transfer_IT(tx_frame, rx_frame, 6))
    {
        read_pending = 1;
        return 1;
    }

    return 0;
}

// Return a sample exactly once, and only after its SPI transfer has finished.
uint8_t MT6835_GetRawAngleIfReady(uint32_t *raw_angle)
{
    if ((raw_angle == 0) || !read_pending || SPI1_IsBusy())
        return 0;

    *raw_angle =
        ((uint32_t)rx_frame[2] << 13) |
        ((uint32_t)rx_frame[3] << 5) |
        ((uint32_t)rx_frame[4] >> 3);

    read_pending = 0;
    return 1;
}
