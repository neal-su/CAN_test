#include "ch32fun.h"
#include "spi.h"
#include <stdint.h>

// SPI status register bits
#define SPI_RXNE    (1U << 0)
#define SPI_TXE     (1U << 1)
#define SPI_BSY     (1U << 7)

// SPI control register bits
#define SPI_CPHA    (1U << 0)
#define SPI_CPOL    (1U << 1)
#define SPI_MSTR    (1U << 2)
#define SPI_SPE     (1U << 6)
#define SPI_SSI     (1U << 8)
#define SPI_SSM     (1U << 9)

// SPI interrupt bits
#define SPI_RXNEIE  (1U << 6)
#define SPI_TXEIE   (1U << 7)

// Chip select
#define SPI_CS_LOW()   (GPIOA->BCR = (1U << 4))
#define SPI_CS_HIGH()  (GPIOA->BSHR = (1U << 4))


// --------------------------------------------------
// SPI STATE
// --------------------------------------------------

typedef struct
{
    const uint8_t *tx_buffer;
    uint8_t *rx_buffer;

    uint16_t length;

    volatile uint16_t tx_index;
    volatile uint16_t rx_index;

    volatile uint8_t busy;

} SPI_State_t;


static SPI_State_t spi_state;


// --------------------------------------------------
// SPI INITIALIZATION
// --------------------------------------------------

void SPI1_Init(void)
{
    // Enable GPIOA clock
    RCC->APB2PCENR |= (1U << 2);

    // Enable SPI1 clock
    RCC->APB2PCENR |= (1U << 12);

    // Configure PA4 as CS output
    GPIOA->CFGLR &= ~(0xFU << 16);
    GPIOA->CFGLR |=  (0x2U << 16);

    SPI_CS_HIGH();

    // Configure PA5, PA6 and PA7
    GPIOA->CFGLR &= ~(
        (0xFU << 20) |
        (0xFU << 24) |
        (0xFU << 28)
    );

    // PA5 = SCK
    // PA6 = MISO
    // PA7 = MOSI

    GPIOA->CFGLR |=
        (0xBU << 20) |
        (0x4U << 24) |
        (0xBU << 28);

    // Reset SPI1
    RCC->APB2PRSTR |= (1U << 12);
    RCC->APB2PRSTR &= ~(1U << 12);

    SPI1->CTLR1 = 0;

    // SPI configuration
    SPI1->CTLR1 =
        SPI_CPHA |
        SPI_CPOL |
        SPI_MSTR |
        (3U << 3) |
        SPI_SSI |
        SPI_SSM;

    SPI1->CTLR2 = 0;

    spi_state.busy = 0;

    // Enable SPI1 interrupt in NVIC
    NVIC_EnableIRQ(SPI1_IRQn);

    // Enable SPI
    SPI1->CTLR1 |= SPI_SPE;
}


// --------------------------------------------------
// INTERRUPT-DRIVEN TRANSFER START
// --------------------------------------------------

uint8_t SPI1_Transfer_IT(
    const uint8_t *tx_buffer,
    uint8_t *rx_buffer,
    uint16_t length)
{
    if (spi_state.busy || length == 0)
    {
        return 0;
    }

    // Store transfer information
    spi_state.tx_buffer = tx_buffer;
    spi_state.rx_buffer = rx_buffer;

    spi_state.length = length;

    spi_state.tx_index = 0;
    spi_state.rx_index = 0;

    spi_state.busy = 1;

    // Select sensor
    SPI_CS_LOW();

    // Enable receive interrupt
    SPI1->CTLR2 |= SPI_RXNEIE;

    // Enable transmit-empty interrupt
    SPI1->CTLR2 |= SPI_TXEIE;

    return 1;
}


// --------------------------------------------------
// CHECK TRANSFER STATUS
// --------------------------------------------------

uint8_t SPI1_IsBusy(void)
{
    return spi_state.busy;
}


// --------------------------------------------------
// SPI INTERRUPT HANDLER
// --------------------------------------------------

void SPI1_IRQHandler(void) __attribute__((interrupt));

void SPI1_IRQHandler(void)
{
    uint16_t status = SPI1->STATR;

    // ----------------------------------------------
    // RECEIVE INTERRUPT
    // ----------------------------------------------

    if (status & SPI_RXNE)
    {
        uint8_t received = (uint8_t)SPI1->DATAR;

        if (spi_state.rx_buffer != 0)
        {
            spi_state.rx_buffer[spi_state.rx_index] = received;
        }

        spi_state.rx_index++;

        // All bytes received
        if (spi_state.rx_index >= spi_state.length)
        {
            // Disable SPI interrupts
            SPI1->CTLR2 &= ~(SPI_RXNEIE | SPI_TXEIE);

            // Wait for final SPI clock activity to finish
            while (SPI1->STATR & SPI_BSY)
            {
            }

            // Release sensor
            SPI_CS_HIGH();

            // Mark transfer complete
            spi_state.busy = 0;
        }
    }


    // ----------------------------------------------
    // TRANSMIT INTERRUPT
    // ----------------------------------------------

    if ((status & SPI_TXE) &&
        (SPI1->CTLR2 & SPI_TXEIE))
    {
        if (spi_state.tx_index < spi_state.length)
        {
            uint8_t tx_byte = 0x00;

            if (spi_state.tx_buffer != 0)
            {
                tx_byte =
                    spi_state.tx_buffer[spi_state.tx_index];
            }

            SPI1->DATAR = tx_byte;

            spi_state.tx_index++;
        }
        else
        {
            // No more bytes to transmit
            SPI1->CTLR2 &= ~SPI_TXEIE;
        }
    }
}


// --------------------------------------------------
// ORIGINAL POLLING FUNCTIONS
// --------------------------------------------------

// Kept for compatibility with the original project.

uint8_t SPI1_Transfer(uint8_t data)
{
    while (!(SPI1->STATR & SPI_TXE))
    {
    }

    SPI1->DATAR = data;

    while (!(SPI1->STATR & SPI_RXNE))
    {
    }

    return (uint8_t)SPI1->DATAR;
}


void SPI1_Transmit(uint8_t *data, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++)
    {
        SPI1_Transfer(data[i]);
    }
}


void SPI1_Receive(uint8_t *buffer, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++)
    {
        buffer[i] = SPI1_Transfer(0x00);
    }
}


void SPI1_WaitUntilReady(void)
{
    while (SPI1->STATR & SPI_BSY)
    {
    }
}