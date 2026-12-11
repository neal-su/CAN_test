#ifndef SPI_H
#define SPI_H

#include <stdint.h>

void SPI1_Init(void);

uint8_t SPI1_Transfer(uint8_t data);

void SPI1_Transmit(uint8_t *data, uint16_t length);

void SPI1_Receive(uint8_t *buffer, uint16_t length);

void SPI1_WaitUntilReady(void);

// Interrupt-driven functions
uint8_t SPI1_Transfer_IT(
    const uint8_t *tx_buffer,
    uint8_t *rx_buffer,
    uint16_t length
);

uint8_t SPI1_IsBusy(void);

#endif