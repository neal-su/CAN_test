#ifndef UART_H
#define UART_H

#include <stdint.h>

void UART1_Init(uint32_t baudrate);

void UART1_SendChar(char data);

void UART1_SendString(const char *str);

char UART1_ReceiveChar(void);

uint8_t UART1_Available(void);

void UART1_SendNumber(uint32_t number);

#endif