#include "ch32fun.h"
#include "uart.h"
#include "clock.h"

void UART1_Init(uint32_t baudrate)
{
    // Enable GPIOA clock
    RCC->APB2PCENR |= (1U << 2);

    // Enable USART1 clock
    RCC->APB2PCENR |= (1U << 14);

    // PA9 = Alternate function push-pull
    GPIOA->CFGHR &= ~(0xFU << 4);
    GPIOA->CFGHR |=  (0xAU << 4);

    // PA10 = Floating input
    GPIOA->CFGHR &= ~(0xFU << 8);
    GPIOA->CFGHR |=  (0x4U << 8);

    // Reset USART1
    RCC->APB2PRSTR |= (1U << 14);
    RCC->APB2PRSTR &= ~(1U << 14);

    USART1->CTLR1 = 0;

    // APB2 clock = 144 MHz
    USART1->BRR =
        (SYSTEM_FREQUENCY + baudrate / 2) / baudrate;

    USART1->CTLR2 = 0;
    USART1->CTLR3 = 0;

    // Enable USART, transmitter and receiver
    USART1->CTLR1 =
        (1U << 13) |
        (1U << 3)  |
        (1U << 2);
}


void UART1_SendChar(char data)
{
    while (!(USART1->STATR & (1U << 7)))
    {
    }

    USART1->DATAR = (uint8_t)data;
}


void UART1_SendString(const char *str)
{
    while (*str != '\0')
    {
        UART1_SendChar(*str);
        str++;
    }
}


char UART1_ReceiveChar(void)
{
    while (!(USART1->STATR & (1U << 5)))
    {
    }

    return (char)(USART1->DATAR & 0xFF);
}


uint8_t UART1_Available(void)
{
    return (USART1->STATR & (1U << 5)) != 0;
}


void UART1_SendNumber(uint32_t number)
{
    char buffer[10];
    int i = 0;

    if (number == 0)
    {
        UART1_SendChar('0');
        return;
    }

    while (number > 0)
    {
        buffer[i++] = '0' + (number % 10);
        number /= 10;
    }

    while (i > 0)
    {
        UART1_SendChar(buffer[--i]);
    }
}