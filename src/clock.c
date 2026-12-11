#include "ch32fun.h"
#include "clock.h"

uint8_t Clock_Init(void)
{
    // 1. Enable external high-speed oscillator (HSE)
    RCC->CTLR |= (1U << 16);

    // 2. Wait until HSE is ready
    while (!(RCC->CTLR & (1U << 17)))
    {
    }

    // 3. Configure bus prescalers

    // AHB  = SYSCLK / 1
    // APB1 = HCLK / 4 (36 MHz, within the I2C timing-register range)
    // APB2 = HCLK / 1

    RCC->CFGR0 &= ~(0x7U << 8);
    RCC->CFGR0 |=  (0x5U << 8);

    RCC->CFGR0 &= ~(0x7U << 11);

    // 4. Select HSE as PLL source
    RCC->CFGR0 |= (1U << 16);

    // 5. HSE clock is not divided
    RCC->CFGR0 &= ~(1U << 17);

    // 6. Configure PLL multiplier = 18
    RCC->CFGR0 &= ~(0xFU << 18);
    RCC->CFGR0 |=  (15U << 18);

    // 7. Enable PLL
    RCC->CTLR |= (1U << 24);

    // 8. Wait until PLL is ready
    while (!(RCC->CTLR & (1U << 25)))
    {
    }

    // 9. Select PLL as system clock
    RCC->CFGR0 &= ~0x3U;
    RCC->CFGR0 |= 0x2U;

    // 10. Wait until PLL is selected
    while ((RCC->CFGR0 & (0x3U << 2)) != (0x2U << 2))
    {
    }

    return 1;
}