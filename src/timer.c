#include "ch32fun.h"
#include "timer.h"
#include "mt6835.h"
#include "spi.h"

// TIM3 is deliberately used for the MT6835 sampling scheduler.
// TIM2 is reserved for the Omron speed sensor input capture on PA0.
void TIM3_IRQHandler(void) __attribute__((interrupt));

void TIM3_Init(void)
{
    // Enable TIM3 clock (APB1 peripheral clock enable bit 1).
    RCC->APB1PCENR |= (1U << 1);

    // Stop TIM3 while configuring it.
    TIM3->CTLR1 = 0;

    // APB1 timer clock = 72 MHz (PCLK1=36 MHz, timer clock x2).
    // 72 MHz / (7199 + 1) = 10 kHz; 10 ticks = 1 ms.
    TIM3->PSC = 7199;
    TIM3->ATRLR = 9;
    TIM3->CNT = 0;

    // Load prescaler and clear update flag.
    TIM3->SWEVGR = 1U;
    TIM3->INTFR = (uint16_t)~TIM_UIF;

    // Enable update interrupt and its NVIC line.
    TIM3->DMAINTENR |= TIM_UIE;
    NVIC_EnableIRQ(TIM3_IRQn);

    // Start TIM3.
    TIM3->CTLR1 |= TIM_CEN;
}

void TIM3_IRQHandler(void)
{
    if (TIM3->INTFR & TIM_UIF)
    {
        // Clear update flag.
        TIM3->INTFR = (uint16_t)~TIM_UIF;

        // Do not overwrite a pending MT6835 sample or start SPI while busy.
        if (!SPI1_IsBusy())
        {
            MT6835_TriggerRead();
        }
    }
}
