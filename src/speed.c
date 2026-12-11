#include <stdint.h>
#include "ch32fun.h"
#include "speed.h"

/* Omron sensor output: PB0 -> EXTI0.
 * TIM2 is a free-running 100 kHz timestamp counter.
 * The speed conversion below intentionally matches the original
 * speedtb final project: speed = (frequency * 2298) / 1000.
 */
#define RCC_APB1PCENR   (*(volatile uint32_t *)0x4002101CUL)
#define RCC_APB2PCENR   (*(volatile uint32_t *)0x40021018UL)
#define GPIOB_CFGLR     (*(volatile uint32_t *)0x40010C00UL)
#define AFIO_EXTICR1    (*(volatile uint32_t *)0x40010008UL)
#define EXTI_INTENR     (*(volatile uint32_t *)0x40010400UL)
#define EXTI_FTENR      (*(volatile uint32_t *)0x4001040CUL)
#define EXTI_INTFR      (*(volatile uint32_t *)0x40010414UL)

#define TIM2_CTLR1      (*(volatile uint32_t *)0x40000000UL)
#define TIM2_DMAINTENR  (*(volatile uint32_t *)0x4000000CUL)
#define TIM2_INTFR      (*(volatile uint32_t *)0x40000010UL)
#define TIM2_CNT        (*(volatile uint32_t *)0x40000024UL)
#define TIM2_PSC        (*(volatile uint32_t *)0x40000028UL)
#define TIM2_ATRLR      (*(volatile uint32_t *)0x4000002CUL)

#define TIMER_FREQ      100000UL
#define SPEED_FACTOR    2298UL
#define SPEED_TIMEOUT_TICKS (2UL * 65536UL)

static volatile uint32_t timer_overflows = 0;
static volatile uint32_t previous_timestamp = 0;
static volatile uint8_t first_capture = 1;
static volatile uint32_t frequency = 0;
static volatile uint8_t speed = 0;

static uint32_t Speed_GetTimestampFromISR(void)
{
    uint32_t high = timer_overflows;
    uint32_t low = TIM2_CNT;

    /* If UIF became pending just before the counter was sampled,
       account for that overflow even if its ISR has not run yet. */
    if ((TIM2_INTFR & 1U) && (low < 0x8000U))
        high++;

    return (high << 16) | (low & 0xFFFFU);
}

void TIM2_IRQHandler(void) __attribute__((interrupt));
void EXTI0_IRQHandler(void) __attribute__((interrupt));

void TIM2_IRQHandler(void)
{
    if (TIM2_INTFR & 1U)
    {
        TIM2_INTFR = (uint16_t)~1U;  // Clear only the update flag.
        timer_overflows++;

        if (!first_capture)
        {
            uint32_t now = (timer_overflows << 16) | (TIM2_CNT & 0xFFFFU);
            if ((uint32_t)(now - previous_timestamp) > SPEED_TIMEOUT_TICKS)
            {
                frequency = 0;
                speed = 0;
            }
        }
    }
}

void EXTI0_IRQHandler(void)
{
    if (EXTI_INTFR & 1U)
    {
        uint32_t timestamp = Speed_GetTimestampFromISR();

        if (first_capture)
        {
            previous_timestamp = timestamp;
            first_capture = 0;
        }
        else
        {
            uint32_t elapsed = timestamp - previous_timestamp;
            previous_timestamp = timestamp;

            if (elapsed != 0U)
            {
                frequency = TIMER_FREQ / elapsed;
                speed = (uint8_t)((frequency * SPEED_FACTOR) / 1000UL);
            }
        }

        EXTI_INTFR = 1U;  // Clear EXTI0 pending flag.
    }
}

void Speed_Init(void)
{
    /* Enable TIM2, GPIOB and AFIO clocks. */
    RCC_APB1PCENR |= (1U << 0);
    RCC_APB2PCENR |= (1U << 3) | (1U << 0);

    /* PB0 floating input. */
    GPIOB_CFGLR &= ~0x0FU;
    GPIOB_CFGLR |= 0x04U;

    /* Route EXTI line 0 to GPIO port B. */
    AFIO_EXTICR1 = (AFIO_EXTICR1 & ~0x0FU) | 0x01U;

    /* Falling-edge interrupt on EXTI0. */
    EXTI_INTFR = 1U;
    EXTI_FTENR |= 1U;
    EXTI_INTENR |= 1U;

    /* APB1 timer clock = 72 MHz; 72 MHz / 720 = 100 kHz. */
    TIM2_CTLR1 = 0;
    TIM2_PSC = 719U;
    TIM2_ATRLR = 65535U;
    TIM2_CNT = 0;
    TIM2_INTFR = (uint16_t)~1U;
    TIM2_DMAINTENR |= 1U;

    timer_overflows = 0;
    previous_timestamp = 0;
    first_capture = 1;
    frequency = 0;
    speed = 0;

    NVIC_EnableIRQ(TIM2_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
    TIM2_CTLR1 |= 1U;
}

uint8_t Speed_getSpeed(void)
{
    return speed;
}

uint32_t Speed_getFrequency(void)
{
    return frequency;
}

void Speed_Reset(void)
{
    timer_overflows = 0;
    previous_timestamp = 0;
    first_capture = 1;
    frequency = 0;
    speed = 0;
    TIM2_CNT = 0;
}
