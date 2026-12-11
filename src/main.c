#include "ch32fun.h"
#include <stdint.h>

#include "clock.h"
#include "spi.h"
#include "mt6835.h"
#include "timer.h"
#include "i2c.h"
#include "speed.h"
#include "bsp.h"            /* CAN (from Wheel_steering_new) */

/* ==========================================================================
 * NODE 2 : RIGHT WHEEL + STEERING + SPEED  ->  CAN ID 0x31, DLC 5
 *
 * Sensor acquisition is the working 3-sensor UART firmware
 * (DAQ_3Sensor_mergeV3_button_reset) - drivers untouched.
 * UART output has been replaced by the CAN scheme of Wheel_steering_new:
 *   - main loop keeps the latest values in a double buffer
 *   - master sends sync frame ID 0x000
 *   - CAN RX ISR answers immediately with the latest 0x31 frame
 * ========================================================================== */

#define CAN_ID_WAR_STEERING     0x31U
#define CAN_DLC_WAR_STEERING    5U

#define AS5600_ADDRESS       0x36U
#define AS5600_RAW_ANGLE_REG 0x0CU

/* Steering is read every 10 ms. If the AS5600 does not answer (e.g. it is
 * unplugged during a wheel-only test), wait 500 ms before trying again so
 * the I2C timeouts cannot slow down the wheel-angle and speed updates. */
#define STEERING_READ_PERIOD_MS   10U
#define STEERING_RETRY_PERIOD_MS  500U

/* PB0 (Omron) is configured as a FLOATING input by speed.c. If the sensor is
 * unplugged, a floating EXTI pin picks up noise and can fire interrupts
 * continuously, which starves the main loop (values "freeze" on CAN).
 * 1 = enable the internal pull-up on PB0 after Speed_Init() (speed.c itself
 * is not modified). Harmless with an open-collector Omron output (it needs a
 * pull-up anyway). Set to 0 to keep exactly the original floating input. */
#define SPEED_INPUT_PULLUP        1

/* === LOCK-FREE DOUBLE BUFFER (from Wheel_steering_new) === */
volatile CAN_Frame_t tx_buffers[2];
volatile uint8_t active_buffer = 0;

/* Debug counters - watch these with the WCH-Link debugger */
volatile uint32_t can_sync_count    = 0;   /* sync frames (0x000) received   */
volatile uint32_t can_tx_fail_count = 0;   /* no free TX mailbox on a sync   */

static uint8_t AS5600_ReadRawAngle(uint16_t *angle)
{
    uint8_t data[2];

    if (angle == 0)
        return 0;

    if (!I2C1_ReadTwoBytes(AS5600_ADDRESS, AS5600_RAW_ANGLE_REG, data))
        return 0;

    *angle = (uint16_t)((((uint16_t)data[0] & 0x0FU) << 8) | data[1]);
    return 1;
}

/* PA1 push-button: connect the switch between PA1 and GND.
   Internal pull-up keeps the input HIGH when the button is released. */
static void SteeringZeroButton_Init(void)
{
    RCC->APB2PCENR |= (1U << 2);       /* Enable GPIOA clock */

    GPIOA->CFGLR &= ~(0xFU << 4);      /* Clear PA1 configuration */
    GPIOA->CFGLR |=  (0x8U << 4);      /* Input with pull-up/pull-down */
    GPIOA->OUTDR |=  (1U << 1);        /* Select pull-up */
}

/* Returns 1 once for each debounced button press. */
static uint8_t SteeringZeroButton_Pressed(void)
{
    static uint8_t debounce_count = 0;
    static uint8_t press_latched = 0;

    if ((GPIOA->INDR & (1U << 1)) == 0U)  /* Active LOW */
    {
        if (debounce_count < 20U)
            debounce_count++;

        if ((debounce_count >= 20U) && !press_latched)
        {
            press_latched = 1U;
            return 1U;
        }
    }
    else
    {
        debounce_count = 0U;
        press_latched = 0U;
    }

    return 0U;
}

#if SPEED_INPUT_PULLUP
static void SpeedInput_EnablePullUp(void)
{
    GPIOB->CFGLR = (GPIOB->CFGLR & ~0x0FU) | 0x08U;  /* PB0: input pull-up/down */
    GPIOB->BSHR  = (1U << 0);                         /* select pull-UP         */
}
#endif

/* Write the newest values into the inactive buffer, then switch the CAN ISR
   over to it in one step (same scheme as Wheel_steering_new). */
static void CAN_PublishTelemetry(int16_t wheel, int16_t steering, uint8_t speed)
{
    uint8_t write_buffer = active_buffer ^ 1U;

    tx_buffers[write_buffer].data.WAR_STEERING_0X31.wheel_angle_right = wheel;
    tx_buffers[write_buffer].data.WAR_STEERING_0X31.steering_angle    = steering;
    tx_buffers[write_buffer].data.WAR_STEERING_0X31.speed             = speed;

    active_buffer = write_buffer;   /* atomic commit */
}

int main(void)
{
    uint32_t wheel_raw = 0;
    uint8_t wheel_valid = 0;
    uint16_t steering_raw = 0;
    uint16_t steering_zero = 0;
    uint8_t steering_valid = 0;

    int16_t wheel_can    = 0;     /* last good values, sent on every sync */
    int16_t steering_can = 0;

    /* CAN headers MUST be set before CAN is enabled: an empty buffer would
       otherwise go out with ID 0x000 = the master's sync ID. */
    tx_buffers[0].id  = CAN_ID_WAR_STEERING;
    tx_buffers[0].dlc = CAN_DLC_WAR_STEERING;
    tx_buffers[1].id  = CAN_ID_WAR_STEERING;
    tx_buffers[1].dlc = CAN_DLC_WAR_STEERING;

    /* Same clock as the working 3-sensor firmware:
       144 MHz SYSCLK, APB1 36 MHz (CAN, I2C), APB1 timers 72 MHz. */
    Clock_Init();

    MT6835_Init();
    I2C1_Init();
    Speed_Init();
#if SPEED_INPUT_PULLUP
    SpeedInput_EnablePullUp();
#endif
    TIM3_Init();
    SteeringZeroButton_Init();

    /* CAN last: once this returns, sync frames are answered. */
    BSP_Init();

    uint32_t steering_timer  = 0;
    uint32_t steering_period = 0;   /* 0 -> first read straight away */

    while (1)
    {
        /* Update the cached wheel angle whenever an SPI sample is ready.
           Publishing is independent of this flag: a missed SPI sample
           must not stop the CAN telemetry. */
        if (MT6835_GetRawAngleIfReady(&wheel_raw))
            wheel_valid = 1U;

        /* Zero the steering angle at the current AS5600 position.
           The button is active-low and debounced for 20 ms. */
        if (SteeringZeroButton_Pressed())
        {
            uint16_t current_steering_raw;
            if (AS5600_ReadRawAngle(&current_steering_raw))
            {
                steering_zero = current_steering_raw;
                steering_valid = 1U;
            }
        }

        Delay_Ms(1);
        system_ms++;                /* replaces the old TIM2 LED tick */
        steering_timer++;

        /* ---- Steering (AS5600 over I2C) ---- */
        if (steering_timer >= steering_period)
        {
            steering_timer = 0;

            steering_valid = AS5600_ReadRawAngle(&steering_raw);

            if (steering_valid)
            {
                int32_t steering_counts =
                    (int32_t)steering_raw - (int32_t)steering_zero;

                if (steering_counts > 2048)
                    steering_counts -= 4096;
                else if (steering_counts < -2048)
                    steering_counts += 4096;

                int32_t steering_cdeg =
                    (steering_counts * 36000L) / 4096L;

                steering_can    = (int16_t)steering_cdeg;
                steering_period = STEERING_READ_PERIOD_MS;
            }
            else
            {
                /* keep the last good value, back off the retries */
                steering_period = STEERING_RETRY_PERIOD_MS;
            }
        }

        /* ---- Wheel (MT6835) ---- */
        if (wheel_valid)
        {
            uint32_t wheel_cdeg =
                (uint32_t)(((uint64_t)wheel_raw * 36000ULL) / 2097152ULL);

            /* Same signed convention as Wheel_steering_new (which the master
               already decodes): 0..360 deg -> -180.00..+179.99 deg. */
            wheel_can = (int16_t)((int32_t)wheel_cdeg - 18000L);
        }

        /* ---- Speed (Omron, integer km/h) + publish ---- */
        CAN_PublishTelemetry(wheel_can, steering_can, Speed_getSpeed());
    }
}

/* === INCOMING CAN ISR (from Wheel_steering_new) === */
void USB_LP_CAN1_RX0_IRQHandler(void) __attribute__((interrupt));

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    CAN_Frame_t rx_frame;

    if (CAN1->RFIFO0 & CAN_RFIFO0_FMP0)
    {
        /* Pull Master Sync pulse from mailbox */
        CAN_Receive(&rx_frame, FIFO);

        last_sync_time = system_ms;
        can_sync_count++;

        /* Send the latest telemetry (ID 0x31, DLC 5) */
        if (CAN_Transmit(&tx_buffers[active_buffer]) < 0)
            can_tx_fail_count++;
    }
}
