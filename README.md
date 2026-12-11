# Formula Student Dual-Angle DAQ (CH32V203C6T6)

Merged firmware for:
- MT6835 wheel-angle sensor over SPI1, with TIM2-triggered interrupt-driven SPI transfers.
- AS5600 steering-angle sensor over I2C1.
- UART1 serial output at 115200 baud.

## Pin connections

### MT6835 (SPI1)
- PA4: CS
- PA5: SCK
- PA6: MISO
- PA7: MOSI
- VCC/GND: as required by the existing MT6835 module and board wiring; share ground.

### AS5600 (I2C1)
- PB6: SCL
- PB7: SDA
- VCC: preferably 3.3 V for CH32-compatible I/O levels (check the breakout's pull-up arrangement).
- GND: common ground with CH32.

I2C SDA/SCL require pull-ups to 3.3 V. Do not allow 5 V pull-ups onto CH32 GPIO pins.

### UART1 / programming
- PA9: USART1 TX (to USB-UART adapter RX)
- PA10: USART1 RX (to USB-UART adapter TX)
- GND: common ground
- Keep existing WCH-Link SWDIO/SWCLK/programming connections unchanged.

### Optional steering zero button
- PA1 to a normally-open button connected to GND. Internal pull-up is enabled.
- Pressing the button sets the current AS5600 position as 0 degrees.

## Clock and peripheral rates

The retained WheelAngle_V2 clock setup uses an 8 MHz HSE and PLL x18:
- SYSCLK/HCLK = 144 MHz
- APB1/PCLK1 = 36 MHz (prescaler /4; TIM2 clock doubles to 72 MHz)
- APB2 = 144 MHz
- UART1 baud calculation uses PCLK2 = 144 MHz.
- I2C1 uses PCLK1 = 36 MHz: standard-mode 100 kHz (CCR=180, TRISE=37).

TIM2 is configured for a nominal 1 ms update period using its 72 MHz timer clock, PSC=7199 and ARR=9.

## Output

The firmware prints approximately 10 paired updates per second:

Wheel Angle: 123.45 degrees
Steering Angle: -12.34 degrees

A failed AS5600 transaction is reported as `Steering Angle: I2C READ ERROR` while wheel-angle acquisition continues.

## Project layout

- `src/main.c`: integrated application
- `src/clock.c`, `include/clock.h`: shared clock setup
- `src/uart.c`, `include/uart.h`: shared UART1 driver (wheel-angle project's API)
- `src/spi.c`, `include/spi.h`: retained SPI1 driver
- `src/mt6835.c`, `include/mt6835.h`: MT6835 driver; completion flag handling tightened so each sample is consumed once
- `src/timer.c`, `include/timer.h`: TIM2 periodic trigger
- `src/i2c.c`, `include/i2c.h`: AS5600 I2C driver; bus timing updated for 72 MHz PCLK1

The steering project's ADC functionality was not included because it is unrelated to either angle sensor. The PA1 zero-calibration button was retained.


## Three-sensor DAQ integration (MT6835 + AS5600 + Omron speed)

The existing working MT6835 and AS5600 drivers, clock configuration, UART1
configuration, I2C driver, and SPI driver are retained. The Omron speed capture
code is integrated on PA0 using TIM2 channel 1.

**Timer allocation is important:** TIM2 is now dedicated to the Omron speed
sensor input-capture/overflow interrupts. The 1 ms MT6835 sampling scheduler
has therefore been moved to TIM3. SPI1 still completes MT6835 transfers using
its existing SPI interrupt. The AS5600 remains on I2C1.

### Pin connections
- MT6835: PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI (existing wiring)
- AS5600: PB6 SCL, PB7 SDA (existing wiring)
- Omron speed sensor output: PB0 (EXTI0 falling-edge input)
- UART1: PA9 TX, PA10 RX (existing WCH-Link/USB-UART wiring)
- Optional steering-zero button: PA1, active-low to GND; internal pull-up enabled
- Common ground between board and sensors. Confirm the Omron output voltage
  is 3.3 V-compatible; use a suitable level shifter/divider/open-collector
  pull-up if its output is 5 V.

### Speed calculation inherited from the supplied speed project
The supplied driver assumes two black strips/trigger events per revolution,
uses a 100 kHz timer tick, and calculates speed with its existing factor of
2298. Do not change that calibration factor unless the wheel circumference /
sensor geometry is recalibrated. Speed is reported in the same integer km/h
format as the supplied test firmware, alongside RPM and pulse frequency.

### UART output
The application reports wheel angle, calibrated steering angle, Omron speed
(km/h), RPM, and pulse frequency at approximately 10 reports per second.

### Updated pin allocation note
PA0 and PA1 are reserved for the AS5600 module OUT and DIR signals as specified in the latest wiring clarification. Connect the Omron pulse output to PB0 instead. The speed driver uses EXTI0 on PB0 and TIM2 as its 100 kHz timestamp counter; TIM3 remains the MT6835 1 ms scheduler.


## Speed reporting update
- Omron sensor input: PB0 / EXTI0.
- Speed calculation preserves the standalone speed project formula: `speed = (frequency * 2298) / 1000`.
- UART reports integer speed in km/h only; RPM is not reported.
- Telemetry is scheduled independently of MT6835 SPI sample readiness, so a stalled/missed wheel-angle sample does not stop the UART output stream.


## CAN version (Node 2: right wheel + steering + speed, ID 0x31)

UART telemetry is replaced by the CAN scheme from `Wheel_steering_new`.
Sensor drivers (clock.c, spi.c, mt6835.c, i2c.c, speed.c, timer.c) are unchanged.

- CAN1 on PB8 (RX) / PB9 (TX), files in `lib/bsp/` (same place as Wheel_steering_new).
- Node answers master sync frame ID `0x000` with ID `0x31`, DLC 5:
  bytes 1-2 wheel_angle_right (int16, centideg, -18000..17999, same convention as
  Wheel_steering_new), bytes 3-4 steering_angle (int16, centideg, zeroed by PA1 button),
  byte 5 speed (uint8 km/h). Little-endian.
- Clock: original Clock_Init() (144 MHz, APB1 36 MHz). Wheel_steering_new also ran
  CAN from a 36 MHz APB1 (SystemInit @72 MHz on CH32V203C6 = APB1/2), so the CAN timing
  value is unchanged and the bus speed is identical. NOTE: that value actually gives
  250 kbit/s (36 MHz / (8 x 18)), not 500 kbit/s as the macro name says.
- Steering read every 10 ms; if the AS5600 does not answer, retried every 500 ms and
  the last good value is sent.
- PB0 internal pull-up enabled after Speed_Init() (SPEED_INPUT_PULLUP in main.c) so an
  unplugged Omron input cannot flood EXTI0 with noise interrupts.
- Debug counters for WCH-Link: can_sync_count, can_tx_fail_count.
- uart.c / uart.h are kept but no longer used.
