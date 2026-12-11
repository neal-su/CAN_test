#ifndef BSP_H
#define BSP_H

#include "ch32fun.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// ==============================================================================
// CAN BUS MACROS
// ==============================================================================
#define SYNC_PULSE      0x000
#define FIFO            0
// VALUE UNCHANGED from Wheel_steering_new.
// Bit time = PCLK1 / ((BRP+1) * (1 + TS1 + TS2)) = PCLK1 / (8 * 18).
// Wheel_steering_new ran SystemInit() @72 MHz on a CH32V203C6 (D6 part),
// which sets APB1 = HCLK/2 = 36 MHz. The 3-sensor Clock_Init() also gives
// APB1 = 144 MHz / 4 = 36 MHz, so this same value gives EXACTLY the same
// bus bitrate as the working reference (i.e. it matches your master).
#define BAUD_500kbps    ( (2 << 24) | (13 << 16) | (2 << 20) | (7) )

// ==============================================================================
// TELEMETRY PAYLOAD STRUCT
// ==============================================================================
typedef struct {
    uint32_t id;
    uint8_t  dlc;
    union {
        // Raw memory access doors
        uint8_t  bytes[8];
        uint16_t halfwords[4];
        uint32_t words[2];

        // NODE 1: CHASSIS & DYNAMICS
        struct __attribute__((packed)) {
            int16_t wheel_angle_right; // Bytes 1-2
            int16_t steering_angle;    // Bytes 3-4
            uint8_t speed;             // Byte 5 (integer km/h)
        } WAR_STEERING_0X31;
        
    } data;
} volatile CAN_Frame_t;

// ==============================================================================
// GLOBAL TIMERS
// ==============================================================================
extern volatile uint32_t last_sync_time;
extern volatile uint32_t system_ms;

// ==============================================================================
// UNIFIED FUNCTION PROTOTYPES
// ==============================================================================
void BSP_Init(void);

// [3-SENSOR MERGE] Background_LED_Init() used TIM2, but TIM2 belongs to the
// Omron speed driver (speed.c). Disabled - see bsp.c.
// void Background_LED_Init(void);

// CAN Functions
void CAN_Receive(CAN_Frame_t *frame, uint8_t fifo);
int  CAN_Transmit(CAN_Frame_t *frame);

// [3-SENSOR MERGE] Sensor functions are NOT provided by bsp any more.
// The working 3-sensor drivers own them (spi.c, mt6835.c, i2c.c, main.c).
// Keeping these here would clash (duplicate symbols / bool vs uint8_t types).
// void I2C_Bus_Recovery(void);
// uint16_t AS5600_ReadRawAngle(void);
// bool MT6835_TriggerRead(void);
// bool MT6835_GetRawAngleIfReady(uint32_t *raw_angle);
// bool SPI1_IsBusy(void);

// // Debug Functions
// void UART2_Debug_Init(void);
// void print_str(const char *str);
// void print_int(int32_t num);


#endif // BSP_H