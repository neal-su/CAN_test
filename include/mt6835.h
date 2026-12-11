#ifndef MT6835_H
#define MT6835_H

#include <stdint.h>

void MT6835_Init(void);

// Original polling functions
uint32_t MT6835_ReadRawAngle(void);

float MT6835_ReadAngle(void);

// Interrupt-driven functions
uint8_t MT6835_TriggerRead(void);

uint8_t MT6835_GetRawAngleIfReady(uint32_t *raw_angle);

#endif