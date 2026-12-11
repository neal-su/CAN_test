#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>

#define HSE_FREQUENCY      8000000UL
#define SYSTEM_FREQUENCY   144000000UL

uint8_t Clock_Init(void);

#endif