#ifndef TIMEBASE_H
#define TIMEBASE_H
#include <stdint.h>
void Timebase_Init(void);
uint32_t Timebase_Millis(void);
void Timebase_TickISR(void); /* Only called by SysTick_Handler. */
#endif
