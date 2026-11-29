#ifndef DELAY_H
#define DELAY_H
#include <stdint.h>
void Delay_Init(void);
/* Blocking helpers for initialization and bus timing, not task scheduling. */
void Delay_us(uint32_t us);
void Delay_ms(uint32_t ms);
void Delay_s(uint32_t seconds);
#endif
