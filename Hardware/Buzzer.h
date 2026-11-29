#ifndef BUZZER_H
#define BUZZER_H
#include <stdint.h>
void Buzzer_Init(void);
/* Main-loop commands replace the previous pattern; never block. */
void Buzzer_Play(uint8_t pulses, uint16_t on_ms, uint16_t gap_ms);
void Buzzer_Stop(void);
void Buzzer_Tick1msISR(void);
#endif
