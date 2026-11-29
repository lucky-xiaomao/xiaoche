#ifndef JY60_H
#define JY60_H
#include "JY60_Parser.h"
typedef struct {
    uint32_t received_bytes, uart_errors, queue_overflows;
} JY60_RxStats;
void JY60_Init(void);
void JY60_RxISR(void); /* USART2_IRQHandler only. */
void JY60_Process(void); /* Main-loop only, call frequently (no blocking wait). */
void JY60_GetData(JY60_Data *out); /* Main-loop only. */
void JY60_GetRxStats(JY60_RxStats *out);
uint8_t JY60_AngleOnline(void);
#endif
