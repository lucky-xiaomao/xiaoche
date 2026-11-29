#ifndef KEY_H
#define KEY_H
#include <stdint.h>
#define KEY_1 0x01U
#define KEY_2 0x02U
void Key_Init(void);
void Key_Tick1msISR(void);
uint8_t Key_GetPressed(void); /* Debounced held-state bitmask. */
uint8_t Key_GetEvents(void);  /* Consume press bits, no auto-repeat. */
uint8_t Key_GetNum(void);     /* Compatibility: nonblocking 0, 1 or 2. */
#endif
