#ifndef GRAY_H
#define GRAY_H
#include <stdint.h>
void Gray_Init(void);
/* Confirmed vehicle order: bit 0 = connector 1 (leftmost),
   ... bit 7 = connector 8 (rightmost). OLED prints connectors 1..8 left to right;
   a conventional binary number is printed most-significant bit first instead. */
uint8_t Gray_ReadRaw(void);   /* 1 = GPIO high. */
uint8_t Gray_ReadBlack(void); /* 1 = black under configured polarity. */
uint8_t Gray_ToBlack(uint8_t raw);
#endif
