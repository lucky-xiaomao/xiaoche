#include "stm32f10x.h"
#include "OLED.h"
#include "OLED_Font.h"
#include "BoardConfig.h"
#include "Delay.h"

static void SCL(uint8_t value)
{
    GPIO_WriteBit(BOARD_OLED_PORT, BOARD_OLED_SCL_PIN, (BitAction)value);
    Delay_us(2);
}
static void SDA(uint8_t value)
{
    GPIO_WriteBit(BOARD_OLED_PORT, BOARD_OLED_SDA_PIN, (BitAction)value);
    Delay_us(2);
}
void OLED_I2C_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_SetBits(BOARD_OLED_PORT, BOARD_OLED_SCL_PIN | BOARD_OLED_SDA_PIN);
    gpio.GPIO_Pin = BOARD_OLED_SCL_PIN | BOARD_OLED_SDA_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BOARD_OLED_PORT, &gpio);
}
void OLED_I2C_Start(void) { SDA(1); SCL(1); SDA(0); SCL(0); }
void OLED_I2C_Stop(void) { SDA(0); SCL(1); SDA(1); }
void OLED_I2C_SendByte(uint8_t byte)
{
    uint8_t i;
    for (i = 0; i < 8; ++i) {
        SDA((byte & 0x80U) != 0);
        SCL(1);
        SCL(0);
        byte <<= 1;
    }
    SDA(1); /* Release SDA during ACK; no unbounded wait for a missing screen. */
    SCL(1);
    SCL(0);
}
void OLED_WriteCommand(uint8_t command)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(BOARD_OLED_ADDRESS);
    OLED_I2C_SendByte(0x00);
    OLED_I2C_SendByte(command);
    OLED_I2C_Stop();
}
static void WriteBuffer(const uint8_t *buffer, uint16_t length)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(BOARD_OLED_ADDRESS);
    OLED_I2C_SendByte(0x40);
    while (length-- != 0U) OLED_I2C_SendByte(*buffer++);
    OLED_I2C_Stop();
}
void OLED_WriteData(uint8_t byte) { WriteBuffer(&byte, 1); }
void OLED_SetCursor(uint8_t y, uint8_t x)
{
    OLED_WriteCommand((uint8_t)(0xB0 | y));
    OLED_WriteCommand((uint8_t)(0x10 | ((x & 0xF0) >> 4)));
    OLED_WriteCommand((uint8_t)(x & 0x0F));
}
void OLED_Clear(void)
{
    uint8_t page;
    uint16_t x;
    for (page = 0; page < 8; ++page) {
        OLED_SetCursor(page, 0);
        OLED_I2C_Start();
        OLED_I2C_SendByte(BOARD_OLED_ADDRESS);
        OLED_I2C_SendByte(0x40);
        for (x = 0; x < 128; ++x) OLED_I2C_SendByte(0);
        OLED_I2C_Stop();
    }
}
void OLED_ShowChar(uint8_t line, uint8_t column, char ch)
{
    if (line < 1 || line > 4 || column < 1 || column > 16) return;
    if (ch < ' ' || ch > '~') ch = '?';
    OLED_SetCursor((uint8_t)((line - 1) * 2), (uint8_t)((column - 1) * 8));
    WriteBuffer(OLED_F8x16[(uint8_t)ch - ' '], 8);
    OLED_SetCursor((uint8_t)((line - 1) * 2 + 1), (uint8_t)((column - 1) * 8));
    WriteBuffer(&OLED_F8x16[(uint8_t)ch - ' '][8], 8);
}
void OLED_ShowString(uint8_t line, uint8_t column, const char *string)
{
    if (string == 0) return;
    while (*string && column <= 16) OLED_ShowChar(line, column++, *string++);
}
uint32_t OLED_Pow(uint32_t x, uint32_t y)
{
    uint32_t result = 1;
    while (y-- != 0U) result *= x;
    return result;
}
void OLED_ShowNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;
    if (length < 1 || length > 10) return;
    for (i = 0; i < length; ++i)
        OLED_ShowChar(line, (uint8_t)(column + i),
            (char)(number / OLED_Pow(10, length - i - 1) % 10 + '0'));
}
void OLED_ShowSignedNum(uint8_t line, uint8_t column, int32_t number, uint8_t length)
{
    uint32_t magnitude = (number < 0) ? 0U - (uint32_t)number : (uint32_t)number;
    OLED_ShowChar(line, column, (number < 0) ? '-' : '+');
    OLED_ShowNum(line, (uint8_t)(column + 1), magnitude, length);
}
void OLED_ShowHexNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i, digit;
    if (length < 1 || length > 8) return;
    for (i = 0; i < length; ++i) {
        digit = (uint8_t)((number >> ((length - i - 1) * 4)) & 0xFU);
        OLED_ShowChar(line, (uint8_t)(column + i), (char)((digit < 10) ? '0' + digit : 'A' + digit - 10));
    }
}
void OLED_ShowBinNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;
    if (length < 1 || length > 16) return;
    for (i = 0; i < length; ++i)
        OLED_ShowChar(line, (uint8_t)(column + i), (char)('0' + ((number >> (length - i - 1)) & 1U)));
}
void OLED_Init(void)
{
    /* Preserve the existing SSD1306-compatible 128x64 initialization sequence. */
    static const uint8_t init[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0xA1, 0xC8,
        0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x30, 0xA4, 0xA6,
        0x8D, 0x14, 0xAF
    };
    uint8_t i;
    Delay_Init();
    OLED_I2C_Init();
    Delay_ms(100);
    for (i = 0; i < sizeof(init); ++i) OLED_WriteCommand(init[i]);
    OLED_Clear();
}
