#include "BoardConfig.h"
#include "Gray.h"

/* 5 路数字量灰度：bit0 = OUT1(最左) ... bit4 = OUT5(最右) */
static GPIO_TypeDef * const ports[BOARD_GRAY_COUNT] = {
    BOARD_GRAY_1_PORT, BOARD_GRAY_2_PORT, BOARD_GRAY_3_PORT,
    BOARD_GRAY_4_PORT, BOARD_GRAY_5_PORT
};
static const uint16_t pins[BOARD_GRAY_COUNT] = {
    BOARD_GRAY_1_PIN, BOARD_GRAY_2_PIN, BOARD_GRAY_3_PIN,
    BOARD_GRAY_4_PIN, BOARD_GRAY_5_PIN
};

void Gray_Init(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t i;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                          RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    for (i = 0; i < BOARD_GRAY_COUNT; ++i) {
        gpio.GPIO_Pin = pins[i];
        GPIO_Init(ports[i], &gpio);
    }
}

uint8_t Gray_ReadRaw(void)
{
    uint8_t i, value = 0;
    for (i = 0; i < BOARD_GRAY_COUNT; ++i)
        if (GPIO_ReadInputDataBit(ports[i], pins[i])) value |= (uint8_t)(1U << i);
    return value;
}

uint8_t Gray_ToBlack(uint8_t raw)
{
    uint8_t mask = (uint8_t)((1U << BOARD_GRAY_COUNT) - 1U);
    return (uint8_t)((BOARD_GRAY_BLACK_LEVEL ? raw : (uint8_t)~raw) & mask);
}

uint8_t Gray_ReadBlack(void) { return Gray_ToBlack(Gray_ReadRaw()); }
