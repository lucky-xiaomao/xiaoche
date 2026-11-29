#include "BoardConfig.h"
#include "Key.h"
static volatile uint8_t pressed, events;
static uint8_t debounce[2], armed;
void Key_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin = BOARD_KEY1_PIN | BOARD_KEY2_PIN;
    gpio.GPIO_Mode = BOARD_KEY_ACTIVE_LEVEL ? GPIO_Mode_IPD : GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BOARD_KEY_PORT, &gpio);
    /* A key held during reset must be released before it can trigger a test. */
    pressed = KEY_1 | KEY_2;
    events = 0;
    debounce[0] = debounce[1] = 0;
    armed = 0;
}
void Key_Tick1msISR(void)
{
    uint8_t i, bit, down;
    const uint16_t pins[2] = {BOARD_KEY1_PIN, BOARD_KEY2_PIN};
    for (i = 0; i < 2U; ++i) {
        bit = (uint8_t)(1U << i);
        down = (GPIO_ReadInputDataBit(BOARD_KEY_PORT, pins[i]) == BOARD_KEY_ACTIVE_LEVEL);
        if (down == ((pressed & bit) != 0U))
            debounce[i] = 0;
        else if (++debounce[i] >= BOARD_KEY_DEBOUNCE_MS) {
            debounce[i] = 0;
            if (down) {
                pressed |= bit;
                if (armed & bit) events |= bit;
            } else {
                pressed &= (uint8_t)~bit;
                armed |= bit;
            }
        }
    }
}
uint8_t Key_GetPressed(void) { return pressed; }
uint8_t Key_GetEvents(void)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t result;
    __disable_irq();
    result = events;
    events = 0;
    __set_PRIMASK(mask);
    return result;
}
uint8_t Key_GetNum(void)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t result = 0;
    __disable_irq();
    if (events & KEY_1) { result = 1; events &= (uint8_t)~KEY_1; }
    else if (events & KEY_2) { result = 2; events &= (uint8_t)~KEY_2; }
    __set_PRIMASK(mask);
    return result;
}
