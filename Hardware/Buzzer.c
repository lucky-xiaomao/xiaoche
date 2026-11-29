#include "Buzzer.h"
#include "BoardConfig.h"
static volatile uint16_t remaining_ms, pulse_ms, silence_ms;
static volatile uint8_t pulses_left, sounding;
static void Off(void) { GPIO_SetBits(BOARD_BUZZER_PORT, BOARD_BUZZER_PIN); }
static void On(void) { GPIO_ResetBits(BOARD_BUZZER_PORT, BOARD_BUZZER_PIN); }
void Buzzer_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    Off(); /* Preload HIGH before making PA15 an output: active LOW. */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    gpio.GPIO_Pin = BOARD_BUZZER_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BOARD_BUZZER_PORT, &gpio);
    remaining_ms = pulse_ms = silence_ms = 0;
    pulses_left = sounding = 0;
}
void Buzzer_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    remaining_ms = 0; pulses_left = sounding = 0; Off();
    __set_PRIMASK(mask);
}
void Buzzer_Play(uint8_t pulses, uint16_t on_ms, uint16_t gap_ms)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    remaining_ms = 0; pulses_left = sounding = 0; Off();
    if (pulses > 0U && pulses <= 5U && on_ms > 0U && on_ms <= 1000U && gap_ms <= 1000U) {
        pulse_ms = on_ms; silence_ms = gap_ms ? gap_ms : 1U;
        pulses_left = pulses; sounding = 1; remaining_ms = on_ms; On();
    }
    __set_PRIMASK(mask);
}
void Buzzer_Tick1msISR(void)
{
    if (remaining_ms == 0U || --remaining_ms != 0U) return;
    if (sounding) {
        Off(); sounding = 0;
        if (--pulses_left != 0U) remaining_ms = silence_ms;
    } else {
        On(); sounding = 1; remaining_ms = pulse_ms;
    }
}
