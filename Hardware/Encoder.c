#include "BoardConfig.h"
#include "Encoder.h"
static volatile Encoder_Data data;
static uint16_t previous_left, previous_right;
static void InitTimer(TIM_TypeDef *tim)
{
    TIM_TimeBaseInitTypeDef base;
    TIM_ICInitTypeDef input;
    TIM_DeInit(tim);
    TIM_TimeBaseStructInit(&base);
    base.TIM_Period = 0xFFFF;
    base.TIM_Prescaler = 0;
    TIM_TimeBaseInit(tim, &base);
    TIM_EncoderInterfaceConfig(tim, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_ICStructInit(&input);
    input.TIM_ICFilter = BOARD_ENCODER_FILTER;
    input.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(tim, &input);
    input.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(tim, &input);
    TIM_SetCounter(tim, 0);
    TIM_ClearFlag(tim, TIM_FLAG_Update);
    TIM_Cmd(tim, ENABLE);
}
void Encoder_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM4, ENABLE);
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Pin = BOARD_ENCODER_LEFT_PINS;
    GPIO_Init(BOARD_ENCODER_LEFT_PORT, &gpio);
    gpio.GPIO_Pin = BOARD_ENCODER_RIGHT_PINS;
    GPIO_Init(BOARD_ENCODER_RIGHT_PORT, &gpio);
    InitTimer(BOARD_ENCODER_LEFT_TIMER);
    InitTimer(BOARD_ENCODER_RIGHT_TIMER);
    Encoder_Reset();
}
static int32_t Difference(uint16_t current, uint16_t previous)
{
    uint16_t difference = (uint16_t)(current - previous);
    /* Explicit wrap arithmetic, without implementation-defined signed casts.
       Requires fewer than 32768 counts of displacement per sample. */
    return (difference < 32768U) ? (int32_t)difference : (int32_t)difference - 65536L;
}
static int32_t Accumulate(int32_t total, int32_t delta)
{
    if (delta > 0 && total > INT32_MAX - delta) return INT32_MAX;
    if (delta < 0 && total < INT32_MIN - delta) return INT32_MIN;
    return total + delta;
}
void Encoder_SampleISR(void)
{
    uint16_t left = TIM_GetCounter(BOARD_ENCODER_LEFT_TIMER);
    uint16_t right = TIM_GetCounter(BOARD_ENCODER_RIGHT_TIMER);
    data.left_delta = Difference(left, previous_left) * BOARD_ENCODER_LEFT_SIGN;
    data.right_delta = Difference(right, previous_right) * BOARD_ENCODER_RIGHT_SIGN;
    previous_left = left;
    previous_right = right;
    data.left_total = Accumulate(data.left_total, data.left_delta);
    data.right_total = Accumulate(data.right_total, data.right_delta);
    data.left_cps = data.left_delta * (1000L / BOARD_ENCODER_SAMPLE_MS);
    data.right_cps = data.right_delta * (1000L / BOARD_ENCODER_SAMPLE_MS);
}
void Encoder_GetData(Encoder_Data *out)
{
    uint32_t mask;
    if (out == 0) return;
    mask = __get_PRIMASK();
    __disable_irq();
    *out = data;
    __set_PRIMASK(mask);
}
void Encoder_Reset(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    previous_left = TIM_GetCounter(BOARD_ENCODER_LEFT_TIMER);
    previous_right = TIM_GetCounter(BOARD_ENCODER_RIGHT_TIMER);
    data.left_total = data.right_total = 0;
    data.left_delta = data.right_delta = 0;
    data.left_cps = data.right_cps = 0;
    __set_PRIMASK(mask);
}
