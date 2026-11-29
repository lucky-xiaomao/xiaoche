#include "BoardConfig.h"
#include "Motor.h"
static volatile Motor_State state;
static uint16_t pwm_period;

static int16_t Clamp(int16_t value)
{
    if (value > 1000) return 1000;
    if (value < -1000) return -1000;
    return value;
}
static void WriteChannel(uint8_t channel_a, int16_t command)
{
    uint16_t in1 = channel_a ? BOARD_MOTOR_AIN1_PIN : BOARD_MOTOR_BIN1_PIN;
    uint16_t in2 = channel_a ? BOARD_MOTOR_AIN2_PIN : BOARD_MOTOR_BIN2_PIN;
    uint16_t magnitude = (uint16_t)((command < 0) ? -command : command);
    uint16_t compare = (uint16_t)(((uint32_t)pwm_period * magnitude) / 1000U);
    /* No compare preload: PWM goes low before direction changes. */
    if (channel_a) TIM_SetCompare4(TIM1, 0);
    else TIM_SetCompare1(TIM1, 0);
    GPIO_ResetBits(BOARD_MOTOR_DIR_PORT, in1 | in2);
    if (command > 0) GPIO_SetBits(BOARD_MOTOR_DIR_PORT, in1);
    else if (command < 0) GPIO_SetBits(BOARD_MOTOR_DIR_PORT, in2);
    else GPIO_SetBits(BOARD_MOTOR_DIR_PORT, in1 | in2); /* Explicit short brake. */
    if (channel_a) TIM_SetCompare4(TIM1, compare);
    else TIM_SetCompare1(TIM1, compare);
}
static void Apply(int16_t left, int16_t right)
{
    left = Clamp(left);
    right = Clamp(right);
    WriteChannel(BOARD_MOTOR_LEFT_IS_A, (int16_t)(left * BOARD_MOTOR_LEFT_SIGN));
    WriteChannel(!BOARD_MOTOR_LEFT_IS_A, (int16_t)(right * BOARD_MOTOR_RIGHT_SIGN));
    state.left_pwm = left;
    state.right_pwm = right;
}
void Motor_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef oc;
    TIM_BDTRInitTypeDef bdtr;
    RCC_ClocksTypeDef clocks;
    uint32_t timer_hz;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                          RCC_APB2Periph_TIM1, ENABLE);
    /* Drive PWM/IN low before enabling alternate-function output. */
    GPIO_ResetBits(BOARD_MOTOR_PWM_PORT, BOARD_MOTOR_PWMA_PIN | BOARD_MOTOR_PWMB_PIN);
    GPIO_ResetBits(BOARD_MOTOR_DIR_PORT, BOARD_MOTOR_AIN1_PIN | BOARD_MOTOR_AIN2_PIN |
                                       BOARD_MOTOR_BIN1_PIN | BOARD_MOTOR_BIN2_PIN);
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Pin = BOARD_MOTOR_PWMA_PIN | BOARD_MOTOR_PWMB_PIN;
    GPIO_Init(BOARD_MOTOR_PWM_PORT, &gpio);
    gpio.GPIO_Pin = BOARD_MOTOR_AIN1_PIN | BOARD_MOTOR_AIN2_PIN |
                    BOARD_MOTOR_BIN1_PIN | BOARD_MOTOR_BIN2_PIN;
    GPIO_Init(BOARD_MOTOR_DIR_PORT, &gpio);
    TIM_DeInit(TIM1);
    RCC_GetClocksFreq(&clocks);
    timer_hz = clocks.PCLK2_Frequency;
    if (clocks.PCLK2_Frequency != clocks.HCLK_Frequency) timer_hz *= 2U;
    pwm_period = (uint16_t)(timer_hz / BOARD_MOTOR_PWM_HZ);
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = 0;
    timer.TIM_Period = pwm_period - 1U;
    TIM_TimeBaseInit(TIM1, &timer);
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = 0;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_OCIdleState = TIM_OCIdleState_Reset;
    TIM_OC1Init(TIM1, &oc);
    TIM_OC4Init(TIM1, &oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Disable);
    TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Disable);
    TIM_BDTRStructInit(&bdtr);
    bdtr.TIM_OSSIState = TIM_OSSIState_Enable;
    bdtr.TIM_OSSRState = TIM_OSSRState_Enable;
    TIM_BDTRConfig(TIM1, &bdtr);
    TIM_GenerateEvent(TIM1, TIM_EventSource_Update);
    gpio.GPIO_Pin = BOARD_MOTOR_PWMA_PIN | BOARD_MOTOR_PWMB_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(BOARD_MOTOR_PWM_PORT, &gpio);
    state.left_pwm = state.right_pwm = 0;
    state.remaining_ms = 0;
    Apply(0, 0);
    TIM_Cmd(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
}
void Motor_SetPWM(int16_t left, int16_t right)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    state.remaining_ms = 0;
    Apply(left, right);
    __set_PRIMASK(mask);
}
void Motor_Stop(void) { Motor_SetPWM(0, 0); }
void Motor_RunFor(int16_t left, int16_t right, uint16_t duration_ms)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (duration_ms == 0) Apply(0, 0);
    else Apply(left, right);
    state.remaining_ms = duration_ms;
    __set_PRIMASK(mask);
}
void Motor_GetState(Motor_State *out)
{
    uint32_t mask;
    if (out == 0) return;
    mask = __get_PRIMASK();
    __disable_irq();
    *out = state;
    __set_PRIMASK(mask);
}
void Motor_Tick1msISR(void)
{
    if (state.remaining_ms != 0U && --state.remaining_ms == 0U) Apply(0, 0);
}
void Motor_EmergencyStop(void)
{
    TIM1->CCR1 = 0;
    TIM1->CCR4 = 0;
    TIM1->BDTR &= (uint16_t)~TIM_BDTR_MOE;
    GPIOB->BRR = BOARD_MOTOR_AIN1_PIN | BOARD_MOTOR_AIN2_PIN |
                 BOARD_MOTOR_BIN1_PIN | BOARD_MOTOR_BIN2_PIN;
}
