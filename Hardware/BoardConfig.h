#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
#include "stm32f10x.h"

/* ================= 我们的车 · 接线配置（2026-11-15） =================
   主控 STM32F103 / 电机 JGB37-520 + TB6612 / 姿态 JY60
   循迹 5 路数字量灰度 / OLED 软 I2C / 2 按键
   与 FINAL 的差异：灰度 8 路->5 路且极性相反，左右编码器互换。
   ===================================================================== */

/* ---------- 蜂鸣器（未装也可，PA15 悬空不影响运行） ---------- */
#define BOARD_BUZZER_PORT GPIOA
#define BOARD_BUZZER_PIN GPIO_Pin_15
#define BOARD_BUZZER_ACTIVE_LEVEL 0U

/* ---------- 按键 ---------- */
#define BOARD_KEY_PORT GPIOB
#define BOARD_KEY1_PIN GPIO_Pin_1
#define BOARD_KEY2_PIN GPIO_Pin_0
#define BOARD_KEY_ACTIVE_LEVEL 0U
#define BOARD_KEY_DEBOUNCE_MS 20U

/* ---------- OLED（软件 I2C） ---------- */
#define BOARD_OLED_PORT GPIOB
#define BOARD_OLED_SCL_PIN GPIO_Pin_8
#define BOARD_OLED_SDA_PIN GPIO_Pin_9
#define BOARD_OLED_ADDRESS 0x78U

/* ---------- TB6612 ---------- */
#define BOARD_MOTOR_PWM_PORT GPIOA
#define BOARD_MOTOR_PWMA_PIN GPIO_Pin_11 /* TIM1_CH4 */
#define BOARD_MOTOR_PWMB_PIN GPIO_Pin_8  /* TIM1_CH1 */
#define BOARD_MOTOR_DIR_PORT GPIOB
#define BOARD_MOTOR_AIN1_PIN GPIO_Pin_13
#define BOARD_MOTOR_AIN2_PIN GPIO_Pin_12
#define BOARD_MOTOR_BIN1_PIN GPIO_Pin_14
#define BOARD_MOTOR_BIN2_PIN GPIO_Pin_15
#define BOARD_MOTOR_PWM_HZ 20000UL

/* A 路对应哪个轮子：暂按“A 路 = 左轮”（左编码器在 TIM2/PA0-PA1，与 A 路同侧）。
   ★ 架空实测：给左轮正转指令，若转的是右轮，把本项改成 0。
     A 路与 B 路互换后，方向符号也要一起复核。 */
#define BOARD_MOTOR_LEFT_IS_A 1
/* 电机方向：实测第 10 页两轮均倒转，说明 JGB37-520 的红黑线极性与原车 513X 相反，
   逻辑正需要 +1（原来沿用 FINAL 的 -1 导致倒着走）。 */
#define BOARD_MOTOR_LEFT_SIGN 1 /* 逻辑正 = 车前进 */
#define BOARD_MOTOR_RIGHT_SIGN 1
#define BOARD_MOTOR_TEST_PWM 200 /* 千分比：20%，开环 */
#define BOARD_MOTOR_TEST_MS 1000U

/* ---------- 编码器：左右与 FINAL 互换 ----------
   我们：左电机编码器 PA0/PA1 (TIM2)，右电机编码器 PB6/PB7 (TIM4)
   FINAL：左 TIM4，右 TIM2                                       */
#define BOARD_ENCODER_LEFT_TIMER TIM2
#define BOARD_ENCODER_LEFT_PORT GPIOA
#define BOARD_ENCODER_LEFT_PINS (GPIO_Pin_0 | GPIO_Pin_1)
#define BOARD_ENCODER_RIGHT_TIMER TIM4
#define BOARD_ENCODER_RIGHT_PORT GPIOB
#define BOARD_ENCODER_RIGHT_PINS (GPIO_Pin_6 | GPIO_Pin_7)
/* 编码器符号必须与“物理前进”一致，不能只为了消掉 DIR 报警而乱填。
   事实链：DIR-L 出现时指令为正、电机实际倒转，此时 TIM2 计数在上升
   → 物理正转时 TIM2 计数下降 → 左轮取 -1；右轮对称取 +1。 */
#define BOARD_ENCODER_LEFT_SIGN -1
#define BOARD_ENCODER_RIGHT_SIGN 1
#define BOARD_ENCODER_SAMPLE_MS 10U
#define BOARD_ENCODER_FILTER 6U

/* ---------- 5 路数字量灰度 ----------
   OUT1 最左 .. OUT5 最右 -> PB10 / PB11 / PB3 / PB4 / PB5
   全部选 5V 容忍(FT)引脚；PB3/PB4 需关 JTAG，Board.c 已处理。          */
#define BOARD_GRAY_COUNT 5U
#define BOARD_GRAY_1_PORT GPIOB
#define BOARD_GRAY_1_PIN GPIO_Pin_10
#define BOARD_GRAY_2_PORT GPIOB
#define BOARD_GRAY_2_PIN GPIO_Pin_11
#define BOARD_GRAY_3_PORT GPIOB
#define BOARD_GRAY_3_PIN GPIO_Pin_3
#define BOARD_GRAY_4_PORT GPIOB
#define BOARD_GRAY_4_PIN GPIO_Pin_4
#define BOARD_GRAY_5_PORT GPIOB
#define BOARD_GRAY_5_PIN GPIO_Pin_5

/* 数字量灰度输出极性：资料标注“白=低电平、黑=高电平”，故黑=1。
   ★ 若 GRAY 页在白底上 BLACK 显示全 1，说明极性相反，把本项改成 0。 */
#define BOARD_GRAY_BLACK_LEVEL 1U

/* ---------- JY60 ---------- */
#define BOARD_JY60_PORT GPIOA
#define BOARD_JY60_TX_PIN GPIO_Pin_2
#define BOARD_JY60_RX_PIN GPIO_Pin_3
#define BOARD_JY60_BAUD 9600UL
#define BOARD_JY60_TIMEOUT_MS 500UL

#if ((BOARD_MOTOR_LEFT_SIGN != 1) && (BOARD_MOTOR_LEFT_SIGN != -1)) || \
    ((BOARD_MOTOR_RIGHT_SIGN != 1) && (BOARD_MOTOR_RIGHT_SIGN != -1)) || \
    ((BOARD_ENCODER_LEFT_SIGN != 1) && (BOARD_ENCODER_LEFT_SIGN != -1)) || \
    ((BOARD_ENCODER_RIGHT_SIGN != 1) && (BOARD_ENCODER_RIGHT_SIGN != -1))
#error "Direction signs must be +1 or -1"
#endif
#endif
