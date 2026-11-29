#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>
typedef struct {
    int16_t left_pwm, right_pwm;
    uint16_t remaining_ms;
} Motor_State;
void Motor_Init(void);
/* Logical L/R commands, -1000..+1000 per mille, clamped. Zero = short brake.
   Continuous command; cancels any timed run. STBY is wired high, not software controlled. */
void Motor_SetPWM(int16_t left, int16_t right);
void Motor_Stop(void); /* Both channels short brake. */
void Motor_RunFor(int16_t left, int16_t right, uint16_t duration_ms);
void Motor_GetState(Motor_State *state);
void Motor_Tick1msISR(void);
void Motor_EmergencyStop(void); /* Fault-handler only; disables PWM outputs. */
#endif
