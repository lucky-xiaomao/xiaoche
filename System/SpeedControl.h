#ifndef SPEED_CONTROL_H
#define SPEED_CONTROL_H
#include <stdint.h>
#define SPEED_WHEEL_LEFT 1U
#define SPEED_WHEEL_RIGHT 2U
#define SPEED_WHEEL_BOTH 3U
typedef enum {
    SPEED_IDLE, SPEED_RUNNING, SPEED_DONE, SPEED_STOPPED,
    SPEED_STALL_LEFT, SPEED_STALL_RIGHT, SPEED_DIRECTION_LEFT,
    SPEED_DIRECTION_RIGHT, SPEED_MAIN_TIMEOUT, SPEED_BAD_CONFIG
} SpeedControl_Status;
/* First feedback/heartbeat fault, captured BEFORE braking. Stop preserves it;
   Init or a new start attempt clears it. Historical evidence, not live output. */
typedef struct {
    uint8_t valid;
    SpeedControl_Status status;
    uint16_t left_no_counts_ms, right_no_counts_ms;
    float left_target_mm_s, right_target_mm_s;
    float left_speed_mm_s, right_speed_mm_s;
    int16_t left_pwm, right_pwm;
    int32_t left_delta, right_delta, left_total, right_total;
} SpeedControl_Fault;

typedef struct {
    SpeedControl_Status status;
    uint16_t remaining_ms;
    uint8_t wheel_mask;
    float left_target_mm_s, right_target_mm_s;
    float left_speed_mm_s, right_speed_mm_s;
    int16_t left_pwm, right_pwm;
    SpeedControl_Fault fault;
} SpeedControl_State;

void SpeedControl_Init(void); /* Before starting the 1 ms SysTick. */
/* Forward-only, bounded bench test. Main loop only. No automatic startup. */
uint8_t SpeedControl_StartTest(uint8_t wheel_mask);
/* Forward-only targets in mm/s, bounded by config and a non-renewable deadline.
   Main loop only. These use the same tested PI, PWM limit and feedback guards. */
uint8_t SpeedControl_StartForward(float left_mm_s, float right_mm_s, uint16_t duration_ms);
/* Explicit opt-in fast profile; same PI/PWM/ramp/feedback/deadline guards. */
uint8_t SpeedControl_StartForwardFast(float left_mm_s, float right_mm_s, uint16_t duration_ms);
uint8_t SpeedControl_StartFastTest(void); /* Both wheels; 4 s; bench first. */
/* Dedicated in-place mode: direction +1=left (left wheel reverse), -1=right.
   Speed is a positive magnitude, limited by VEHICLE_TURN_MAX_WHEEL_MM_S.
   Direction cannot change until stopped/restarted. Ordinary APIs stay forward-only. */
uint8_t SpeedControl_StartInPlace(int8_t direction, float wheel_mm_s, uint16_t duration_ms);
uint8_t SpeedControl_SetTurnSpeed(float wheel_mm_s);
uint8_t SpeedControl_SetTargets(float left_mm_s, float right_mm_s);
void SpeedControl_Stop(void); /* Also stops any open-loop command. */
void SpeedControl_Heartbeat(void); /* Main loop must keep running. */
void SpeedControl_SampleISR(void); /* After Encoder_SampleISR, every 10 ms. */
void SpeedControl_GetState(SpeedControl_State *out);
#endif
