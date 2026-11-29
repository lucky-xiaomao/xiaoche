#ifndef TURN_CONTROL_H
#define TURN_CONTROL_H
#include <stdint.h>
#include "SpeedControl.h"
#define TURN_LEFT 1
#define TURN_RIGHT (-1)
typedef enum {
    TURN_IDLE, TURN_ARMING, TURN_RUNNING, TURN_SETTLING, TURN_DONE, TURN_STOPPED,
    TURN_IMU_OFFLINE, TURN_YAW_JUMP, TURN_WRONG_WAY, TURN_GEOMETRY_ERROR,
    TURN_TIMEOUT, TURN_SPEED_FAULT, TURN_BAD_CONFIG
} TurnControl_Status;
typedef struct {
    TurnControl_Status status;
    SpeedControl_Status speed_status;
    int8_t direction;
    uint8_t reference_valid;
    int32_t start_yaw_cdeg, target_yaw_cdeg, commanded_cdeg;
    int32_t turned_cdeg, error_cdeg;
    float wheel_travel_mm, center_drift_mm;
    uint16_t remaining_ms;
    uint32_t elapsed_ms;
} TurnControl_State;

/* Main loop after JY60_Process; caller cancels other outer controllers first.
   Final yaw error is recorded, not a completion gate. No line following,
   no start on boot, no automatic corrective retries. */
void TurnControl_Init(void);
uint8_t TurnControl_StartTest(int8_t direction); /* +/-atan(800/1000) ~=38.66 deg. */
uint8_t TurnControl_StartToHeading(int32_t target_cdeg, uint16_t preparation_ms);
/* BOUT: brake until both encoder totals stay unchanged for the configured
   window; bounded wait, then normal absolute-heading turn and feedback guards. */
uint8_t TurnControl_StartToHeadingAfterStop(int32_t target_cdeg, uint16_t preparation_ms);
/* Slower FACE profile only; identical settling and feedback checks. */
uint8_t TurnControl_StartToHeadingPrecise(int32_t target_cdeg, uint16_t preparation_ms);
/* Relative angle uses yaw at actual departure; left positive, same guards. */
uint8_t TurnControl_StartRelative(int32_t angle_cdeg, uint16_t preparation_ms);
void TurnControl_Process(void);
void TurnControl_Stop(void);
uint8_t TurnControl_IsActive(void);
void TurnControl_GetState(TurnControl_State *out);
#endif
