#ifndef STRAIGHT_CONTROL_H
#define STRAIGHT_CONTROL_H
#include <stdint.h>
#include "SpeedControl.h"

typedef enum {
    STRAIGHT_IDLE, STRAIGHT_ARMING, STRAIGHT_RUNNING, STRAIGHT_DONE,
    STRAIGHT_STOPPED, STRAIGHT_IMU_OFFLINE, STRAIGHT_HEADING_ERROR,
    STRAIGHT_TIMEOUT, STRAIGHT_SPEED_FAULT, STRAIGHT_BAD_CONFIG
} StraightControl_Status;
typedef struct {
    StraightControl_Status status;
    SpeedControl_Status speed_status;
    float distance_mm;
    float target_distance_mm;
    int32_t heading_error_cdeg;
    int32_t reference_yaw_cdeg; /* Actual selected heading, not current yaw. */
    uint8_t reference_valid; /* Captured at launch, or supplied by the route. */
    uint8_t fast_profile;
    uint16_t remaining_ms;
    uint32_t elapsed_ms; /* From wheel start; latched at finish. */
    uint32_t total_elapsed_ms; /* From K2, including preparation. */
} StraightControl_State;

/* All functions run in the main loop. JY60_Process must precede Process. */
void StraightControl_Init(void);
uint8_t StraightControl_StartTest(void); /* Arms; never starts on boot. */
uint8_t StraightControl_StartABTest(void); /* Same controller, 1000 mm segment. */
/* Same 1 m profile and 2 s preparation, but keep a supplied route heading.
   Valid range [-18000,18000] centidegrees. Never recapture the C departure yaw. */
uint8_t StraightControl_StartABWithHeading(int32_t heading_cdeg);
/* Explicit fast 1 m entries: 2 s standalone/first segment, 200 ms handoff.
   Preparation must be 10..2000 ms. Normal entry points remain unchanged. */
uint8_t StraightControl_StartFastAB(uint16_t preparation_ms);
/* Task 1 only: 1000 mm OR any black channel confirmed for 30 ms. */
uint8_t StraightControl_StartFastABUntilLine(uint16_t preparation_ms);
uint8_t StraightControl_StartFastABWithHeading(int32_t heading_cdeg, uint16_t preparation_ms);
/* 走够 gate_mm 后才启用见线停车（第2问 CD 段避开 C 点附近的线）。 */
uint8_t StraightControl_StartFastABWithHeadingUntilLine(int32_t heading_cdeg, uint16_t preparation_ms,
                                                        float gate_mm);
/* Same tested fast controller; diagonal length comes from course geometry.
   Retain the route's planned heading, never the residual post-turn heading. */
uint8_t StraightControl_StartFastDiagonalWithHeading(int32_t heading_cdeg, uint16_t preparation_ms);
/* Direct AC/BD optical approach: fast, slowed near nominal diagonal end;
   outer controller stops at the line, max distance/time mean failure. */
uint8_t StraightControl_StartDirectApproachWithHeading(int32_t heading_cdeg, uint16_t preparation_ms);
/* Bounded normal-speed reacquisition after aligning at C or D. */
uint8_t StraightControl_StartDirectTangentSearchWithHeading(int32_t heading_cdeg, uint16_t preparation_ms);
/* approach_c=0: fast AM at user-configured distance; 1: normal-speed 500 mm
   MC. Fixed route heading survives preparation. */
uint8_t StraightControl_StartMidpointLegWithHeading(uint8_t approach_c, int32_t heading_cdeg,
                                                 uint16_t preparation_ms);
/* Fast B->CD midpoint leg, independently adjustable from AM. */
uint8_t StraightControl_StartBMidpointLegWithHeading(int32_t heading_cdeg, uint16_t preparation_ms);
/* Normal-speed search. Outer route stops it at a confirmed line; the
   distance/timeout are failure bounds, not a fixed C location. */
uint8_t StraightControl_StartLineSearchWithHeading(int32_t heading_cdeg, uint16_t preparation_ms);
/* Normal-speed, fixed-heading B exit compensation, encoder-limited. */
uint8_t StraightControl_StartBAdvanceWithHeading(int32_t heading_cdeg, uint16_t preparation_ms);
void StraightControl_Stop(void); /* Cancels countdown and stops the speed loop. */
void StraightControl_Process(void);
void StraightControl_GetState(StraightControl_State *out);
#endif
