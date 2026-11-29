#ifndef ROUTE2_CONTROL_H
#define ROUTE2_CONTROL_H
#include <stdint.h>
#include "StraightControl.h"
#include "ArcControl.h"

typedef enum { ROUTE2_TO_C = 2, ROUTE2_FULL_LAP = 4 } Route2Control_Goal;
typedef enum {
    ROUTE2_IDLE, ROUTE2_RUNNING, ROUTE2_DONE, ROUTE2_STOPPED,
    ROUTE2_STRAIGHT_FAULT, ROUTE2_ARC_FAULT, ROUTE2_TIMEOUT, ROUTE2_BAD_CONFIG
} Route2Control_Status;
typedef struct {
    Route2Control_Status status;
    Route2Control_Goal goal;
    uint8_t segment; /* 1=AB, 2=BC, 3=CD, 4=DA; 0=not selected. */
    uint8_t completed_segments, arming, tail_active, black_mask, fast_profile;
    StraightControl_Status straight_status;
    ArcControl_Status arc_status;
    SpeedControl_Status speed_status;
    float segment_distance_mm, distance_mm;
    int32_t heading_error_cdeg, arc_progress_cdeg;
    int32_t ab_reference_yaw_cdeg;
    uint8_t ab_reference_valid;
    int32_t last_straight_error_cdeg; /* Retain AB/CD end error at arc entry. */
    uint32_t elapsed_ms; /* From K2; includes every segment's 2 s preparation. */
    uint32_t drive_ms; /* Sum of the child controllers' moving times. */
} Route2Control_State;

/* Main loop only. When active, call this Process INSTEAD OF the individual
   child Process functions: it checks the global deadline before advancing the
   active child. Never start another motion owner until completion/stop/fault.
   Reuses the existing low-speed profiles without altering their gains/guards. */
void Route2Control_Init(void);
uint8_t Route2Control_Start(Route2Control_Goal goal);
/* Full lap, explicit fast profile, 30 s from K2 including initial preparation. */
uint8_t Route2Control_StartFast(void);
void Route2Control_Stop(void); /* Always cancels both child controllers. */
uint8_t Route2Control_IsActive(void);
void Route2Control_Process(void);
void Route2Control_GetState(Route2Control_State *out);
#endif
