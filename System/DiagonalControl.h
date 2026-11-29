#ifndef DIAGONAL_CONTROL_H
#define DIAGONAL_CONTROL_H
#include <stdint.h>
#include "StraightControl.h"
#include "TurnControl.h"
#include "ArcControl.h"

typedef enum {
    DIAGONAL_IDLE, DIAGONAL_RUNNING, DIAGONAL_DONE, DIAGONAL_STOPPED,
    DIAGONAL_TURN_FAULT, DIAGONAL_STRAIGHT_FAULT, DIAGONAL_TIMEOUT, DIAGONAL_BAD_CONFIG,
    DIAGONAL_LINE_NOT_FOUND, DIAGONAL_ARC_FAULT
} DiagonalControl_Status;
typedef enum {
    DIAGONAL_TURN_OUT = 1, DIAGONAL_DRIVE = 2, DIAGONAL_ALIGN_C = 3,
    DIAGONAL_APPROACH_C = 4, /* Search towards C until a valid line. */
    DIAGONAL_FOLLOW_CB = 5,
    DIAGONAL_TURN_B = 6, DIAGONAL_DRIVE_BM = 7, /* BM historically; BD in direct mode. */
    DIAGONAL_ALIGN_D = 8,
    DIAGONAL_APPROACH_D = 9, /* Right-side line: stop D or enter D->A. */
    DIAGONAL_FOLLOW_DA = 10,
    /* Retired B alignment/advance stages; enum values retained for compatibility. */
    DIAGONAL_ALIGN_B = 11, DIAGONAL_ADVANCE_B = 12
} DiagonalControl_Stage;
typedef struct {
    DiagonalControl_Status status;
    uint8_t stage, completed_stages, arming, black_mask, reference_valid;
    uint8_t via_midpoint, continue_to_d, complete_lap;
    uint8_t completed_laps, target_laps;
    uint8_t line_detected;
    uint8_t d_line_detected;
    uint8_t ac_arrival_detected, bd_arrival_detected;
    TurnControl_Status turn_status;
    StraightControl_Status straight_status;
    ArcControl_Status arc_status;
    SpeedControl_Status speed_status;
    float distance_mm, target_distance_mm;
    float segment_distance_mm, segment_target_mm;
    float line_entry_distance_mm;
    float d_line_entry_distance_mm;
    float ac_arrival_distance_mm, bd_arrival_distance_mm;
    int32_t face_error_cdeg;
    int32_t d_face_error_cdeg;
    int32_t base_yaw_cdeg, diagonal_yaw_cdeg;
    int32_t heading_error_cdeg, turn_angle_cdeg;
    uint32_t elapsed_ms;
} DiagonalControl_State;

void DiagonalControl_Init(void);
/* Original direct A->C test: start A facing B, stop C after alignment. */
uint8_t DiagonalControl_StartAC(void);
/* A->M, FACE, bounded line search, C->B left arc.
   Start A facing B; stop after the arc. Original direct AC stays isolated. */
uint8_t DiagonalControl_StartACViaMidpoint(void);
/* A->M->C->B, then B->M->D. Use A's original heading throughout.
   Stop when right probes 4..8 confirm D's line; no D->A arc. */
uint8_t DiagonalControl_StartToDViaMidpoint(void);
/* Full midpoint route: C->B and D->A finish on confirmed late all-white.
   D line acquisition enters the right arc; A all-white stops the route. */
uint8_t DiagonalControl_StartLapViaMidpoint(void);
/* Current route: AC/BD optical arrivals directly enter CB/DA respectively.
   After CB white end, turn directly to the configured C->D-relative heading.
   No face-A or 230 mm advance stage is executed.
   Neither endpoint aligns/searches before its arc. DA white end stops A. */
uint8_t DiagonalControl_StartLapDirect(void);
/* Four direct laps; retain original heading and cumulative time/distance. */
uint8_t DiagonalControl_StartFourLapsDirect(void);
void DiagonalControl_Process(void);
void DiagonalControl_Stop(void); /* Also cancels turn, straight and arc. */
uint8_t DiagonalControl_IsActive(void);
void DiagonalControl_GetState(DiagonalControl_State *out);
#endif
