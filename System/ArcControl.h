#ifndef ARC_CONTROL_H
#define ARC_CONTROL_H
#include <stdint.h>
#include "SpeedControl.h"
#include "LineTracking.h"

#define ARC_TURN_RIGHT (-1)
#define ARC_TURN_LEFT 1
typedef enum {
    ARC_IDLE, ARC_ARMING, ARC_RUNNING, ARC_DONE, ARC_STOPPED,
    ARC_LINE_LOST, ARC_LINE_AMBIGUOUS, ARC_IMU_OFFLINE, ARC_YAW_JUMP,
    ARC_WRONG_WAY, ARC_GEOMETRY_ERROR, ARC_TIMEOUT, ARC_SPEED_FAULT, ARC_BAD_CONFIG
} ArcControl_Status;
typedef struct {
    ArcControl_Status status;
    SpeedControl_Status speed_status;
    LineTracking_Observation line;
    int8_t direction;
    uint8_t tail_active, fast_profile;
    uint8_t white_end_mode, white_end_confirmed;
    float distance_mm;
    int32_t progress_cdeg; /* Course progress; tangent-based entry may begin negative. */
    uint16_t remaining_ms;
    uint32_t elapsed_ms;
} ArcControl_State;

/* Main loop only; call after JY60_Process. Caller must stop any other motion
   controller before entry. This is an isolated test, not route sequencing. */
void ArcControl_Init(void);
uint8_t ArcControl_StartTest(int8_t direction);
/* Fast valid-line commands are scaled together; all-white tail stays slow.
   Preparation 10..2000 ms; caller keeps the ordinary entry gate and guards. */
uint8_t ArcControl_StartFast(int8_t direction, uint16_t preparation_ms);
/* Select probes for entry, preparation and the first motor targets only.
   bit 0 = left probe 1. Nonzero mask required; running uses all eight probes. */
uint8_t ArcControl_StartFastWithEntryMask(int8_t direction, uint16_t preparation_ms, uint8_t entry_mask);
/* Follow to a confirmed all-white endpoint in the late-arc window. At
   180 degrees with black still visible, continue within the existing bounds.
   Entry mask applies only to preparation/launch; endpoint uses all eight. */
uint8_t ArcControl_StartFastToWhite(int8_t direction, uint16_t preparation_ms, uint8_t entry_mask);
/* Direct diagonal entry: measure course progress from the given nominal
   tangent, preserving actual-motion wrong-way checks. No alignment command. */
uint8_t ArcControl_StartFastToWhiteWithTangent(int8_t direction, uint16_t preparation_ms,
                                             uint8_t entry_mask, int32_t tangent_cdeg);
void ArcControl_Stop(void);
void ArcControl_Process(void);
void ArcControl_GetState(ArcControl_State *out);
float ArcControl_PathLengthMm(void);
#endif
