#include "Route2Control.h"
#include "VehicleConfig.h"
#include "Timebase.h"
#include "Gray.h"
#include <string.h>

static Route2Control_State state;
static uint32_t started_ms, last_process_ms, completed_drive_ms;
static uint32_t route_timeout_ms;
static float completed_distance_mm;

static void StopChildren(void)
{
    StraightControl_Stop();
    ArcControl_Stop();
}
static void Snapshot(void)
{
    if (state.segment == 1U || state.segment == 3U) {
        StraightControl_State straight;
        StraightControl_GetState(&straight);
        state.straight_status = straight.status;
        state.speed_status = straight.speed_status;
        state.arming = straight.status == STRAIGHT_ARMING;
        state.tail_active = 0;
        state.segment_distance_mm = straight.distance_mm;
        state.heading_error_cdeg = straight.heading_error_cdeg;
        state.last_straight_error_cdeg = straight.heading_error_cdeg;
        if (state.segment == 1U && !state.ab_reference_valid && straight.reference_valid &&
            (straight.status == STRAIGHT_RUNNING || straight.status == STRAIGHT_DONE)) {
            /* Actual AB departure reference, NOT the button-press or B yaw. */
            state.ab_reference_yaw_cdeg = straight.reference_yaw_cdeg;
            state.ab_reference_valid = 1;
        }
        state.arc_progress_cdeg = 0;
        state.drive_ms = completed_drive_ms + straight.elapsed_ms;
        state.black_mask = Gray_ReadBlack();
    } else if (state.segment == 2U || state.segment == 4U) {
        ArcControl_State arc;
        ArcControl_GetState(&arc);
        state.arc_status = arc.status;
        state.speed_status = arc.speed_status;
        state.arming = arc.status == ARC_ARMING;
        state.tail_active = arc.tail_active;
        state.segment_distance_mm = arc.distance_mm;
        state.heading_error_cdeg = 0;
        state.arc_progress_cdeg = arc.progress_cdeg;
        state.drive_ms = completed_drive_ms + arc.elapsed_ms;
        state.black_mask = arc.line.black_mask;
    }
    state.distance_mm = completed_distance_mm + state.segment_distance_mm;
}
static void Finish(Route2Control_Status status)
{
    if (state.status == ROUTE2_RUNNING) state.elapsed_ms = (uint32_t)(Timebase_Millis() - started_ms);
    /* State already holds the child result: stop must not overwrite the cause. */
    StopChildren();
    state.status = status;
    state.arming = 0;
}
static uint8_t StartSegment(void)
{
    uint8_t ok;
    StopChildren(); /* Cancel both ownership states before assigning the next. */
    if (state.segment == 1U || state.segment == 3U) {
        /* 第1段 AB 改为“见线即停”：B 点就是 BC 半圆弧的起点，那一排黑线是天然的到点标记。
           原来用纯 1000mm 距离，实际走过 B 点时车头/探头已经越过弧线，第2段 Arc 启动
           看不到线，直接报 LOST。改成见线停车后，探头正好压在线上，半圆可以无缝接上。
           1000mm 仍作为“一直没见到线”时的兜底。 */
        if (state.segment == 1U) ok = state.fast_profile ? StraightControl_StartFastABUntilLine(VEHICLE_STRAIGHT_ARM_MS) :
                                                        StraightControl_StartABTest();
        else {
            int32_t return_heading;
            if (!state.ab_reference_valid) { Finish(ROUTE2_BAD_CONFIG); return 0; }
            /* CD is parallel to AB, in the opposite direction. Re-capturing
               C's measured yaw would preserve the half-circle exit error. */
            return_heading = state.ab_reference_yaw_cdeg >= 0 ?
                             state.ab_reference_yaw_cdeg - 18000L : state.ab_reference_yaw_cdeg + 18000L;
            /* BC 出弯后车身固定偏左，CD 盲走时补一个小的右偏；
               偏置量在 VehicleConfig.h 的 VEHICLE_CD_HEADING_OFFSET_CDEG。 */
            return_heading += VEHICLE_CD_HEADING_OFFSET_CDEG;
            if (return_heading > 18000L) return_heading -= 36000L;
            else if (return_heading < -18000L) return_heading += 36000L;
            ok = state.fast_profile ? StraightControl_StartFastABWithHeadingUntilLine(return_heading, VEHICLE_FAST_HANDOFF_MS, 700.0f) :
                                      StraightControl_StartABWithHeading(return_heading);
        }
        Snapshot();
        if (!ok) Finish(ROUTE2_STRAIGHT_FAULT);
    } else if (state.segment == 2U || state.segment == 4U) {
        /* B->C and D->A are both right turns when following task 2. Entry must
           already have a valid line. No blind search, teleport or manual fix. */
        ok = state.fast_profile ? ArcControl_StartFast(ARC_TURN_RIGHT, VEHICLE_FAST_HANDOFF_MS) :
                                  ArcControl_StartTest(ARC_TURN_RIGHT);
        Snapshot();
        if (!ok) Finish(ROUTE2_ARC_FAULT);
    } else {
        Finish(ROUTE2_BAD_CONFIG);
        ok = 0;
    }
    return ok;
}
void Route2Control_Init(void)
{
    memset(&state, 0, sizeof(state));
    started_ms = last_process_ms = completed_drive_ms = 0;
    completed_distance_mm = 0;
    route_timeout_ms = 0;
}
static uint8_t Start(Route2Control_Goal goal, uint8_t fast_profile)
{
    uint32_t child_budget;
    StopChildren();
    Route2Control_Init();
    state.goal = goal;
    state.fast_profile = fast_profile;
    route_timeout_ms = fast_profile ? VEHICLE_ROUTE2_FAST_TIMEOUT_MS : VEHICLE_ROUTE2_TIMEOUT_MS;
    child_budget = 2UL * (VEHICLE_STRAIGHT_ARM_MS + VEHICLE_AB_TIMEOUT_MS) +
                   2UL * (VEHICLE_ARC_ARM_MS + VEHICLE_ARC_TIMEOUT_MS);
    if ((goal != ROUTE2_TO_C && goal != ROUTE2_FULL_LAP) ||
        (!fast_profile && (VEHICLE_ROUTE2_TIMEOUT_MS <= child_budget || VEHICLE_ROUTE2_TIMEOUT_MS > 120000UL)) ||
        (fast_profile && (VEHICLE_FAST_HANDOFF_MS < 10U || VEHICLE_FAST_HANDOFF_MS > 2000U ||
                         route_timeout_ms <= VEHICLE_STRAIGHT_ARM_MS + 3UL * VEHICLE_FAST_HANDOFF_MS ||
                         route_timeout_ms > 30000UL))) {
        Finish(ROUTE2_BAD_CONFIG); return 0;
    }
    started_ms = last_process_ms = Timebase_Millis();
    state.segment = 1;
    state.status = ROUTE2_RUNNING;
    return StartSegment();
}
uint8_t Route2Control_Start(Route2Control_Goal goal) { return Start(goal, 0); }
uint8_t Route2Control_StartFast(void) { return Start(ROUTE2_FULL_LAP, 1); }
void Route2Control_Stop(void)
{
    if (state.status == ROUTE2_RUNNING) Snapshot();
    Finish(ROUTE2_STOPPED);
}
uint8_t Route2Control_IsActive(void) { return state.status == ROUTE2_RUNNING; }
void Route2Control_Process(void)
{
    uint32_t now;
    uint8_t done;
    if (state.status != ROUTE2_RUNNING) return;
    now = Timebase_Millis();
    if ((uint32_t)(now - last_process_ms) < 10U) return;
    last_process_ms = now;
    state.elapsed_ms = (uint32_t)(now - started_ms);
    /* Global deadline spans preparation, movement and all transitions; child
       starts cannot reset it. Check BEFORE a child's preparation can expire. */
    if (state.elapsed_ms >= route_timeout_ms) {
        Snapshot(); Finish(ROUTE2_TIMEOUT); return;
    }
    if (state.segment == 1U || state.segment == 3U) StraightControl_Process();
    else if (state.segment == 2U || state.segment == 4U) ArcControl_Process();
    else { Finish(ROUTE2_BAD_CONFIG); return; }
    Snapshot();
    if (state.segment == 1U || state.segment == 3U) {
        done = state.straight_status == STRAIGHT_DONE;
        if (!done && state.straight_status != STRAIGHT_ARMING && state.straight_status != STRAIGHT_RUNNING) {
            Finish(ROUTE2_STRAIGHT_FAULT); return;
        }
    } else if (state.segment == 2U || state.segment == 4U) {
        done = state.arc_status == ARC_DONE;
        if (!done && state.arc_status != ARC_ARMING && state.arc_status != ARC_RUNNING) {
            Finish(ROUTE2_ARC_FAULT); return;
        }
    } else { Finish(ROUTE2_BAD_CONFIG); return; }
    if (!done) return;
    ++state.completed_segments;
    if (state.completed_segments == (uint8_t)state.goal) { Finish(ROUTE2_DONE); return; }
    completed_distance_mm = state.distance_mm;
    completed_drive_ms = state.drive_ms;
    ++state.segment;
    StartSegment();
}
void Route2Control_GetState(Route2Control_State *out) { if (out != 0) *out = state; }
