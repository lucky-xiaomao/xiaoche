#include "DiagonalControl.h"
#include "CourseGeometry.h"
#include "VehicleConfig.h"
#include "Timebase.h"
#include "Gray.h"
#include <string.h>

static DiagonalControl_State state;
static uint32_t started_ms, last_process_ms;
static uint32_t route_timeout_ms;
static float completed_distance_mm;
static uint32_t line_since_ms;
static uint8_t line_pending;
static uint8_t DirectLap(void) { return state.complete_lap && !state.via_midpoint; }
static uint16_t HandoffMs(void)
{
    if (!DirectLap()) return VEHICLE_DIAGONAL_HANDOFF_MS;
    if (state.stage == DIAGONAL_ALIGN_B || state.stage == DIAGONAL_ADVANCE_B ||
        state.stage == DIAGONAL_TURN_B || state.stage == DIAGONAL_DRIVE_BM) return VEHICLE_B_HANDOFF_MS;
    return VEHICLE_DIRECT_HANDOFF_MS;
}
static uint8_t DirectApproachStage(void)
{
    return DirectLap() && (state.stage == DIAGONAL_DRIVE || state.stage == DIAGONAL_DRIVE_BM);
}
static int32_t LegAngle(void)
{
    return state.via_midpoint ? CourseGeometry_MidpointAngleCdeg() : CourseGeometry_DiagonalAngleCdeg();
}
static uint8_t LineConfirmed(uint32_t now, uint8_t mask)
{
    LineTracking_Observation line;
    LineTracking_Observe((uint8_t)(state.black_mask & mask), &line);
    if (line.quality != LINE_VALID) { line_pending = 0; return 0; }
    if (!line_pending) { line_pending = 1; line_since_ms = now; }
    return (uint32_t)(now - line_since_ms) >= VEHICLE_MIDPOINT_LINE_CONFIRM_MS;
}

static uint8_t StraightStage(void)
{
    return state.stage == DIAGONAL_DRIVE || state.stage == DIAGONAL_APPROACH_C ||
           state.stage == DIAGONAL_DRIVE_BM || state.stage == DIAGONAL_APPROACH_D || state.stage == DIAGONAL_ADVANCE_B;
}
static uint8_t SearchStage(void)
{
    return state.stage == DIAGONAL_APPROACH_C || state.stage == DIAGONAL_APPROACH_D;
}
static uint8_t ArcStage(void)
{
    return state.stage == DIAGONAL_FOLLOW_CB || state.stage == DIAGONAL_FOLLOW_DA;
}
static uint8_t TurnStage(void)
{
    return state.stage == DIAGONAL_TURN_OUT || state.stage == DIAGONAL_ALIGN_C ||
           state.stage == DIAGONAL_TURN_B || state.stage == DIAGONAL_ALIGN_D || state.stage == DIAGONAL_ALIGN_B;
}
static int32_t ReturnHeading(void) { return CourseGeometry_WrapCdeg(state.base_yaw_cdeg + 18000L); }
static int32_t BHeading(void)
{
    return CourseGeometry_WrapCdeg(ReturnHeading() +
        (DirectLap() ? VEHICLE_DIRECT_BD_ANGLE_CDEG : LegAngle()));
}

uint8_t DiagonalControl_IsActive(void) { return state.status == DIAGONAL_RUNNING; }
static void StopChildren(void)
{
    TurnControl_Stop();
    StraightControl_Stop();
    ArcControl_Stop();
}
static void Snapshot(void)
{
    if (StraightStage()) {
        StraightControl_State straight;
        StraightControl_GetState(&straight);
        state.straight_status = straight.status;
        state.speed_status = straight.speed_status;
        state.arming = straight.status == STRAIGHT_ARMING;
        state.segment_distance_mm = straight.distance_mm;
        state.segment_target_mm = straight.target_distance_mm;
        state.distance_mm = completed_distance_mm + straight.distance_mm;
        state.heading_error_cdeg = straight.heading_error_cdeg;
    } else if (ArcStage()) {
        ArcControl_State arc;
        ArcControl_GetState(&arc);
        state.arc_status = arc.status;
        state.speed_status = arc.speed_status;
        state.arming = arc.status == ARC_ARMING;
        state.segment_distance_mm = arc.distance_mm;
        state.segment_target_mm = ArcControl_PathLengthMm();
        state.distance_mm = completed_distance_mm + arc.distance_mm;
        state.turn_angle_cdeg = arc.progress_cdeg;
    } else if (TurnStage()) {
        TurnControl_State turn;
        TurnControl_GetState(&turn);
        state.turn_status = turn.status;
        state.speed_status = turn.speed_status;
        state.arming = turn.status == TURN_ARMING;
        state.heading_error_cdeg = turn.error_cdeg;
        state.turn_angle_cdeg = turn.turned_cdeg;
        if (state.stage == DIAGONAL_TURN_OUT && turn.reference_valid && !state.reference_valid) {
            /* Capture A->B at actual first-turn departure. All later headings
               refer to it, not to the residual yaw after either stop. */
            state.base_yaw_cdeg = turn.start_yaw_cdeg;
            state.diagonal_yaw_cdeg = CourseGeometry_WrapCdeg(
                state.base_yaw_cdeg - LegAngle());
            state.reference_valid = 1;
        }
    }
    state.black_mask = Gray_ReadBlack();
    if (DiagonalControl_IsActive()) state.elapsed_ms = (uint32_t)(Timebase_Millis() - started_ms);
}
static void Finish(DiagonalControl_Status status)
{
    if (DiagonalControl_IsActive()) Snapshot();
    StopChildren();
    state.status = status;
    state.arming = 0;
}
void DiagonalControl_Init(void)
{
    memset(&state, 0, sizeof(state));
    started_ms = last_process_ms = 0;
    route_timeout_ms = 0;
    completed_distance_mm = 0.0f;
    line_since_ms = 0;
    line_pending = 0;
}
static uint8_t StartStage(void)
{
    uint8_t ok;
    if (state.stage != DIAGONAL_TURN_OUT && !state.reference_valid) {
        Finish(DIAGONAL_BAD_CONFIG); return 0;
    }
    /* C and D require separate continuous confirmation windows. */
    if (SearchStage() || DirectApproachStage()) { line_pending = 0; line_since_ms = 0; }
    if (state.stage == DIAGONAL_TURN_OUT && state.completed_laps > 0U)
        ok = TurnControl_StartToHeadingAfterStop(state.diagonal_yaw_cdeg, VEHICLE_B_HANDOFF_MS);
    else if (state.stage == DIAGONAL_TURN_OUT)
        ok = state.via_midpoint ? TurnControl_StartRelative(-CourseGeometry_MidpointAngleCdeg(), VEHICLE_TURN_ARM_MS) :
                                 TurnControl_StartTest(TURN_RIGHT);
    else if (state.stage == DIAGONAL_DRIVE)
        ok = DirectLap() ? StraightControl_StartDirectApproachWithHeading(state.diagonal_yaw_cdeg, HandoffMs()) :
             state.via_midpoint ? StraightControl_StartMidpointLegWithHeading(0, state.diagonal_yaw_cdeg, HandoffMs()) :
                                 StraightControl_StartFastDiagonalWithHeading(state.diagonal_yaw_cdeg, HandoffMs());
    else if (state.stage == DIAGONAL_ALIGN_C)
        ok = (state.via_midpoint || state.complete_lap) ? TurnControl_StartToHeadingPrecise(state.base_yaw_cdeg, HandoffMs()) :
                                 TurnControl_StartToHeading(state.base_yaw_cdeg, HandoffMs());
    else if (state.stage == DIAGONAL_APPROACH_C && (state.via_midpoint || state.complete_lap))
        ok = DirectLap() ? StraightControl_StartDirectTangentSearchWithHeading(state.base_yaw_cdeg, HandoffMs()) :
                           StraightControl_StartLineSearchWithHeading(state.base_yaw_cdeg, HandoffMs());
    else if (state.stage == DIAGONAL_FOLLOW_CB && (state.via_midpoint || state.complete_lap))
        ok = DirectLap() ? ArcControl_StartFastToWhiteWithTangent(ARC_TURN_LEFT, VEHICLE_FAST_HANDOFF_MS, VEHICLE_MIDPOINT_ENTRY_MASK, state.base_yaw_cdeg) :
             state.complete_lap ? ArcControl_StartFastToWhite(ARC_TURN_LEFT, VEHICLE_FAST_HANDOFF_MS, VEHICLE_MIDPOINT_ENTRY_MASK) :
                                  ArcControl_StartFastWithEntryMask(ARC_TURN_LEFT, VEHICLE_FAST_HANDOFF_MS, VEHICLE_MIDPOINT_ENTRY_MASK);
    else if (state.stage == DIAGONAL_ALIGN_B && DirectLap())
        ok = TurnControl_StartToHeadingPrecise(ReturnHeading(), HandoffMs());
    else if (state.stage == DIAGONAL_ADVANCE_B && DirectLap())
        ok = StraightControl_StartBAdvanceWithHeading(ReturnHeading(), HandoffMs());
    else if (state.stage == DIAGONAL_TURN_B && state.continue_to_d)
        /* From B's nominal west heading turn towards M or directly D.
           Keep A's reference instead of adding the CB exit error. */
        ok = DirectLap() ? TurnControl_StartToHeadingAfterStop(BHeading(), HandoffMs()) :
                           TurnControl_StartToHeading(BHeading(), HandoffMs());
    else if (state.stage == DIAGONAL_DRIVE_BM && state.continue_to_d)
        ok = DirectLap() ? StraightControl_StartDirectApproachWithHeading(
            BHeading(), HandoffMs()) :
            StraightControl_StartBMidpointLegWithHeading(
            BHeading(), HandoffMs());
    else if (state.stage == DIAGONAL_ALIGN_D && state.continue_to_d)
        ok = TurnControl_StartToHeadingPrecise(ReturnHeading(), HandoffMs());
    else if (state.stage == DIAGONAL_APPROACH_D && state.continue_to_d)
        ok = DirectLap() ? StraightControl_StartDirectTangentSearchWithHeading(ReturnHeading(), HandoffMs()) :
                           StraightControl_StartLineSearchWithHeading(ReturnHeading(), HandoffMs());
    else if (state.stage == DIAGONAL_FOLLOW_DA && state.complete_lap)
        ok = DirectLap() ? ArcControl_StartFastToWhiteWithTangent(ARC_TURN_RIGHT, VEHICLE_FAST_HANDOFF_MS, VEHICLE_BD_ENTRY_MASK, ReturnHeading()) :
                           ArcControl_StartFastToWhite(ARC_TURN_RIGHT, VEHICLE_FAST_HANDOFF_MS, VEHICLE_BD_ENTRY_MASK);
    else { Finish(DIAGONAL_BAD_CONFIG); return 0; }
    Snapshot();
    if (!ok) {
        Finish(ArcStage() ? DIAGONAL_ARC_FAULT :
               StraightStage() ? DIAGONAL_STRAIGHT_FAULT : DIAGONAL_TURN_FAULT);
        return 0;
    }
    return 1;
}
static uint8_t Start(uint8_t via_midpoint, uint8_t continue_to_d, uint8_t complete_lap)
{
    uint32_t budget;
    uint32_t search_timeout;
    uint8_t follows_arcs;
    int32_t angle;
    StopChildren();
    DiagonalControl_Init();
    state.via_midpoint = via_midpoint;
    state.continue_to_d = continue_to_d;
    state.complete_lap = complete_lap;
    state.target_laps = 1;
    follows_arcs = via_midpoint || complete_lap;
    search_timeout = DirectLap() ? VEHICLE_DIRECT_TANGENT_TIMEOUT_MS : VEHICLE_MIDPOINT_SEARCH_TIMEOUT_MS;
    state.segment_target_mm = via_midpoint ? VEHICLE_MIDPOINT_AM_DISTANCE_MM : CourseGeometry_DiagonalMm();
    if (DirectLap()) state.segment_target_mm = VEHICLE_DIRECT_APPROACH_MAX_MM;
    /* Line entry determines the search distance, so no fixed total target. */
    state.target_distance_mm = follows_arcs ? 0.0f : state.segment_target_mm;
    angle = via_midpoint ? CourseGeometry_MidpointAngleCdeg() : CourseGeometry_DiagonalAngleCdeg();
    route_timeout_ms = via_midpoint ? VEHICLE_MIDPOINT_ROUTE_TIMEOUT_MS : VEHICLE_DIAGONAL_ROUTE_TIMEOUT_MS;
    if (continue_to_d) route_timeout_ms = VEHICLE_MIDPOINT_TO_D_TIMEOUT_MS;
    if (complete_lap) route_timeout_ms = VEHICLE_MIDPOINT_LAP_TIMEOUT_MS;
    if (DirectLap()) route_timeout_ms = VEHICLE_DIRECT_LAP_TIMEOUT_MS;
    budget = (uint32_t)VEHICLE_TURN_ARM_MS + (follows_arcs ? 3UL : 2UL) * HandoffMs() +
             2UL * VEHICLE_TURN_TIMEOUT_MS + VEHICLE_DIAGONAL_TIMEOUT_MS;
    if (follows_arcs) budget += search_timeout + VEHICLE_FAST_HANDOFF_MS + VEHICLE_ARC_TIMEOUT_MS;
    if (continue_to_d) budget += 4UL * HandoffMs() + 2UL * VEHICLE_TURN_TIMEOUT_MS +
                                VEHICLE_DIAGONAL_TIMEOUT_MS + search_timeout;
    if (complete_lap) budget += VEHICLE_FAST_HANDOFF_MS + VEHICLE_ARC_TIMEOUT_MS;
    /* Both direct arrivals enter their arcs without alignment or searching. */
    if (DirectLap()) budget -= 4UL * HandoffMs() + 2UL * VEHICLE_TURN_TIMEOUT_MS + 2UL * search_timeout;
    if (DirectLap()) budget += VEHICLE_BOUT_STOP_TIMEOUT_MS; /* B reversal wait upper bound. */
    if (!(state.segment_target_mm > 0.0f && state.segment_target_mm <= 10000.0f) ||
        angle <= 0 || angle >= 9000L || VEHICLE_DIAGONAL_HANDOFF_MS < 10U ||
        VEHICLE_DIAGONAL_HANDOFF_MS > 2000U || route_timeout_ms <= budget ||
        route_timeout_ms > (complete_lap ? 180000UL : 120000UL) ||
        (complete_lap && !continue_to_d) ||
        (continue_to_d && (!follows_arcs ||
                          (via_midpoint && !(VEHICLE_BD_MIDPOINT_DISTANCE_MM > 0.0f && VEHICLE_BD_MIDPOINT_DISTANCE_MM <= 10000.0f)) ||
                          VEHICLE_BD_ENTRY_MASK == 0U || VEHICLE_BD_ENTRY_MASK > 0xFFU)) ||
        (DirectLap() && (VEHICLE_B_HANDOFF_MS < 10U || VEHICLE_B_HANDOFF_MS > 2000U ||
                         VEHICLE_DIRECT_HANDOFF_MS < 10U || VEHICLE_DIRECT_HANDOFF_MS > 2000U ||
                         VEHICLE_DIRECT_BD_ANGLE_CDEG <= 0L || VEHICLE_DIRECT_BD_ANGLE_CDEG >= 9000L ||
                         !(VEHICLE_DIRECT_ENTRY_MIN_MM > 0.0f && VEHICLE_DIRECT_ENTRY_MIN_MM < CourseGeometry_DiagonalMm()) ||
                         !(VEHICLE_DIRECT_APPROACH_MAX_MM >= CourseGeometry_DiagonalMm() && VEHICLE_DIRECT_APPROACH_MAX_MM <= 10000.0f) ||
                         !(VEHICLE_DIRECT_TANGENT_MAX_MM > 0.0f && VEHICLE_DIRECT_TANGENT_MAX_MM <= 1000.0f))) ||
        (follows_arcs && (!(VEHICLE_MIDPOINT_SEARCH_MAX_MM > 0.0f && VEHICLE_MIDPOINT_SEARCH_MAX_MM <= 10000.0f) ||
                         VEHICLE_MIDPOINT_ENTRY_MASK == 0U || VEHICLE_MIDPOINT_ENTRY_MASK > 0xFFU ||
                         VEHICLE_MIDPOINT_LINE_CONFIRM_MS < 10U || VEHICLE_MIDPOINT_LINE_CONFIRM_MS > 200U))) {
        Finish(DIAGONAL_BAD_CONFIG); return 0;
    }
    started_ms = last_process_ms = Timebase_Millis();
    state.stage = DIAGONAL_TURN_OUT;
    state.status = DIAGONAL_RUNNING;
    return StartStage();
}
uint8_t DiagonalControl_StartAC(void) { return Start(0, 0, 0); }
uint8_t DiagonalControl_StartACViaMidpoint(void) { return Start(1, 0, 0); }
uint8_t DiagonalControl_StartToDViaMidpoint(void) { return Start(1, 1, 0); }
uint8_t DiagonalControl_StartLapViaMidpoint(void) { return Start(1, 1, 1); }
uint8_t DiagonalControl_StartLapDirect(void) { return Start(0, 1, 1); }
uint8_t DiagonalControl_StartFourLapsDirect(void)
{
    if (!Start(0, 1, 1)) return 0;
    if (VEHICLE_REPEAT_AC_ANGLE_CDEG <= 0L || VEHICLE_REPEAT_AC_ANGLE_CDEG >= 9000L) {
        Finish(DIAGONAL_BAD_CONFIG); return 0;
    }
    state.target_laps = 4;
    route_timeout_ms = 4UL * VEHICLE_DIRECT_LAP_TIMEOUT_MS; /* Commissioning bound, not contest timing. */
    return 1;
}
void DiagonalControl_Stop(void) { Finish(DIAGONAL_STOPPED); }
void DiagonalControl_Process(void)
{
    uint32_t now;
    uint8_t done;
    if (!DiagonalControl_IsActive()) return;
    now = Timebase_Millis();
    if ((uint32_t)(now - last_process_ms) < 10U) return;
    last_process_ms = now;
    if ((uint32_t)(now - started_ms) >= route_timeout_ms) {
        Finish(DIAGONAL_TIMEOUT); return; /* Never start a child after the deadline. */
    }
    if (StraightStage()) StraightControl_Process();
    else if (ArcStage()) ArcControl_Process();
    else if (TurnStage()) TurnControl_Process();
    else { Finish(DIAGONAL_BAD_CONFIG); return; }
    Snapshot();
    if (DirectApproachStage()) {
        uint8_t to_d = state.stage == DIAGONAL_DRIVE_BM;
        if (state.straight_status == STRAIGHT_DONE || state.straight_status == STRAIGHT_TIMEOUT) {
            Finish(DIAGONAL_LINE_NOT_FOUND); return;
        }
        if (state.straight_status != STRAIGHT_RUNNING || state.segment_distance_mm < VEHICLE_DIRECT_ENTRY_MIN_MM) line_pending = 0;
        else if (LineConfirmed(now, to_d ? VEHICLE_BD_ENTRY_MASK : VEHICLE_MIDPOINT_ENTRY_MASK)) {
            if (to_d) { state.bd_arrival_detected = 1; state.bd_arrival_distance_mm = state.segment_distance_mm; }
            else { state.ac_arrival_detected = 1; state.ac_arrival_distance_mm = state.segment_distance_mm; }
            completed_distance_mm = state.distance_mm;
            StraightControl_Stop();
            ++state.completed_stages;
            if (to_d) {
                state.d_line_detected = 1;
                state.d_line_entry_distance_mm = state.bd_arrival_distance_mm;
                /* 见线立即进弧，不停车、不做原地对正 */
                state.stage = DIAGONAL_FOLLOW_DA;
            } else {
                state.line_detected = 1;
                state.line_entry_distance_mm = state.ac_arrival_distance_mm;
                /* 见线立即进弧，不停车、不做原地对正 */
                state.stage = DIAGONAL_FOLLOW_CB;
            }
            StartStage(); return;
        }
    }
    if (SearchStage()) {
        LineTracking_Observation line;
        uint8_t entry_mask = state.stage == DIAGONAL_APPROACH_D ? VEHICLE_BD_ENTRY_MASK : VEHICLE_MIDPOINT_ENTRY_MASK;
        if (state.straight_status == STRAIGHT_DONE || state.straight_status == STRAIGHT_TIMEOUT) {
            Finish(DIAGONAL_LINE_NOT_FOUND); return;
        }
        if (state.straight_status != STRAIGHT_RUNNING) line_pending = 0;
        else {
            LineTracking_Observe((uint8_t)(state.black_mask & entry_mask), &line);
            if (line.quality != LINE_VALID) line_pending = 0;
            else {
                if (!line_pending) { line_pending = 1; line_since_ms = now; }
                if ((uint32_t)(now - line_since_ms) >= VEHICLE_MIDPOINT_LINE_CONFIRM_MS) {
                    if (state.stage == DIAGONAL_APPROACH_D) {
                        state.d_line_detected = 1;
                        state.d_line_entry_distance_mm = state.segment_distance_mm;
                        ++state.completed_stages;
                        if (state.complete_lap) {
                            completed_distance_mm = state.distance_mm;
                            StraightControl_Stop();
                            state.stage = DIAGONAL_FOLLOW_DA;
                            StartStage(); return;
                        }
                        Finish(DIAGONAL_DONE); return;
                    }
                    state.line_detected = 1;
                    state.line_entry_distance_mm = state.segment_distance_mm;
                    completed_distance_mm = state.distance_mm;
                    StraightControl_Stop();
                    ++state.completed_stages;
                    state.stage = DIAGONAL_FOLLOW_CB;
                    StartStage();
                    return;
                }
            }
        }
    }
    if (StraightStage()) {
        done = state.straight_status == STRAIGHT_DONE;
        if (!done && state.straight_status != STRAIGHT_ARMING && state.straight_status != STRAIGHT_RUNNING) {
            Finish(DIAGONAL_STRAIGHT_FAULT); return;
        }
    } else if (ArcStage()) {
        done = state.arc_status == ARC_DONE;
        if (!done && state.arc_status != ARC_ARMING && state.arc_status != ARC_RUNNING) {
            Finish(DIAGONAL_ARC_FAULT); return;
        }
    } else {
        /* All turns accept residual yaw. Keep the original planned heading
           for subsequent straight correction, not the final stopped yaw. */
        done = state.turn_status == TURN_DONE;
        if (!done && state.turn_status != TURN_ARMING && state.turn_status != TURN_RUNNING &&
            state.turn_status != TURN_SETTLING) { Finish(DIAGONAL_TURN_FAULT); return; }
        if (done && state.stage == DIAGONAL_ALIGN_C) {
            state.face_error_cdeg = state.heading_error_cdeg;
        }
        if (done && state.stage == DIAGONAL_ALIGN_D) state.d_face_error_cdeg = state.heading_error_cdeg;
    }
    if (!done) return;
    ++state.completed_stages;
    if (state.stage == DIAGONAL_FOLLOW_DA) {
        ++state.completed_laps;
        if (DirectLap() && state.completed_laps < state.target_laps) {
            state.diagonal_yaw_cdeg = CourseGeometry_WrapCdeg(state.base_yaw_cdeg - VEHICLE_REPEAT_AC_ANGLE_CDEG);
            completed_distance_mm = state.distance_mm;
            state.line_detected = state.d_line_detected = 0;
            state.ac_arrival_detected = state.bd_arrival_detected = 0;
            state.ac_arrival_distance_mm = state.bd_arrival_distance_mm = 0.0f;
            state.line_entry_distance_mm = state.d_line_entry_distance_mm = 0.0f;
            line_pending = 0;
            state.stage = DIAGONAL_TURN_OUT;
            StartStage();
            return;
        }
    }
    /* 见线直接进弧，不再有原地对正阶段 */
    if (state.stage == DIAGONAL_FOLLOW_DA || (state.stage == DIAGONAL_FOLLOW_CB && !state.continue_to_d) ||
        (state.stage == DIAGONAL_ALIGN_C && !state.via_midpoint && !state.complete_lap)) {
        Finish(DIAGONAL_DONE); return;
    }
    if (StraightStage() || ArcStage()) completed_distance_mm = state.distance_mm;
    if (DirectLap() && state.stage == DIAGONAL_FOLLOW_CB) state.stage = DIAGONAL_TURN_B;
    else ++state.stage;
    StartStage();
}
void DiagonalControl_GetState(DiagonalControl_State *out) { if (out != 0) *out = state; }
