#include "StraightControl.h"
#include "VehicleConfig.h"
#include "CourseGeometry.h"
#include "WheelMetrics.h"
#include "Timebase.h"
#include "JY60.h"
#include "Gray.h"
#include <string.h>

static StraightControl_State state;
static uint32_t armed_ms, started_ms, last_process_ms;
static uint16_t run_timeout_ms, arm_duration_ms;
static uint8_t movement_started, use_fixed_heading;
static float slowdown_target_mm;
static uint8_t stop_on_line, line_pending;
static float line_gate_mm; /* 见线判定生效的最小里程：避免起步瞬间压到起点附近的线就误停 */
static uint32_t line_since_ms;
static float normal_output_scale = 1.0f;
static float fast_output_scale = VEHICLE_FAST_SPEED_SCALE;

static float OutputScale(void) { return state.fast_profile ? fast_output_scale : normal_output_scale; }

static void LimitFastPair(float *left, float *right)
{
    if (*left > VEHICLE_FAST_MAX_TARGET_MM_S && *left >= *right) {
        *right *= VEHICLE_FAST_MAX_TARGET_MM_S / *left; *left = VEHICLE_FAST_MAX_TARGET_MM_S;
    } else if (*right > VEHICLE_FAST_MAX_TARGET_MM_S) {
        *left *= VEHICLE_FAST_MAX_TARGET_MM_S / *right; *right = VEHICLE_FAST_MAX_TARGET_MM_S;
    }
}
static void UpdateElapsed(uint32_t now)
{
    state.total_elapsed_ms = (uint32_t)(now - armed_ms);
    state.elapsed_ms = movement_started ? (uint32_t)(now - started_ms) : 0;
}

static void Finish(StraightControl_Status status)
{
    SpeedControl_State speed;
    if (state.status == STRAIGHT_ARMING || state.status == STRAIGHT_RUNNING)
        UpdateElapsed(Timebase_Millis());
    SpeedControl_GetState(&speed);
    state.speed_status = speed.status; /* Preserve inner-loop cause before stop. */
    SpeedControl_Stop();
    state.status = status;
    state.remaining_ms = 0;
}
static uint8_t ConfigurationValid(float distance_mm, uint32_t timeout_ms)
{
    return distance_mm > 0.0f && arm_duration_ms >= 10U && arm_duration_ms <= 2000U &&
           VEHICLE_STRAIGHT_ARM_MS <= 65535U &&
           timeout_ms >= 10U && timeout_ms <= 65535U &&
           VEHICLE_STRAIGHT_MIN_MM_S > 0.0f &&
           VEHICLE_STRAIGHT_CRUISE_MM_S >= VEHICLE_STRAIGHT_MIN_MM_S &&
           VEHICLE_STRAIGHT_SLOW_ZONE_MM > 0.0f &&
           VEHICLE_STRAIGHT_HEADING_KP >= 0.0f &&
           VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S >= 0.0f &&
           VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S < VEHICLE_STRAIGHT_MIN_MM_S &&
           VEHICLE_STRAIGHT_CRUISE_MM_S + VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S <= VEHICLE_SPEED_MAX_TARGET_MM_S &&
           VEHICLE_STRAIGHT_MAX_ERROR_CDEG > 0 && VEHICLE_STRAIGHT_MAX_ERROR_CDEG < 18000L &&
           (!state.fast_profile || (VEHICLE_FAST_SPEED_SCALE >= 1.0f && VEHICLE_FAST_SPEED_SCALE <= 2.0f &&
            (VEHICLE_STRAIGHT_CRUISE_MM_S + VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S) *
            VEHICLE_FAST_SPEED_SCALE <= VEHICLE_FAST_MAX_TARGET_MM_S));
}
static int32_t HeadingError(int32_t reference, int32_t measured)
{
    int32_t error = reference - measured;
    /* Both inputs are JY60 angles in [-18000, 18000]. Shortest signed error. */
    if (error > 18000L) error -= 36000L;
    if (error < -18000L) error += 36000L;
    return error;
}
static uint8_t HeadingWithinLimit(void)
{
    return state.heading_error_cdeg <= VEHICLE_STRAIGHT_MAX_ERROR_CDEG &&
           state.heading_error_cdeg >= -VEHICLE_STRAIGHT_MAX_ERROR_CDEG;
}
static float HeadingCorrection(void)
{
    float correction = VEHICLE_STRAIGHT_HEADING_KP * (state.heading_error_cdeg / 100.0f);
    if (correction > VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S)
        correction = VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S;
    if (correction < -VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S)
        correction = -VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S;
    /* B advance increases cruise only; keep the tested normal yaw gain/limit. */
    return correction * (state.fast_profile ? fast_output_scale : 1.0f);
}
void StraightControl_Init(void)
{
    memset(&state, 0, sizeof(state));
    armed_ms = started_ms = last_process_ms = 0;
    run_timeout_ms = arm_duration_ms = 0;
    movement_started = use_fixed_heading = 0;
    stop_on_line = line_pending = 0; line_since_ms = 0; line_gate_mm = 0.0f;
    slowdown_target_mm = 0.0f;
    normal_output_scale = 1.0f;
    fast_output_scale = VEHICLE_FAST_SPEED_SCALE;
}
static uint8_t Start(float distance_mm, uint32_t timeout_ms, uint8_t fixed_heading, int32_t heading_cdeg,
                     uint8_t fast_profile, uint16_t preparation_ms)
{
    SpeedControl_Stop();
    memset(&state, 0, sizeof(state));
    movement_started = 0;
    stop_on_line = line_pending = 0; line_since_ms = 0; line_gate_mm = 0.0f;
    use_fixed_heading = fixed_heading;
    state.fast_profile = fast_profile;
    arm_duration_ms = preparation_ms;
    state.target_distance_mm = distance_mm;
    slowdown_target_mm = distance_mm;
    normal_output_scale = 1.0f;
    fast_output_scale = VEHICLE_FAST_SPEED_SCALE;
    if (!ConfigurationValid(distance_mm, timeout_ms) ||
        (fixed_heading && (heading_cdeg < -18000L || heading_cdeg > 18000L))) {
        Finish(STRAIGHT_BAD_CONFIG); return 0;
    }
    if (fixed_heading) {
        state.reference_yaw_cdeg = heading_cdeg;
        state.reference_valid = 1;
    }
    if (!JY60_AngleOnline()) { Finish(STRAIGHT_IMU_OFFLINE); return 0; }
    armed_ms = last_process_ms = Timebase_Millis();
    run_timeout_ms = (uint16_t)timeout_ms;
    state.status = STRAIGHT_ARMING;
    state.remaining_ms = arm_duration_ms;
    return 1;
}
uint8_t StraightControl_StartTest(void)
{
    return Start(VEHICLE_STRAIGHT_DISTANCE_MM, VEHICLE_STRAIGHT_TIMEOUT_MS, 0, 0, 0, VEHICLE_STRAIGHT_ARM_MS);
}
uint8_t StraightControl_StartABTest(void)
{
    return Start(VEHICLE_AB_DISTANCE_MM, VEHICLE_AB_TIMEOUT_MS, 0, 0, 0, VEHICLE_STRAIGHT_ARM_MS);
}
uint8_t StraightControl_StartABWithHeading(int32_t heading_cdeg)
{
    return Start(VEHICLE_AB_DISTANCE_MM, VEHICLE_AB_TIMEOUT_MS, 1, heading_cdeg, 0, VEHICLE_STRAIGHT_ARM_MS);
}
uint8_t StraightControl_StartFastAB(uint16_t preparation_ms)
{
    return Start(VEHICLE_AB_DISTANCE_MM, VEHICLE_AB_TIMEOUT_MS, 0, 0, 1, preparation_ms);
}
uint8_t StraightControl_StartFastABUntilLine(uint16_t preparation_ms)
{
    uint8_t ok = StraightControl_StartFastAB(preparation_ms);
    if (ok) stop_on_line = 1;
    return ok;
}
/* 第2问 CD 段专用：走够 gate_mm 之后才允许“见线停车”。
   C 点（BC 弧终点）附近也有线，若一启动就判见线会立刻停住；
   走够 700mm 说明已远离 C 点，此时见到的线必然是 D 点（DA 弧起点）。 */
uint8_t StraightControl_StartFastABWithHeadingUntilLine(int32_t heading_cdeg, uint16_t preparation_ms,
                                                        float gate_mm)
{
    uint8_t ok = StraightControl_StartFastABWithHeading(heading_cdeg, preparation_ms);
    if (ok) {
        stop_on_line = 1;
        line_gate_mm = (gate_mm > 0.0f && gate_mm < 10000.0f) ? gate_mm : 0.0f;
    }
    return ok;
}
uint8_t StraightControl_StartFastABWithHeading(int32_t heading_cdeg, uint16_t preparation_ms)
{
    return Start(VEHICLE_AB_DISTANCE_MM, VEHICLE_AB_TIMEOUT_MS, 1, heading_cdeg, 1, preparation_ms);
}
uint8_t StraightControl_StartFastDiagonalWithHeading(int32_t heading_cdeg, uint16_t preparation_ms)
{
    float distance = CourseGeometry_DiagonalMm();
    if (!(distance > 0.0f && distance <= 10000.0f)) distance = 0.0f;
    return Start(distance, VEHICLE_DIAGONAL_TIMEOUT_MS, 1, heading_cdeg, 1, preparation_ms);
}
uint8_t StraightControl_StartDirectApproachWithHeading(int32_t heading_cdeg, uint16_t preparation_ms)
{
    float nominal = CourseGeometry_DiagonalMm(), limit = VEHICLE_DIRECT_APPROACH_MAX_MM;
    uint8_t ok;
    if (!(nominal > VEHICLE_STRAIGHT_SLOW_ZONE_MM && limit >= nominal && limit <= 10000.0f) ||
        !(VEHICLE_DIRECT_SPEED_SCALE >= 1.0f && VEHICLE_DIRECT_SPEED_SCALE <= 3.0f)) limit = 0.0f;
    ok = Start(limit, VEHICLE_DIAGONAL_TIMEOUT_MS, 1, heading_cdeg, 1, preparation_ms);
    if (ok) { slowdown_target_mm = nominal; fast_output_scale = VEHICLE_DIRECT_SPEED_SCALE; }
    return ok;
}
uint8_t StraightControl_StartDirectTangentSearchWithHeading(int32_t heading_cdeg, uint16_t preparation_ms)
{
    float limit = VEHICLE_DIRECT_TANGENT_MAX_MM;
    if (!(limit > 0.0f && limit <= 1000.0f)) limit = 0.0f;
    return Start(limit, VEHICLE_DIRECT_TANGENT_TIMEOUT_MS, 1, heading_cdeg, 0, preparation_ms);
}
uint8_t StraightControl_StartBAdvanceWithHeading(int32_t heading_cdeg, uint16_t preparation_ms)
{
    float distance = VEHICLE_B_ADVANCE_DISTANCE_MM;
    uint8_t ok;
    if (!(distance > 0.0f && distance <= 300.0f) ||
        !(VEHICLE_B_ADVANCE_SPEED_SCALE >= 1.0f &&
          VEHICLE_STRAIGHT_CRUISE_MM_S * VEHICLE_B_ADVANCE_SPEED_SCALE +
          VEHICLE_STRAIGHT_CORRECTION_LIMIT_MM_S <= VEHICLE_SPEED_MAX_TARGET_MM_S)) distance = 0.0f;
    ok = Start(distance, VEHICLE_B_ADVANCE_TIMEOUT_MS, 1, heading_cdeg, 0, preparation_ms);
    if (ok) normal_output_scale = VEHICLE_B_ADVANCE_SPEED_SCALE;
    return ok;
}
void StraightControl_Stop(void) { Finish(STRAIGHT_STOPPED); }
uint8_t StraightControl_StartMidpointLegWithHeading(uint8_t approach_c, int32_t heading_cdeg,
                                                 uint16_t preparation_ms)
{
    float distance = approach_c ? CourseGeometry_MidpointApproachMm() : VEHICLE_MIDPOINT_AM_DISTANCE_MM;
    if (approach_c > 1U || !(distance > 0.0f && distance <= 10000.0f)) distance = 0.0f;
    return Start(distance, approach_c ? VEHICLE_MIDPOINT_APPROACH_TIMEOUT_MS : VEHICLE_DIAGONAL_TIMEOUT_MS,
                 1, heading_cdeg, approach_c ? 0U : 1U, preparation_ms);
}
uint8_t StraightControl_StartLineSearchWithHeading(int32_t heading_cdeg, uint16_t preparation_ms)
{
    float limit = VEHICLE_MIDPOINT_SEARCH_MAX_MM;
    if (!(limit > 0.0f && limit <= 10000.0f)) limit = 0.0f;
    return Start(limit, VEHICLE_MIDPOINT_SEARCH_TIMEOUT_MS, 1, heading_cdeg, 0, preparation_ms);
}
uint8_t StraightControl_StartBMidpointLegWithHeading(int32_t heading_cdeg, uint16_t preparation_ms)
{
    float distance = VEHICLE_BD_MIDPOINT_DISTANCE_MM;
    if (!(distance > 0.0f && distance <= 10000.0f)) distance = 0.0f;
    return Start(distance, VEHICLE_DIAGONAL_TIMEOUT_MS, 1, heading_cdeg, 1, preparation_ms);
}
void StraightControl_Process(void)
{
    uint32_t now, elapsed;
    JY60_Data imu;
    Encoder_Data encoder;
    WheelMetrics_Data metric;
    SpeedControl_State speed;
    uint8_t started;
    float remaining, base, correction, left, right;
    if (state.status != STRAIGHT_ARMING && state.status != STRAIGHT_RUNNING) return;
    now = Timebase_Millis();
    if ((uint32_t)(now - last_process_ms) < 10U) return;
    last_process_ms = now;
    UpdateElapsed(now);
    if (!JY60_AngleOnline()) { Finish(STRAIGHT_IMU_OFFLINE); return; }
    JY60_GetData(&imu);

    if (state.status == STRAIGHT_ARMING) {
        if (use_fixed_heading)
            state.heading_error_cdeg = HeadingError(state.reference_yaw_cdeg,
                                                  JY60_AngleCentiDegrees(imu.angle_raw[2]));
        elapsed = (uint32_t)(now - armed_ms);
        if (elapsed < arm_duration_ms) {
            state.remaining_ms = (uint16_t)(arm_duration_ms - elapsed);
            return;
        }
        /* Standalone/AB: capture at departure, not while pressing the button.
           Route CD: retain AB's opposite heading through preparation/launch. */
        if (!use_fixed_heading) {
            state.reference_yaw_cdeg = JY60_AngleCentiDegrees(imu.angle_raw[2]);
            state.reference_valid = 1;
        }
        state.heading_error_cdeg = HeadingError(state.reference_yaw_cdeg,
                                               JY60_AngleCentiDegrees(imu.angle_raw[2]));
        if (!HeadingWithinLimit()) { Finish(STRAIGHT_HEADING_ERROR); return; }
        Encoder_Reset();
        state.distance_mm = 0.0f;
        started_ms = now;
        base = VEHICLE_STRAIGHT_CRUISE_MM_S * OutputScale();
        correction = HeadingCorrection();
        left = base - correction; right = base + correction;
        if (state.fast_profile) LimitFastPair(&left, &right);
        started = state.fast_profile ? SpeedControl_StartForwardFast(left, right, run_timeout_ms) :
                                       SpeedControl_StartForward(left, right, run_timeout_ms);
        if (!started) {
            Finish(STRAIGHT_SPEED_FAULT);
            return;
        }
        state.status = STRAIGHT_RUNNING;
        movement_started = 1;
        state.remaining_ms = run_timeout_ms;
        return;
    }

    Encoder_GetData(&encoder);
    if (!WheelMetrics_Convert(&encoder, &metric)) { Finish(STRAIGHT_BAD_CONFIG); return; }
    state.distance_mm = (metric.left_mm + metric.right_mm) * 0.5f;
    state.heading_error_cdeg = HeadingError(state.reference_yaw_cdeg,
                                          JY60_AngleCentiDegrees(imu.angle_raw[2]));
    SpeedControl_GetState(&speed);
    state.speed_status = speed.status;
    state.remaining_ms = speed.remaining_ms;
    if (speed.status != SPEED_RUNNING) {
        Finish(speed.status == SPEED_DONE ? STRAIGHT_TIMEOUT : STRAIGHT_SPEED_FAULT);
        return;
    }
    if ((uint32_t)(now - started_ms) >= run_timeout_ms) {
        Finish(STRAIGHT_TIMEOUT);
        return;
    }
    if (!HeadingWithinLimit()) {
        Finish(STRAIGHT_HEADING_ERROR);
        return;
    }
    remaining = state.target_distance_mm - state.distance_mm;
    if (remaining <= 0.0f) { Finish(STRAIGHT_DONE); return; }
    /* Fault checks above take priority; only Task 1 opts into this gate. */
    if (stop_on_line && state.distance_mm >= line_gate_mm && Gray_ReadBlack() != 0U) {
        if (!line_pending) { line_pending = 1; line_since_ms = now; }
        if ((uint32_t)(now - line_since_ms) >= 30U) { Finish(STRAIGHT_DONE); return; }
    } else line_pending = 0;
    remaining = slowdown_target_mm - state.distance_mm;
    if (remaining < 0.0f) remaining = 0.0f;
    base = VEHICLE_STRAIGHT_CRUISE_MM_S;
    if (remaining < VEHICLE_STRAIGHT_SLOW_ZONE_MM)
        base = VEHICLE_STRAIGHT_MIN_MM_S +
               (VEHICLE_STRAIGHT_CRUISE_MM_S - VEHICLE_STRAIGHT_MIN_MM_S) *
               remaining / VEHICLE_STRAIGHT_SLOW_ZONE_MM;
    base *= OutputScale();
    correction = HeadingCorrection();
    /* User verified Y increases turning left. A positive heading error requires
       a left turn: right wheel faster, left wheel slower. Inner PI keeps the
       previously verified physical wheel mapping and forward polarity. */
    left = base - correction; right = base + correction;
    if (state.fast_profile) LimitFastPair(&left, &right);
    if (!SpeedControl_SetTargets(left, right)) {
        SpeedControl_GetState(&speed);
        Finish(speed.status == SPEED_DONE ? STRAIGHT_TIMEOUT : STRAIGHT_SPEED_FAULT);
    }
}
void StraightControl_GetState(StraightControl_State *out)
{
    if (out != 0) *out = state;
}
