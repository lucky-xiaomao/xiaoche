#include "TurnControl.h"
#include "CourseGeometry.h"
#include "VehicleConfig.h"
#include "WheelMetrics.h"
#include "Timebase.h"
#include "JY60.h"
#include <string.h>

static TurnControl_State state;
static uint32_t armed_ms, started_ms, last_process_ms, last_angle_ms, settled_ms, settle_angle_ms;
static int32_t previous_yaw, requested_angle;
static uint16_t preparation_ms;
static uint8_t relative_target, launched, require_stop;
static uint32_t quiet_since_ms;
static int32_t brake_left_total, brake_right_total;
static float expected_travel_mm;
static float profile_max_wheel_mm_s, profile_min_wheel_mm_s, profile_kp;
static float AbsFloat(float value) { return value < 0.0f ? -value : value; }
static int32_t AbsAngle(int32_t value) { return value < 0 ? -value : value; }
uint8_t TurnControl_IsActive(void)
{
    return state.status == TURN_ARMING || state.status == TURN_RUNNING || state.status == TURN_SETTLING;
}
static void Finish(TurnControl_Status result)
{
    SpeedControl_State speed;
    if (TurnControl_IsActive()) state.elapsed_ms = launched ? (uint32_t)(Timebase_Millis() - started_ms) : 0U;
    if (state.status != TURN_SETTLING) {
        SpeedControl_GetState(&speed);
        state.speed_status = speed.status;
    }
    SpeedControl_Stop();
    state.status = result;
    state.remaining_ms = 0;
}
static uint8_t ConfigValid(void)
{
    return VEHICLE_AB_DISTANCE_MM > 0.0f && VEHICLE_AB_DISTANCE_MM <= 10000.0f &&
           VEHICLE_ARC_RADIUS_MM > 0.0f && VEHICLE_ARC_RADIUS_MM <= 10000.0f &&
           VEHICLE_TRACK_WIDTH_MM > 0.0f && VEHICLE_TRACK_WIDTH_MM <= 1000.0f &&
           preparation_ms >= 10U && preparation_ms <= 2000U &&
           VEHICLE_TURN_ARM_MS <= 65535U && VEHICLE_TURN_TIMEOUT_MS >= 1000U && VEHICLE_TURN_TIMEOUT_MS <= 65535U &&
           profile_min_wheel_mm_s > 0.0f && profile_min_wheel_mm_s <= profile_max_wheel_mm_s &&
           profile_max_wheel_mm_s <= VEHICLE_TURN_MAX_WHEEL_MM_S &&
           VEHICLE_TURN_MAX_WHEEL_MM_S <= VEHICLE_SPEED_MAX_TARGET_MM_S && profile_kp > 0.0f &&
           VEHICLE_TURN_STOP_ERROR_CDEG > 0 && VEHICLE_TURN_STOP_ERROR_CDEG <= 200L &&
           VEHICLE_TURN_SETTLE_MS >= 100U && VEHICLE_TURN_SETTLE_MS < VEHICLE_TURN_TIMEOUT_MS &&
           VEHICLE_TURN_MAX_YAW_STEP_CDEG > 0 && VEHICLE_TURN_MAX_YAW_STEP_CDEG < 18000L &&
           VEHICLE_TURN_WRONG_WAY_CDEG > 0 && VEHICLE_TURN_WRONG_WAY_CDEG < 9000L &&
           VEHICLE_TURN_MAX_CENTER_DRIFT_MM > 0.0f && VEHICLE_TURN_TRAVEL_RATIO_MAX > 1.0f &&
           VEHICLE_TURN_TRAVEL_MARGIN_MM > 0.0f &&
           VEHICLE_TURN_MIN_TRAVEL_RATIO > 0.0f && VEHICLE_TURN_MIN_TRAVEL_RATIO < 1.0f;
}
static float WheelSpeed(void)
{
    float speed = profile_kp * (AbsAngle(state.error_cdeg) / 100.0f);
    if (speed > profile_max_wheel_mm_s) speed = profile_max_wheel_mm_s;
    if (speed < profile_min_wheel_mm_s) speed = profile_min_wheel_mm_s;
    return speed;
}
static void BeginSettling(uint32_t now, uint32_t frame_ms)
{
    SpeedControl_State speed;
    SpeedControl_GetState(&speed);
    state.speed_status = speed.status;
    SpeedControl_Stop();
    settled_ms = now;
    settle_angle_ms = frame_ms;
    state.status = TURN_SETTLING;
}
void TurnControl_Init(void)
{
    memset(&state, 0, sizeof(state));
    armed_ms = started_ms = last_process_ms = last_angle_ms = settled_ms = settle_angle_ms = 0;
    previous_yaw = requested_angle = 0;
    preparation_ms = 0;
    relative_target = launched = require_stop = 0;
    quiet_since_ms = 0;
    brake_left_total = brake_right_total = 0;
    expected_travel_mm = 0.0f;
    profile_max_wheel_mm_s = VEHICLE_TURN_MAX_WHEEL_MM_S;
    profile_min_wheel_mm_s = VEHICLE_TURN_MIN_WHEEL_MM_S;
    profile_kp = VEHICLE_TURN_KP;
}
static uint8_t Start(uint8_t relative, int32_t angle, uint16_t wait_ms, uint8_t precise)
{
    SpeedControl_Stop();
    TurnControl_Init();
    if (precise) {
        profile_max_wheel_mm_s = VEHICLE_MIDPOINT_FACE_MAX_WHEEL_MM_S;
        profile_min_wheel_mm_s = VEHICLE_MIDPOINT_FACE_MIN_WHEEL_MM_S;
        profile_kp = VEHICLE_MIDPOINT_FACE_KP;
    }
    preparation_ms = wait_ms;
    relative_target = relative;
    requested_angle = angle;
    if (!ConfigValid() || angle < -18000L || angle > 18000L || (relative && angle == 0)) {
        Finish(TURN_BAD_CONFIG); return 0;
    }
    if (!JY60_AngleOnline()) { Finish(TURN_IMU_OFFLINE); return 0; }
    if (relative) {
        state.commanded_cdeg = state.error_cdeg = angle;
        state.direction = angle < 0 ? TURN_RIGHT : TURN_LEFT;
    } else state.target_yaw_cdeg = angle;
    armed_ms = last_process_ms = Timebase_Millis();
    state.status = TURN_ARMING;
    state.remaining_ms = preparation_ms;
    return 1;
}
uint8_t TurnControl_StartTest(int8_t direction)
{
    int32_t angle = (direction == TURN_LEFT || direction == TURN_RIGHT) ?
                    direction * CourseGeometry_DiagonalAngleCdeg() : 0;
    return Start(1, angle, VEHICLE_TURN_ARM_MS, 0);
}
uint8_t TurnControl_StartToHeading(int32_t target_cdeg, uint16_t wait_ms)
{
    return Start(0, target_cdeg, wait_ms, 0);
}
uint8_t TurnControl_StartToHeadingAfterStop(int32_t target_cdeg, uint16_t wait_ms)
{
    Encoder_Data encoder;
    if (!Start(0, target_cdeg, wait_ms, 0)) return 0;
    if (VEHICLE_BOUT_STOP_STABLE_MS < 20U ||
        VEHICLE_BOUT_STOP_STABLE_MS >= VEHICLE_BOUT_STOP_TIMEOUT_MS ||
        VEHICLE_BOUT_STOP_TIMEOUT_MS > 2000U || wait_ms >= VEHICLE_BOUT_STOP_TIMEOUT_MS) {
        Finish(TURN_BAD_CONFIG); return 0;
    }
    /* Start has already applied the motor brake. Do not reset the encoders
       until rolling has stopped; otherwise the last coasting sample is lost. */
    Encoder_GetData(&encoder);
    brake_left_total = encoder.left_total;
    brake_right_total = encoder.right_total;
    quiet_since_ms = armed_ms;
    require_stop = 1;
    return 1;
}
uint8_t TurnControl_StartToHeadingPrecise(int32_t target_cdeg, uint16_t wait_ms)
{
    return Start(0, target_cdeg, wait_ms, 1);
}
void TurnControl_Stop(void) { Finish(TURN_STOPPED); }
uint8_t TurnControl_StartRelative(int32_t angle_cdeg, uint16_t wait_ms)
{
    return Start(1, angle_cdeg, wait_ms, 0);
}
void TurnControl_Process(void)
{
    uint32_t now, dt_ms;
    int32_t yaw, delta;
    JY60_Data imu;
    Encoder_Data encoder;
    WheelMetrics_Data metric;
    SpeedControl_State speed;
    if (!TurnControl_IsActive()) return;
    now = Timebase_Millis();
    dt_ms = (uint32_t)(now - last_process_ms);
    if (dt_ms < 10U) return;
    last_process_ms = now;
    if (!JY60_AngleOnline()) { Finish(TURN_IMU_OFFLINE); return; }
    JY60_GetData(&imu);
    yaw = JY60_AngleCentiDegrees(imu.angle_raw[2]);
    if (state.status == TURN_ARMING) {
        if (require_stop) {
            uint32_t waiting = (uint32_t)(now - armed_ms);
            /* Count changes on either wheel restart the stillness window.
               A missed processing interval cannot count as observed quiet. */
            Encoder_GetData(&encoder);
            if (encoder.left_total != brake_left_total || encoder.right_total != brake_right_total || dt_ms > 20U)
                quiet_since_ms = now;
            brake_left_total = encoder.left_total;
            brake_right_total = encoder.right_total;
            if (waiting >= VEHICLE_BOUT_STOP_TIMEOUT_MS) { Finish(TURN_TIMEOUT); return; }
            if ((uint32_t)(now - quiet_since_ms) < VEHICLE_BOUT_STOP_STABLE_MS) {
                state.remaining_ms = (uint16_t)(VEHICLE_BOUT_STOP_TIMEOUT_MS - waiting);
                return;
            }
        }
        if ((uint32_t)(now - armed_ms) < preparation_ms) {
            state.remaining_ms = (uint16_t)(preparation_ms - (uint32_t)(now - armed_ms));
            return;
        }
        /* Test reference is captured at actual launch, not button time. */
        state.start_yaw_cdeg = yaw;
        state.target_yaw_cdeg = relative_target ? CourseGeometry_WrapCdeg(yaw + requested_angle) : requested_angle;
        state.commanded_cdeg = state.error_cdeg = CourseGeometry_WrapCdeg(state.target_yaw_cdeg - yaw);
        state.reference_valid = 1;
        state.direction = state.commanded_cdeg < 0 ? TURN_RIGHT : TURN_LEFT;
        previous_yaw = yaw;
        last_angle_ms = imu.angle_ms;
        expected_travel_mm = AbsAngle(state.commanded_cdeg) *
                             (3.14159265358979323846f * VEHICLE_TRACK_WIDTH_MM / 36000.0f);
        Encoder_Reset();
        started_ms = now;
        launched = 1;
        state.remaining_ms = VEHICLE_TURN_TIMEOUT_MS;
        if (AbsAngle(state.error_cdeg) <= VEHICLE_TURN_STOP_ERROR_CDEG) {
            BeginSettling(now, imu.angle_ms); return;
        }
        if (!SpeedControl_StartInPlace(state.direction, WheelSpeed(), VEHICLE_TURN_TIMEOUT_MS)) {
            Finish(TURN_SPEED_FAULT); return;
        }
        state.status = TURN_RUNNING;
        state.speed_status = SPEED_RUNNING;
        return;
    }
    state.elapsed_ms = (uint32_t)(now - started_ms);
    if (state.elapsed_ms >= VEHICLE_TURN_TIMEOUT_MS || dt_ms > 100U) { Finish(TURN_TIMEOUT); return; }
    state.remaining_ms = (uint16_t)(VEHICLE_TURN_TIMEOUT_MS - state.elapsed_ms);
    if (imu.angle_ms != last_angle_ms) {
        delta = CourseGeometry_WrapCdeg(yaw - previous_yaw);
        if (AbsAngle(delta) > VEHICLE_TURN_MAX_YAW_STEP_CDEG) { Finish(TURN_YAW_JUMP); return; }
        state.turned_cdeg += delta;
        previous_yaw = yaw;
        last_angle_ms = imu.angle_ms;
    }
    state.error_cdeg = CourseGeometry_WrapCdeg(state.target_yaw_cdeg - yaw);
    if (state.direction * state.turned_cdeg < -VEHICLE_TURN_WRONG_WAY_CDEG) { Finish(TURN_WRONG_WAY); return; }
    Encoder_GetData(&encoder);
    if (!WheelMetrics_Convert(&encoder, &metric)) { Finish(TURN_BAD_CONFIG); return; }
    state.center_drift_mm = (metric.left_mm + metric.right_mm) * 0.5f;
    state.wheel_travel_mm = (AbsFloat(metric.left_mm) + AbsFloat(metric.right_mm)) * 0.5f;
    if (AbsFloat(state.center_drift_mm) > VEHICLE_TURN_MAX_CENTER_DRIFT_MM ||
        state.wheel_travel_mm > expected_travel_mm * VEHICLE_TURN_TRAVEL_RATIO_MAX + VEHICLE_TURN_TRAVEL_MARGIN_MM) {
        Finish(TURN_GEOMETRY_ERROR); return;
    }
    if (state.status == TURN_SETTLING) {
        /* Require a post-braking angle frame and encoder agreement. Final
           yaw error remains recorded, but never aborts a completed turn. */
        if ((uint32_t)(now - settled_ms) < VEHICLE_TURN_SETTLE_MS || imu.angle_ms == settle_angle_ms) return;
        if (AbsAngle(state.commanded_cdeg) >= 1000L &&
            state.wheel_travel_mm < expected_travel_mm * VEHICLE_TURN_MIN_TRAVEL_RATIO) {
            Finish(TURN_GEOMETRY_ERROR); return;
        }
        Finish(TURN_DONE); return;
    }
    SpeedControl_GetState(&speed);
    state.speed_status = speed.status;
    if (speed.status != SPEED_RUNNING) {
        Finish(speed.status == SPEED_DONE ? TURN_TIMEOUT : TURN_SPEED_FAULT); return;
    }
    if (AbsAngle(state.error_cdeg) <= VEHICLE_TURN_STOP_ERROR_CDEG || state.direction * state.error_cdeg <= 0) {
        BeginSettling(now, imu.angle_ms); return;
    }
    if (!SpeedControl_SetTurnSpeed(WheelSpeed())) {
        SpeedControl_GetState(&speed);
        Finish(speed.status == SPEED_DONE ? TURN_TIMEOUT : TURN_SPEED_FAULT);
    }
}
void TurnControl_GetState(TurnControl_State *out) { if (out != 0) *out = state; }
