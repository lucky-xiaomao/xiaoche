#include "ArcControl.h"
#include "VehicleConfig.h"
#include "WheelMetrics.h"
#include "Gray.h"
#include "Timebase.h"
#include "JY60.h"
#include <string.h>

static ArcControl_State state;
static LineTracking_Filter filter;
static uint32_t armed_ms, started_ms, last_process_ms, last_angle_ms, bad_since_ms;
static int32_t previous_yaw_cdeg;
static float bad_since_distance;
static uint8_t movement_started, bad_active;
static uint16_t arm_duration_ms;
static uint8_t entry_mask;
static uint8_t white_pending;
static uint32_t white_since_ms;
/* 丢线记忆：最后一次“有效压线”时的横向位置（±200）。
   5 路阵列窄，短暂全白很常见；用这个值在宽限期内继续朝原偏差方向找线，
   而不是立刻停车。只有连续超时才判 LOST。 */
static int16_t last_position_centi;
static uint8_t fixed_tangent;
static int32_t tangent_cdeg, initial_progress_cdeg;

static int32_t WrapAngle(int32_t angle)
{
    while (angle > 18000L) angle -= 36000L;
    while (angle < -18000L) angle += 36000L;
    return angle;
}

static void LimitFastPair(float *left, float *right)
{
    if (*left > VEHICLE_FAST_MAX_TARGET_MM_S && *left >= *right) {
        *right *= VEHICLE_FAST_MAX_TARGET_MM_S / *left; *left = VEHICLE_FAST_MAX_TARGET_MM_S;
    } else if (*right > VEHICLE_FAST_MAX_TARGET_MM_S) {
        *left *= VEHICLE_FAST_MAX_TARGET_MM_S / *right; *right = VEHICLE_FAST_MAX_TARGET_MM_S;
    }
}
/* 5 路灰度阵列比 8 路窄（约 60~70mm vs 80mm+），在 R400 弯上同样速度会滞后：
   200mm/s 需要约 28.6°/s 的转向角速度，慢半拍横向就偏出阵列 → LOST。
   因此所有半圆统一用 VEHICLE_ARC_SPEED_SCALE(1.5 → 150mm/s)，
   直行仍走 FAST 2.0，互不影响。 */
static float OutputScale(void) { return state.fast_profile ? VEHICLE_ARC_SPEED_SCALE : 1.0f; }

float ArcControl_PathLengthMm(void) { return 3.14159265358979323846f * VEHICLE_ARC_RADIUS_MM; }
static uint8_t ConfigurationValid(void)
{
    return LineTracking_ConfigValid() && arm_duration_ms >= 10U && arm_duration_ms <= 2000U &&
           VEHICLE_ARC_RADIUS_MM > VEHICLE_TRACK_WIDTH_MM * 0.5f && VEHICLE_ARC_RADIUS_MM <= 10000.0f &&
           VEHICLE_TRACK_WIDTH_MM > 0.0f &&
           VEHICLE_ARC_ARM_MS <= 65535U &&
           VEHICLE_ARC_TIMEOUT_MS >= 10U && VEHICLE_ARC_TIMEOUT_MS <= 65535U &&
           VEHICLE_ARC_MIN_MM_S >= VEHICLE_LINE_MIN_WHEEL_MM_S &&
           VEHICLE_ARC_CRUISE_MM_S >= VEHICLE_ARC_MIN_MM_S &&
           VEHICLE_ARC_CRUISE_MM_S + VEHICLE_LINE_CORRECTION_LIMIT_MM_S <= VEHICLE_SPEED_MAX_TARGET_MM_S &&
           VEHICLE_ARC_SLOW_ZONE_MM > 0.0f && VEHICLE_ARC_SLOW_ZONE_MM < ArcControl_PathLengthMm() &&
           VEHICLE_ARC_MIN_DISTANCE_RATIO > 0.5f && VEHICLE_ARC_MIN_DISTANCE_RATIO < 1.0f &&
           VEHICLE_ARC_MAX_DISTANCE_RATIO > 1.0f && VEHICLE_ARC_MAX_DISTANCE_RATIO < VEHICLE_ARC_ABORT_DISTANCE_RATIO &&
           VEHICLE_ARC_ABORT_DISTANCE_RATIO < 2.0f &&
           VEHICLE_ARC_WRONG_WAY_CDEG > 0 && VEHICLE_ARC_WRONG_WAY_CDEG < 9000L &&
           VEHICLE_ARC_MAX_YAW_STEP_CDEG > 0 && VEHICLE_ARC_MAX_YAW_STEP_CDEG < 18000L &&
           VEHICLE_ARC_TAIL_START_CDEG > 9000L && VEHICLE_ARC_TAIL_START_CDEG < 18000L &&
           VEHICLE_ARC_TAIL_MAX_MM > 0.0f && VEHICLE_ARC_TAIL_MAX_MM <= ArcControl_PathLengthMm() * 0.2f &&
           VEHICLE_ARC_TAIL_MAX_MS > 0U && VEHICLE_ARC_TAIL_MAX_MS < VEHICLE_ARC_TIMEOUT_MS &&
           VEHICLE_LINE_BAD_GRACE_MS > 0U && VEHICLE_LINE_BAD_GRACE_MS <= 500U &&
           (!state.white_end_mode || (VEHICLE_ARC_WHITE_END_MIN_CDEG > 9000L &&
            VEHICLE_ARC_WHITE_END_MIN_CDEG < 18000L &&
            VEHICLE_ARC_WHITE_END_MIN_DISTANCE_RATIO > 0.5f && VEHICLE_ARC_WHITE_END_MIN_DISTANCE_RATIO < 1.0f &&
            VEHICLE_ARC_WHITE_END_CONFIRM_MS >= 10U && VEHICLE_ARC_WHITE_END_CONFIRM_MS <= VEHICLE_LINE_BAD_GRACE_MS)) &&
           (!state.fast_profile || (VEHICLE_FAST_SPEED_SCALE >= 1.0f && VEHICLE_FAST_SPEED_SCALE <= 2.0f &&
            VEHICLE_SPEED_MAX_TARGET_MM_S * VEHICLE_FAST_SPEED_SCALE <= VEHICLE_FAST_MAX_TARGET_MM_S));
}
static void Finish(ArcControl_Status status)
{
    SpeedControl_State speed;
    if (state.status == ARC_ARMING || state.status == ARC_RUNNING)
        state.elapsed_ms = movement_started ? (uint32_t)(Timebase_Millis() - started_ms) : 0U;
    SpeedControl_GetState(&speed);
    state.speed_status = speed.status;
    SpeedControl_Stop();
    state.status = status;
    state.remaining_ms = 0;
    /* Keep the last mask, distance, progress and tail flag for diagnosis. */
}
static float CurvatureBias(float base)
{
    /* Y+ is left. For a right turn the left wheel is the outer wheel. */
    return -(float)state.direction * base * VEHICLE_TRACK_WIDTH_MM / (2.0f * VEHICLE_ARC_RADIUS_MM);
}
static uint8_t SetTargets(float left, float right)
{
    SpeedControl_State speed;
    if (SpeedControl_SetTargets(left, right)) return 1;
    SpeedControl_GetState(&speed);
    Finish(speed.status == SPEED_DONE ? ARC_TIMEOUT : ARC_SPEED_FAULT);
    return 0;
}
void ArcControl_Init(void)
{
    memset(&state, 0, sizeof(state));
    LineTracking_Reset(&filter);
    armed_ms = started_ms = last_process_ms = last_angle_ms = bad_since_ms = 0;
    previous_yaw_cdeg = 0;
    bad_since_distance = 0.0f;
    last_position_centi = 0;
    movement_started = bad_active = 0;
    arm_duration_ms = 0;
    entry_mask = 0xFFU;
    white_pending = 0;
    white_since_ms = 0;
    fixed_tangent = 0;
    tangent_cdeg = initial_progress_cdeg = 0;
}
static uint8_t Start(int8_t direction, uint8_t fast_profile, uint16_t preparation_ms, uint8_t selected_mask,
                     uint8_t white_end_mode)
{
    SpeedControl_Stop();
    ArcControl_Init();
    state.direction = direction;
    state.fast_profile = fast_profile;
    state.white_end_mode = white_end_mode;
    arm_duration_ms = preparation_ms;
    entry_mask = selected_mask;
    if ((direction != ARC_TURN_LEFT && direction != ARC_TURN_RIGHT) || entry_mask == 0U || !ConfigurationValid()) {
        Finish(ARC_BAD_CONFIG); return 0;
    }
    LineTracking_Observe((uint8_t)(Gray_ReadBlack() & entry_mask), &state.line);
    if (state.line.quality != LINE_VALID) {
        Finish(state.line.quality == LINE_EMPTY ? ARC_LINE_LOST : ARC_LINE_AMBIGUOUS); return 0;
    }
    if (!JY60_AngleOnline()) { Finish(ARC_IMU_OFFLINE); return 0; }
    armed_ms = last_process_ms = Timebase_Millis();
    state.status = ARC_ARMING;
    state.remaining_ms = arm_duration_ms;
    return 1;
}
uint8_t ArcControl_StartTest(int8_t direction) { return Start(direction, 0, VEHICLE_ARC_ARM_MS, 0xFFU, 0); }
uint8_t ArcControl_StartFast(int8_t direction, uint16_t preparation_ms) { return Start(direction, 1, preparation_ms, 0xFFU, 0); }
uint8_t ArcControl_StartFastWithEntryMask(int8_t direction, uint16_t preparation_ms, uint8_t selected_mask)
{ return Start(direction, 1, preparation_ms, selected_mask, 0); }
uint8_t ArcControl_StartFastToWhite(int8_t direction, uint16_t preparation_ms, uint8_t selected_mask)
{ return Start(direction, 1, preparation_ms, selected_mask, 1); }
uint8_t ArcControl_StartFastToWhiteWithTangent(int8_t direction, uint16_t preparation_ms,
                                             uint8_t selected_mask, int32_t heading_cdeg)
{
    uint8_t ok;
    if (heading_cdeg < -18000L || heading_cdeg > 18000L ||
        !(VEHICLE_DIRECT_SPEED_SCALE >= 1.0f && VEHICLE_DIRECT_SPEED_SCALE <= 3.0f)) {
        SpeedControl_Stop(); ArcControl_Init(); Finish(ARC_BAD_CONFIG); return 0;
    }
    ok = Start(direction, 1, preparation_ms, selected_mask, 1);
    if (ok) { fixed_tangent = 1; tangent_cdeg = heading_cdeg; }
    return ok;
}
void ArcControl_Stop(void) { Finish(ARC_STOPPED); }
void ArcControl_Process(void)
{
    uint32_t now, dt_ms;
    int32_t yaw, delta;
    float path, base, left, right, remaining;
    JY60_Data imu;
    Encoder_Data encoder;
    WheelMetrics_Data metric;
    SpeedControl_State speed;
    uint8_t started;
    if (state.status != ARC_ARMING && state.status != ARC_RUNNING) return;
    now = Timebase_Millis();
    dt_ms = (uint32_t)(now - last_process_ms);
    if (dt_ms < 10U) return;
    last_process_ms = now;
    state.elapsed_ms = movement_started ? (uint32_t)(now - started_ms) : 0U;
    LineTracking_Observe((uint8_t)(Gray_ReadBlack() & (state.status == ARC_ARMING ? entry_mask : 0xFFU)), &state.line);
    if (!JY60_AngleOnline()) { Finish(ARC_IMU_OFFLINE); return; }
    JY60_GetData(&imu);
    yaw = JY60_AngleCentiDegrees(imu.angle_raw[2]);

    if (state.status == ARC_ARMING) {
        /* 入弯瞬间最容易短暂全白：车头还是直的，弧线是斜着穿过 5 路阵列的，
           而且车轱辘刚停稳时车身还有轻微回弹。原来这里一丢线就直接 LOST，
           根本没机会执行“记忆找线”，表现就是“刚进弧就停”。
           现在：准备期照等，只记录最后有效位置，起步时用曲率前馈自己拐进去。 */
        if (state.line.quality == LINE_VALID) {
            last_position_centi = state.line.position_centi;
            bad_active = 0;
        }
        if ((uint32_t)(now - armed_ms) < arm_duration_ms) {
            state.remaining_ms = (uint16_t)(arm_duration_ms - (uint32_t)(now - armed_ms));
            return;
        }
        /* A diagonal entry starts before the nominal tangent (about -39 deg).
           Geometry/white-end gates use course progress; wrong-way protection
           still measures actual movement from this launch heading. */
        initial_progress_cdeg = fixed_tangent ? state.direction * WrapAngle(yaw - tangent_cdeg) : 0;
        if (initial_progress_cdeg < -9000L || initial_progress_cdeg > 9000L) {
            Finish(ARC_GEOMETRY_ERROR); return;
        }
        state.progress_cdeg = initial_progress_cdeg;
        previous_yaw_cdeg = yaw;
        last_angle_ms = imu.angle_ms;
        Encoder_Reset();
        started_ms = now;
        base = VEHICLE_ARC_CRUISE_MM_S;
        if (state.line.quality == LINE_VALID) {
            if (!LineTracking_Targets(&filter, &state.line, base, CurvatureBias(base), 0.01f, &left, &right)) {
                Finish(ARC_BAD_CONFIG); return;
            }
        } else {
            /* 起步即全白：按名义曲率 ×1.3 先拐进去。
               位置项同样降到 30% 并限幅 ±10，避免起步就满舵抽一下。 */
            float bias = CurvatureBias(base) * 1.3f;
            float tweak = VEHICLE_LINE_KP * ((float)last_position_centi / 100.0f) * 0.3f;
            if (tweak > 10.0f) tweak = 10.0f;
            else if (tweak < -10.0f) tweak = -10.0f;
            if (!LineTracking_Mix(base, bias + tweak, &left, &right)) { Finish(ARC_BAD_CONFIG); return; }
        }
        left *= OutputScale(); right *= OutputScale();
        if (state.fast_profile) LimitFastPair(&left, &right);
        started = state.fast_profile ? SpeedControl_StartForwardFast(left, right, VEHICLE_ARC_TIMEOUT_MS) :
                                       SpeedControl_StartForward(left, right, VEHICLE_ARC_TIMEOUT_MS);
        if (!started) {
            Finish(ARC_SPEED_FAULT); return;
        }
        /* Re-seed from the full array on the next sample; selecting more
           probes must not create an artificial derivative correction. */
        if (entry_mask != 0xFFU) LineTracking_Reset(&filter);
        state.status = ARC_RUNNING;
        state.speed_status = SPEED_RUNNING;
        movement_started = 1;
        state.remaining_ms = VEHICLE_ARC_TIMEOUT_MS;
        return;
    }

    Encoder_GetData(&encoder);
    if (!WheelMetrics_Convert(&encoder, &metric)) { Finish(ARC_BAD_CONFIG); return; }
    state.distance_mm = (metric.left_mm + metric.right_mm) * 0.5f;
    SpeedControl_GetState(&speed);
    state.speed_status = speed.status;
    state.remaining_ms = speed.remaining_ms;
    if (speed.status != SPEED_RUNNING) {
        Finish(speed.status == SPEED_DONE ? ARC_TIMEOUT : ARC_SPEED_FAULT); return;
    }
    if ((uint32_t)(now - started_ms) >= VEHICLE_ARC_TIMEOUT_MS) { Finish(ARC_TIMEOUT); return; }
    if (dt_ms > 100U) { Finish(ARC_TIMEOUT); return; }
    /* Integrate only new received angle frames. Crossing +/-180 degrees must
       not reverse the accumulated turn. Direction is user-verified Y+ left. */
    if (imu.angle_ms != last_angle_ms) {
        delta = yaw - previous_yaw_cdeg;
        if (delta > 18000L) delta -= 36000L;
        if (delta < -18000L) delta += 36000L;
        if (delta > VEHICLE_ARC_MAX_YAW_STEP_CDEG || delta < -VEHICLE_ARC_MAX_YAW_STEP_CDEG) {
            Finish(ARC_YAW_JUMP); return;
        }
        state.progress_cdeg += state.direction * delta;
        previous_yaw_cdeg = yaw;
        last_angle_ms = imu.angle_ms;
    }
    if (state.progress_cdeg - initial_progress_cdeg < -VEHICLE_ARC_WRONG_WAY_CDEG) { Finish(ARC_WRONG_WAY); return; }
    path = ArcControl_PathLengthMm();
    /* 同样用转角增量判断。fixed_tangent 入弧时 progress 有 ±39° 的初始偏移，
       用绝对值会让 DA 段在走满 180° 时误报 GEO。 */
    if (state.distance_mm > path * VEHICLE_ARC_ABORT_DISTANCE_RATIO ||
        (state.progress_cdeg - initial_progress_cdeg) > 21000L) {
        Finish(ARC_GEOMETRY_ERROR); return;
    }
    /* Confirmation is based on FULL-array white samples in the late window.
       Early loss, split masks and a short gap cannot finish the arc.
       ★ 5 路必须用“从入弧点起算的转角增量”判断，不能用绝对 progress：
         fixed_tangent 入弧时 initial 是 -39° 之类，走完 180° 后绝对值只有 141°，
         而 5 路又经常中途全白 —— 原代码对 fixed_tangent 直接短路放行，
         结果就是“中途一丢线就判出弯”，还没走完就跑 BOUT/DFAC。 */
    if (!state.white_end_mode || state.line.quality != LINE_EMPTY ||
        ((state.progress_cdeg - initial_progress_cdeg) < VEHICLE_ARC_WHITE_END_MIN_CDEG ||
         state.distance_mm < path * VEHICLE_ARC_WHITE_END_MIN_DISTANCE_RATIO)) white_pending = 0;

    if (state.line.quality == LINE_VALID) {
        if (bad_active) LineTracking_Reset(&filter); /* Avoid a D kick on reacquisition. */
        bad_active = state.tail_active = 0;
        last_position_centi = state.line.position_centi; /* 记住最后压线位置，丢线时用它找线 */
    } else {
        if (!bad_active) {
            bad_active = 1;
            bad_since_ms = now;
            bad_since_distance = state.distance_mm;
        }
        if (state.white_end_mode && state.line.quality == LINE_EMPTY &&
            (state.progress_cdeg - initial_progress_cdeg) >= VEHICLE_ARC_WHITE_END_MIN_CDEG &&
            state.distance_mm >= path * VEHICLE_ARC_WHITE_END_MIN_DISTANCE_RATIO) {
            if (!white_pending) { white_pending = 1; white_since_ms = now; }
            state.tail_active = 1; /* Slow nominal curvature during confirmation. */
            if ((uint32_t)(now - white_since_ms) >= VEHICLE_ARC_WHITE_END_CONFIRM_MS) {
                state.white_end_confirmed = 1;
                Finish(ARC_DONE); return;
            }
        } else if (!state.white_end_mode && state.line.quality == LINE_EMPTY &&
            state.progress_cdeg >= VEHICLE_ARC_TAIL_START_CDEG &&
            state.distance_mm >= path * VEHICLE_ARC_MIN_DISTANCE_RATIO) {
            state.tail_active = 1;
            if ((uint32_t)(now - bad_since_ms) >= VEHICLE_ARC_TAIL_MAX_MS ||
                state.distance_mm - bad_since_distance >= VEHICLE_ARC_TAIL_MAX_MM) {
                Finish(ARC_LINE_LOST); return;
            }
        } else {
            /* ★ 用户明确要求：5 路全灭也绝不停车，一直自己找线。
               这里不再因 LOST/AMBIG 退出；真正兜底的是函数开头的
               ARC_TIMEOUT(20s)、progress > 210°、distance > 1.25 倍弧长，
               那几条是“车已经彻底跑飞”的保护，必须保留。
               多路黑（路口/斜穿）沿用上一拍指令不乱打；
               全白则继续往下走，按 last_position_centi 朝原偏差方向找线。 */
            if (state.line.quality != LINE_EMPTY) return;
        }
    }

    if (!state.white_end_mode && state.progress_cdeg >= 18000L) {
        if (state.distance_mm < path * VEHICLE_ARC_MIN_DISTANCE_RATIO ||
            state.distance_mm > path * VEHICLE_ARC_MAX_DISTANCE_RATIO) Finish(ARC_GEOMETRY_ERROR);
        else Finish(ARC_DONE);
        return;
    }
    base = VEHICLE_ARC_CRUISE_MM_S;
    remaining = path - state.distance_mm;
    if (remaining < VEHICLE_ARC_SLOW_ZONE_MM) {
        if (remaining < 0.0f) remaining = 0.0f;
        base = VEHICLE_ARC_MIN_MM_S + (VEHICLE_ARC_CRUISE_MM_S - VEHICLE_ARC_MIN_MM_S) *
               remaining / VEHICLE_ARC_SLOW_ZONE_MM;
    }
    if (state.tail_active) {
        base = VEHICLE_ARC_MIN_MM_S;
        if (!LineTracking_Mix(base, CurvatureBias(base), &left, &right)) { Finish(ARC_BAD_CONFIG); return; }
    } else if (state.line.quality == LINE_VALID) {
        if (!LineTracking_Targets(&filter, &state.line, base, CurvatureBias(base),
                                  dt_ms / 1000.0f, &left, &right)) { Finish(ARC_BAD_CONFIG); return; }
        /* Scale both wheels together, preserving the tested normalized
           curvature/line correction. Do not speed up an all-white tail. */
        left *= OutputScale(); right *= OutputScale();
        if (state.fast_profile) LimitFastPair(&left, &right);
    } else {
        /* ★ 全白时的“找线”：方向要温柔，速度不必。
           方向：位置项降到 30% 且限幅 ±10，差速最多 ±20mm/s，不会突然拐。
           速度：不再降速（原为 base×0.8），丢线时保持与正常循迹同速，
                 时间不再被“慢速蹭”拖掉。 */
        float search_base = base;
        float bias = CurvatureBias(search_base);
        float tweak = VEHICLE_LINE_KP * ((float)last_position_centi / 100.0f) * 0.3f;
        if (tweak > 10.0f) tweak = 10.0f;
        else if (tweak < -10.0f) tweak = -10.0f;
        if (!LineTracking_Mix(search_base, bias + tweak, &left, &right)) { Finish(ARC_BAD_CONFIG); return; }
        left *= OutputScale(); right *= OutputScale();
        if (state.fast_profile) LimitFastPair(&left, &right);
    }
    SetTargets(left, right);
}
void ArcControl_GetState(ArcControl_State *out) { if (out != 0) *out = state; }
