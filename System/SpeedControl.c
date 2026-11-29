#include "stm32f10x.h"
#include "BoardConfig.h"
#include "VehicleConfig.h"
#include "SpeedControl.h"
#include "SpeedPI.h"
#include "WheelMetrics.h"
#include "Motor.h"
#include <string.h>

static volatile SpeedControl_State state;
static SpeedPI pi[2];
static volatile uint16_t main_age_ms;
static uint16_t no_counts_ms[2], reverse_ms[2], turn_boost_ms;
static float requested_left, requested_right;
static float active_target_limit;
static uint8_t coordinated_ramp;
static int8_t active_turn_direction, left_sign = 1, right_sign = 1;

static void Finish(SpeedControl_Status status)
{
    if (state.status == SPEED_RUNNING && !state.fault.valid &&
        (status == SPEED_STALL_LEFT || status == SPEED_STALL_RIGHT ||
         status == SPEED_DIRECTION_LEFT || status == SPEED_DIRECTION_RIGHT ||
         status == SPEED_MAIN_TIMEOUT)) {
        Encoder_Data encoder;
        Encoder_GetData(&encoder);
        state.fault.status = status;
        state.fault.left_target_mm_s = state.left_target_mm_s;
        state.fault.right_target_mm_s = state.right_target_mm_s;
        state.fault.left_speed_mm_s = state.left_speed_mm_s;
        state.fault.right_speed_mm_s = state.right_speed_mm_s;
        state.fault.left_pwm = state.left_pwm;
        state.fault.right_pwm = state.right_pwm;
        state.fault.left_no_counts_ms = no_counts_ms[0];
        state.fault.right_no_counts_ms = no_counts_ms[1];
        state.fault.left_delta = encoder.left_delta;
        state.fault.right_delta = encoder.right_delta;
        state.fault.left_total = encoder.left_total;
        state.fault.right_total = encoder.right_total;
        state.fault.valid = 1;
    }
    state.status = status;
    state.remaining_ms = 0;
    state.left_target_mm_s = state.right_target_mm_s = 0.0f;
    state.left_pwm = state.right_pwm = 0;
    pi[0].integral = pi[1].integral = 0.0f;
    requested_left = requested_right = 0.0f;
    active_target_limit = VEHICLE_SPEED_MAX_TARGET_MM_S;
    coordinated_ramp = 0;
    active_turn_direction = 0;
    turn_boost_ms = 0;
    left_sign = right_sign = 1;
    Motor_Stop();
}
void SpeedControl_Init(void)
{
    memset((void *)&state, 0, sizeof(state));
    main_age_ms = 0;
    requested_left = requested_right = 0.0f;
    active_target_limit = VEHICLE_SPEED_MAX_TARGET_MM_S;
    coordinated_ramp = 0;
    active_turn_direction = 0;
    turn_boost_ms = 0;
    left_sign = right_sign = 1;
}
void SpeedControl_Heartbeat(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    main_age_ms = 0;
    __set_PRIMASK(mask);
}
uint8_t SpeedControl_StartTest(uint8_t wheel_mask)
{
    if (wheel_mask < SPEED_WHEEL_LEFT || wheel_mask > SPEED_WHEEL_BOTH)
        return SpeedControl_StartForward(-1.0f, 0.0f, 0);
    return SpeedControl_StartForward(wheel_mask & SPEED_WHEEL_LEFT ? VEHICLE_SPEED_TEST_MM_S : 0.0f,
                                     wheel_mask & SPEED_WHEEL_RIGHT ? VEHICLE_SPEED_TEST_MM_S : 0.0f,
                                     VEHICLE_SPEED_TEST_DURATION_MS);
}
static uint8_t ValidTargets(float left, float right, float limit)
{
    return left >= 0.0f && left <= limit && right >= 0.0f && right <= limit;
}
static uint8_t StartBounded(float left_mm_s, float right_mm_s, uint16_t duration_ms, float target_limit,
                            uint8_t fast_profile, int8_t turn_direction)
{
    uint8_t i;
    uint32_t mask = __get_PRIMASK();
    Encoder_Data encoder;
    WheelMetrics_Data metric;
    __disable_irq();
    Motor_Stop();
    memset((void *)&state.fault, 0, sizeof(state.fault));
    /* ★ 原来这里写死 target_limit <= 300.0f，把 VEHICLE_FAST_MAX_TARGET_MM_S
       抬到 350 之后，所有 fast 档启动都会被判 SPEED_BAD_CONFIG（屏幕 CFG）。
       改为跟随宏，抬上限只需改 VehicleConfig 一处。 */
    if (!(target_limit > 0.0f && target_limit <= VEHICLE_FAST_MAX_TARGET_MM_S) ||
        (turn_direction != 0 && turn_direction != -1 && turn_direction != 1) ||
        !ValidTargets(turn_direction ? -turn_direction * left_mm_s : left_mm_s,
                      turn_direction ? turn_direction * right_mm_s : right_mm_s, target_limit) ||
        (left_mm_s == 0.0f && right_mm_s == 0.0f) ||
        duration_ms < BOARD_ENCODER_SAMPLE_MS ||
        !(VEHICLE_SPEED_RAMP_MM_S2 > 0.0f) || VEHICLE_SPEED_TEST_PWM_LIMIT < 1 ||
        VEHICLE_SPEED_TEST_PWM_LIMIT > 1000 ||
        VEHICLE_TURN_START_BOOST_PWM < 0 || VEHICLE_TURN_START_BOOST_PWM > VEHICLE_SPEED_TEST_PWM_LIMIT ||
        VEHICLE_TURN_START_BOOST_MS > 300U) {
        Finish(SPEED_BAD_CONFIG);
        __set_PRIMASK(mask);
        return 0;
    }
    Encoder_GetData(&encoder);
    if (!WheelMetrics_Convert(&encoder, &metric)) {
        Finish(SPEED_BAD_CONFIG);
        __set_PRIMASK(mask);
        return 0;
    }
    for (i = 0; i < 2; ++i) {
        SpeedPI_Init(&pi[i], VEHICLE_SPEED_KP, VEHICLE_SPEED_KI,
                     0.0f, (float)VEHICLE_SPEED_TEST_PWM_LIMIT);
        no_counts_ms[i] = reverse_ms[i] = 0;
    }
    requested_left = left_mm_s;
    requested_right = right_mm_s;
    active_target_limit = target_limit;
    coordinated_ramp = fast_profile;
    active_turn_direction = turn_direction;
    turn_boost_ms = turn_direction ? VEHICLE_TURN_START_BOOST_MS : 0;
    left_sign = turn_direction ? -turn_direction : 1;
    right_sign = turn_direction ? turn_direction : 1;
    main_age_ms = 0;
    state.wheel_mask = (left_mm_s != 0.0f ? SPEED_WHEEL_LEFT : 0U) |
                       (right_mm_s != 0.0f ? SPEED_WHEEL_RIGHT : 0U);
    state.left_target_mm_s = state.right_target_mm_s = 0.0f;
    state.left_speed_mm_s = metric.left_mm_s;
    state.right_speed_mm_s = metric.right_mm_s;
    state.left_pwm = state.right_pwm = 0;
    state.remaining_ms = duration_ms;
    state.status = SPEED_RUNNING;
    __set_PRIMASK(mask);
    return 1;
}
uint8_t SpeedControl_StartForward(float left_mm_s, float right_mm_s, uint16_t duration_ms)
{
    return StartBounded(left_mm_s, right_mm_s, duration_ms, VEHICLE_SPEED_MAX_TARGET_MM_S, 0, 0);
}
uint8_t SpeedControl_StartForwardFast(float left_mm_s, float right_mm_s, uint16_t duration_ms)
{
    return StartBounded(left_mm_s, right_mm_s, duration_ms, VEHICLE_FAST_MAX_TARGET_MM_S, 1, 0);
}
uint8_t SpeedControl_StartFastTest(void)
{
    return SpeedControl_StartForwardFast(VEHICLE_FAST_MAX_TARGET_MM_S, VEHICLE_FAST_MAX_TARGET_MM_S,
                                         VEHICLE_FAST_SPEED_TEST_DURATION_MS);
}
uint8_t SpeedControl_StartInPlace(int8_t direction, float wheel_mm_s, uint16_t duration_ms)
{
    return StartBounded(-direction * wheel_mm_s, direction * wheel_mm_s, duration_ms,
                         VEHICLE_TURN_MAX_WHEEL_MM_S, 1, direction);
}
uint8_t SpeedControl_SetTurnSpeed(float wheel_mm_s)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t updated = 0;
    __disable_irq();
    if (state.status == SPEED_RUNNING) {
        if (!active_turn_direction || !(wheel_mm_s > 0.0f && wheel_mm_s <= active_target_limit))
            Finish(SPEED_BAD_CONFIG);
        else {
            requested_left = -active_turn_direction * wheel_mm_s;
            requested_right = active_turn_direction * wheel_mm_s;
            updated = 1;
        }
    }
    __set_PRIMASK(mask);
    return updated;
}
uint8_t SpeedControl_SetTargets(float left_mm_s, float right_mm_s)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t updated = 0;
    __disable_irq();
    if (state.status == SPEED_RUNNING) {
        if (active_turn_direction || !ValidTargets(left_mm_s, right_mm_s, active_target_limit)) Finish(SPEED_BAD_CONFIG);
        else {
            requested_left = left_mm_s;
            requested_right = right_mm_s;
            updated = 1;
        }
    }
    __set_PRIMASK(mask);
    return updated;
}
void SpeedControl_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Finish(SPEED_STOPPED);
    __set_PRIMASK(mask);
}
static uint8_t FeedbackValid(uint8_t index, int32_t delta, int16_t command)
{
    if (delta < -1) reverse_ms[index] += BOARD_ENCODER_SAMPLE_MS;
    else reverse_ms[index] = 0;
    if (reverse_ms[index] >= 50U) {
        Finish(index == 0 ? SPEED_DIRECTION_LEFT : SPEED_DIRECTION_RIGHT);
        return 0;
    }
    if (command >= VEHICLE_SPEED_STALL_PWM_THRESHOLD && delta == 0)
        no_counts_ms[index] += BOARD_ENCODER_SAMPLE_MS;
    else no_counts_ms[index] = 0;
    if (no_counts_ms[index] >= VEHICLE_SPEED_STALL_TIMEOUT_MS) {
        Finish(index == 0 ? SPEED_STALL_LEFT : SPEED_STALL_RIGHT);
        return 0;
    }
    return 1;
}
static float Approach(float current, float requested, float step)
{
    if (requested > current + step) return current + step;
    if (requested < current - step) return current - step;
    return requested;
}
static void ApproachPair(float step)
{
    float delta_left = requested_left - state.left_target_mm_s;
    float delta_right = requested_right - state.right_target_mm_s;
    float largest = delta_left < 0.0f ? -delta_left : delta_left;
    float right_size = delta_right < 0.0f ? -delta_right : delta_right;
    float fraction;
    if (right_size > largest) largest = right_size;
    if (largest <= step) {
        state.left_target_mm_s = requested_left;
        state.right_target_mm_s = requested_right;
        return;
    }
    fraction = step / largest;
    /* Fast forward and in-place modes preserve requested wheel ratio from rest;
       independent equal ramps would initially drive straight into an arc.
       During updates, both deltas finish together; neither exceeds step. */
    state.left_target_mm_s += delta_left * fraction;
    state.right_target_mm_s += delta_right * fraction;
}
void SpeedControl_SampleISR(void)
{
    Encoder_Data encoder;
    WheelMetrics_Data metric;
    const float dt = BOARD_ENCODER_SAMPLE_MS / 1000.0f;
    if (state.status != SPEED_RUNNING) return;
    main_age_ms += BOARD_ENCODER_SAMPLE_MS;
    if (main_age_ms >= VEHICLE_SPEED_HEARTBEAT_TIMEOUT_MS) {
        Finish(SPEED_MAIN_TIMEOUT);
        return;
    }
    Encoder_GetData(&encoder);
    if (!WheelMetrics_Convert(&encoder, &metric)) { Finish(SPEED_BAD_CONFIG); return; }
    state.left_speed_mm_s += VEHICLE_SPEED_FILTER_ALPHA * (metric.left_mm_s - state.left_speed_mm_s);
    state.right_speed_mm_s += VEHICLE_SPEED_FILTER_ALPHA * (metric.right_mm_s - state.right_speed_mm_s);
    if (state.remaining_ms <= BOARD_ENCODER_SAMPLE_MS) { Finish(SPEED_DONE); return; }
    state.remaining_ms -= BOARD_ENCODER_SAMPLE_MS;
    if ((state.wheel_mask & SPEED_WHEEL_LEFT) &&
        !FeedbackValid(0, left_sign * encoder.left_delta, (int16_t)(left_sign * state.left_pwm))) return;
    if ((state.wheel_mask & SPEED_WHEEL_RIGHT) &&
        !FeedbackValid(1, right_sign * encoder.right_delta, (int16_t)(right_sign * state.right_pwm))) return;
    if (coordinated_ramp) ApproachPair(VEHICLE_SPEED_RAMP_MM_S2 * dt);
    else {
        state.left_target_mm_s = Approach(state.left_target_mm_s, requested_left, VEHICLE_SPEED_RAMP_MM_S2 * dt);
        state.right_target_mm_s = Approach(state.right_target_mm_s, requested_right, VEHICLE_SPEED_RAMP_MM_S2 * dt);
    }
    state.wheel_mask = (state.left_target_mm_s != 0.0f ? SPEED_WHEEL_LEFT : 0U) |
                       (state.right_target_mm_s != 0.0f ? SPEED_WHEEL_RIGHT : 0U);
    if (!(state.wheel_mask & SPEED_WHEEL_LEFT)) {
        pi[0].integral = 0.0f;
        no_counts_ms[0] = reverse_ms[0] = 0;
    }
    if (!(state.wheel_mask & SPEED_WHEEL_RIGHT)) {
        pi[1].integral = 0.0f;
        no_counts_ms[1] = reverse_ms[1] = 0;
    }
    state.left_pwm = (state.wheel_mask & SPEED_WHEEL_LEFT) ?
        left_sign * (int16_t)(SpeedPI_Step(&pi[0], left_sign * state.left_target_mm_s,
                                         left_sign * state.left_speed_mm_s, dt) + 0.5f) : 0;
    state.right_pwm = (state.wheel_mask & SPEED_WHEEL_RIGHT) ?
        right_sign * (int16_t)(SpeedPI_Step(&pi[1], right_sign * state.right_target_mm_s,
                                          right_sign * state.right_speed_mm_s, dt) + 0.5f) : 0;
    /* Finite startup assist only while the commanded wheel has not gained
       forward speed in its requested direction. Existing faults run first. */
    if (turn_boost_ms > 0U) {
        if (left_sign * state.left_speed_mm_s < 10.0f && left_sign * state.left_pwm < VEHICLE_TURN_START_BOOST_PWM)
            state.left_pwm = left_sign * VEHICLE_TURN_START_BOOST_PWM;
        if (right_sign * state.right_speed_mm_s < 10.0f && right_sign * state.right_pwm < VEHICLE_TURN_START_BOOST_PWM)
            state.right_pwm = right_sign * VEHICLE_TURN_START_BOOST_PWM;
        turn_boost_ms = turn_boost_ms > BOARD_ENCODER_SAMPLE_MS ? turn_boost_ms - BOARD_ENCODER_SAMPLE_MS : 0;
    }
    Motor_SetPWM(state.left_pwm, state.right_pwm);
}
void SpeedControl_GetState(SpeedControl_State *out)
{
    uint32_t mask;
    if (out == 0) return;
    mask = __get_PRIMASK();
    __disable_irq();
    *out = state;
    __set_PRIMASK(mask);
}
