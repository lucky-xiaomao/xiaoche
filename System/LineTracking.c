#include "LineTracking.h"
#include "VehicleConfig.h"
#include "BoardConfig.h"

/* 5 路时的位置换算：探头 i 的等效偏移 = (2i - 4) * 100，即 -200..+200。
   一个“单位”仍等于相邻探头间距，所以按索引调出来的 KP 物理含义不变；
   但 5 路满量程只有 8 路的 2/7，KP 需要相应放大。 */
void LineTracking_Observe(uint8_t black_mask, LineTracking_Observation *out)
{
    uint8_t i, previous = 0, groups = 0, count = 0;
    int16_t sum = 0;
    int16_t center = (int16_t)(BOARD_GRAY_COUNT - 1U);
    if (out == 0) return;
    for (i = 0; i < BOARD_GRAY_COUNT; ++i) {
        uint8_t black = (uint8_t)((black_mask >> i) & 1U);
        if (black) {
            ++count;
            sum += (int16_t)((2 * (int)i - center) * 100);
            if (!previous) ++groups;
        }
        previous = black;
    }
    out->black_mask = black_mask;
    out->count = count;
    out->position_centi = count ? (int16_t)(sum / count) : 0;
    out->quality = !count ? LINE_EMPTY : count > VEHICLE_LINE_MAX_BLACK_COUNT ? LINE_WIDE :
                   groups > 1U ? LINE_SPLIT : LINE_VALID;
}
void LineTracking_Reset(LineTracking_Filter *filter)
{
    if (filter != 0) { filter->filtered_position = 0.0f; filter->initialized = 0; }
}
uint8_t LineTracking_ConfigValid(void)
{
    return VEHICLE_LINE_MAX_BLACK_COUNT >= 1U && VEHICLE_LINE_MAX_BLACK_COUNT <= 4U &&
           VEHICLE_LINE_KP >= 0.0f && VEHICLE_LINE_KP <= 100.0f &&
           VEHICLE_LINE_KD >= 0.0f && VEHICLE_LINE_KD <= 10.0f &&
           VEHICLE_LINE_FILTER_ALPHA > 0.0f && VEHICLE_LINE_FILTER_ALPHA <= 1.0f &&
           VEHICLE_LINE_CORRECTION_LIMIT_MM_S > 0.0f &&
           VEHICLE_LINE_CORRECTION_LIMIT_MM_S < VEHICLE_SPEED_MAX_TARGET_MM_S &&
           VEHICLE_LINE_MIN_WHEEL_MM_S > 0.0f &&
           VEHICLE_SPEED_MAX_TARGET_MM_S >= VEHICLE_LINE_MIN_WHEEL_MM_S &&
           VEHICLE_SPEED_MAX_TARGET_MM_S <= 1000.0f;
}
uint8_t LineTracking_Mix(float base, float correction, float *left, float *right)
{
    float limit;
    if (left == 0 || right == 0 || !LineTracking_ConfigValid() ||
        !(base >= VEHICLE_LINE_MIN_WHEEL_MM_S && base <= VEHICLE_SPEED_MAX_TARGET_MM_S) ||
        !(correction >= -100000.0f && correction <= 100000.0f)) return 0;
    limit = VEHICLE_LINE_CORRECTION_LIMIT_MM_S;
    if (limit > base - VEHICLE_LINE_MIN_WHEEL_MM_S) limit = base - VEHICLE_LINE_MIN_WHEEL_MM_S;
    if (limit > VEHICLE_SPEED_MAX_TARGET_MM_S - base) limit = VEHICLE_SPEED_MAX_TARGET_MM_S - base;
    if (correction > limit) correction = limit;
    if (correction < -limit) correction = -limit;
    *left = base + correction;
    *right = base - correction;
    return 1;
}
uint8_t LineTracking_Preview(const LineTracking_Observation *line, float base,
                             float *left, float *right)
{
    if (line == 0 || line->quality != LINE_VALID) return 0;
    return LineTracking_Mix(base, VEHICLE_LINE_KP * (line->position_centi / 100.0f), left, right);
}
uint8_t LineTracking_Targets(LineTracking_Filter *filter,
                             const LineTracking_Observation *line,
                             float base, float bias, float dt_seconds,
                             float *left, float *right)
{
    float position, filtered, derivative, correction;
    if (filter == 0 || line == 0 || line->quality != LINE_VALID ||
        !(dt_seconds > 0.0f && dt_seconds <= 0.1f)) return 0;
    position = line->position_centi / 100.0f;
    if (!filter->initialized) { filtered = position; derivative = 0.0f; }
    else {
        filtered = filter->filtered_position + VEHICLE_LINE_FILTER_ALPHA * (position - filter->filtered_position);
        derivative = (filtered - filter->filtered_position) / dt_seconds;
    }
    correction = bias + VEHICLE_LINE_KP * filtered + VEHICLE_LINE_KD * derivative;
    if (!LineTracking_Mix(base, correction, left, right)) return 0;
    filter->filtered_position = filtered;
    filter->initialized = 1;
    return 1;
}
