#ifndef LINE_TRACKING_H
#define LINE_TRACKING_H
#include <stdint.h>

typedef enum { LINE_VALID, LINE_EMPTY, LINE_WIDE, LINE_SPLIT } LineTracking_Quality;
typedef struct {
    uint8_t black_mask, count;
    int16_t position_centi; /* 5路: -200..+200 (8路为-700..+700), 索引单位*100, 非mm */
    LineTracking_Quality quality;
} LineTracking_Observation;
typedef struct { float filtered_position; uint8_t initialized; } LineTracking_Filter;

void LineTracking_Observe(uint8_t black_mask, LineTracking_Observation *out);
void LineTracking_Reset(LineTracking_Filter *filter);
uint8_t LineTracking_ConfigValid(void);
/* Forward-mounted array: positive error means line right of sensor center;
   left wheel must be faster. No hardware access in any of these functions. */
uint8_t LineTracking_Mix(float base, float correction, float *left, float *right);
uint8_t LineTracking_Preview(const LineTracking_Observation *line, float base,
                             float *left, float *right);
uint8_t LineTracking_Targets(LineTracking_Filter *filter,
                             const LineTracking_Observation *line,
                             float base, float bias, float dt_seconds,
                             float *left, float *right);
#endif
