#ifndef WHEEL_METRICS_H
#define WHEEL_METRICS_H
#include "Encoder.h"

typedef struct {
    float left_mm, right_mm;
    float left_mm_s, right_mm_s;
} WheelMetrics_Data;

/* Uses nominal dimensions/counts in VehicleConfig.h until physically verified.
   Returns 0 on invalid calibration; output is unchanged on failure. */
uint8_t WheelMetrics_Convert(const Encoder_Data *encoder, WheelMetrics_Data *out);

#endif
