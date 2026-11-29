#include "WheelMetrics.h"
#include "VehicleConfig.h"

uint8_t WheelMetrics_Convert(const Encoder_Data *encoder, WheelMetrics_Data *out)
{
    float left_scale, right_scale;
    if (encoder == 0 || out == 0 || !(VEHICLE_WHEEL_DIAMETER_MM > 0.0f) ||
        !(VEHICLE_LEFT_COUNTS_PER_WHEEL_REV > 0.0f) ||
        !(VEHICLE_RIGHT_COUNTS_PER_WHEEL_REV > 0.0f)) return 0;
    left_scale = 3.14159265358979323846f * VEHICLE_WHEEL_DIAMETER_MM /
                 VEHICLE_LEFT_COUNTS_PER_WHEEL_REV;
    right_scale = 3.14159265358979323846f * VEHICLE_WHEEL_DIAMETER_MM /
                  VEHICLE_RIGHT_COUNTS_PER_WHEEL_REV;
    out->left_mm = (float)encoder->left_total * left_scale;
    out->right_mm = (float)encoder->right_total * right_scale;
    out->left_mm_s = (float)encoder->left_cps * left_scale;
    out->right_mm_s = (float)encoder->right_cps * right_scale;
    return 1;
}
