#include "CourseGeometry.h"
#include "VehicleConfig.h"
#include <math.h>

/* Supplied drawing: AB=1000 mm and AC's vertical component=2*400 mm.
   Values are geometry, not measurements of this car's stopping accuracy. */
float CourseGeometry_DiagonalMm(void)
{
    float x = VEHICLE_AB_DISTANCE_MM, y = 2.0f * VEHICLE_ARC_RADIUS_MM;
    return sqrtf(x * x + y * y);
}
int32_t CourseGeometry_DiagonalAngleCdeg(void)
{
    return (int32_t)(atan2f(2.0f * VEHICLE_ARC_RADIUS_MM, VEHICLE_AB_DISTANCE_MM) *
                     (18000.0f / 3.14159265358979323846f) + 0.5f);
}
int32_t CourseGeometry_WrapCdeg(int32_t angle)
{
    angle %= 36000L;
    if (angle > 18000L) angle -= 36000L;
    if (angle < -18000L) angle += 36000L;
    return angle;
}
float CourseGeometry_MidpointLegMm(void)
{
    float x = VEHICLE_AB_DISTANCE_MM * 0.5f, y = 2.0f * VEHICLE_ARC_RADIUS_MM;
    return sqrtf(x * x + y * y);
}
int32_t CourseGeometry_MidpointAngleCdeg(void)
{
    return (int32_t)(atan2f(2.0f * VEHICLE_ARC_RADIUS_MM, VEHICLE_AB_DISTANCE_MM * 0.5f) *
                     (18000.0f / 3.14159265358979323846f) + 0.5f);
}
float CourseGeometry_MidpointApproachMm(void) { return VEHICLE_AB_DISTANCE_MM * 0.5f; }
