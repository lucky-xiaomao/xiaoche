#ifndef COURSE_GEOMETRY_H
#define COURSE_GEOMETRY_H
#include <stdint.h>
float CourseGeometry_DiagonalMm(void);
int32_t CourseGeometry_DiagonalAngleCdeg(void);
float CourseGeometry_MidpointLegMm(void); /* A to midpoint of CD. */
int32_t CourseGeometry_MidpointAngleCdeg(void);
float CourseGeometry_MidpointApproachMm(void); /* Midpoint of CD to C. */
int32_t CourseGeometry_WrapCdeg(int32_t angle);
#endif
