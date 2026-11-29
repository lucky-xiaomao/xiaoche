#include "SpeedPI.h"

static float Clamp(float value, float minimum, float maximum)
{
    if (value > maximum) return maximum;
    if (value < minimum) return minimum;
    return value;
}
void SpeedPI_Init(SpeedPI *pi, float kp, float ki, float minimum, float maximum)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->minimum = minimum;
    pi->maximum = maximum;
    pi->integral = 0.0f;
}
float SpeedPI_Step(SpeedPI *pi, float target, float measured, float dt_seconds)
{
    float error, trial, output;
    if (!(dt_seconds > 0.0f)) return 0.0f;
    error = target - measured;
    trial = Clamp(pi->integral + pi->ki * error * dt_seconds, pi->minimum, pi->maximum);
    output = pi->kp * error + trial;
    /* Integrate only inside limits or when error drives an existing saturation
       back toward the linear range. Prevent runaway integral at a blocked wheel. */
    if ((output <= pi->maximum && output >= pi->minimum) ||
        (output > pi->maximum && error < 0.0f) ||
        (output < pi->minimum && error > 0.0f)) pi->integral = trial;
    return Clamp(pi->kp * error + pi->integral, pi->minimum, pi->maximum);
}
