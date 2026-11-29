#ifndef SPEED_PI_H
#define SPEED_PI_H
typedef struct {
    float kp, ki, minimum, maximum, integral;
} SpeedPI;
void SpeedPI_Init(SpeedPI *pi, float kp, float ki, float minimum, float maximum);
float SpeedPI_Step(SpeedPI *pi, float target, float measured, float dt_seconds);
#endif
