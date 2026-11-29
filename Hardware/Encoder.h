#ifndef ENCODER_H
#define ENCODER_H
#include <stdint.h>
typedef struct {
    /* Vehicle left/right after wiring remap; positive = vehicle forward. */
    int32_t left_total, right_total;
    int32_t left_delta, right_delta; /* Quadrature counts in last 10 ms. */
    int32_t left_cps, right_cps;     /* Counts/second; not RPM or distance. */
} Encoder_Data;
void Encoder_Init(void);
void Encoder_SampleISR(void); /* Exactly once per BOARD_ENCODER_SAMPLE_MS. */
void Encoder_GetData(Encoder_Data *out);
void Encoder_Reset(void); /* Clear accumulated software counts, no lost CNT writes. */
#endif
