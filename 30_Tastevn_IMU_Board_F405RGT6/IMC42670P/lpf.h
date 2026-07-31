#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Single low-pass filter structure */
typedef struct {
    float alpha;   // filter coefficient (0 < alpha < 1)
    float prev;    // previous filtered value
} LowPassFilter;

/* Initialize filter */
void lpf_init(LowPassFilter *f, float alpha);

/* Update filter with new sample */
float lpf_update(LowPassFilter *f, float x);

/* Change alpha at runtime */
void lpf_set_alpha(LowPassFilter *f, float alpha);

#ifdef __cplusplus
}
#endif
