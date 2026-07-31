#include "lpf.h"

/* Initialize filter */
void lpf_init(LowPassFilter *f, float alpha) {
    f->alpha = alpha;
    f->prev = 0.0f;
}

/* Update filter with new input */
float lpf_update(LowPassFilter *f, float x) {
    float y = (1.0f - f->alpha) * f->prev + f->alpha * x;
    f->prev = y;
    return y;
}

/* Change alpha at runtime */
void lpf_set_alpha(LowPassFilter *f, float alpha) {
    f->alpha = alpha;
}
