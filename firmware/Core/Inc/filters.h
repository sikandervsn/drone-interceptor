#ifndef FILTERS_H
#define FILTERS_H

/* First-order low-pass (PT1). */
typedef struct { float k, y; } pt1_t;
void  pt1_init(pt1_t *f, float cutoff_hz, float dt);
float pt1_apply(pt1_t *f, float x);

/* Biquad (Direct Form 2 transposed) for notch / low-pass. */
typedef struct { float b0, b1, b2, a1, a2, z1, z2; } biquad_t;
void  biquad_notch_init(biquad_t *f, float center_hz, float q, float dt);
void  biquad_lpf_init(biquad_t *f, float cutoff_hz, float dt);
float biquad_apply(biquad_t *f, float x);

#endif
