#include "filters.h"
#include <math.h>

#define PI_F 3.14159265f

void pt1_init(pt1_t *f, float cutoff_hz, float dt)
{
  float rc = 1.0f / (2.0f * PI_F * cutoff_hz);
  f->k = dt / (rc + dt);
  f->y = 0.0f;
}

float pt1_apply(pt1_t *f, float x)
{
  f->y += f->k * (x - f->y);
  return f->y;
}

static void biquad_set(biquad_t *f, float b0, float b1, float b2, float a0, float a1, float a2)
{
  f->b0 = b0 / a0; f->b1 = b1 / a0; f->b2 = b2 / a0;
  f->a1 = a1 / a0; f->a2 = a2 / a0;
  f->z1 = f->z2 = 0.0f;
}

void biquad_notch_init(biquad_t *f, float center_hz, float q, float dt)
{
  float w = 2.0f * PI_F * center_hz * dt;
  float s = sinf(w), c = cosf(w), alpha = s / (2.0f * q);
  biquad_set(f, 1.0f, -2.0f * c, 1.0f, 1.0f + alpha, -2.0f * c, 1.0f - alpha);
}

void biquad_lpf_init(biquad_t *f, float cutoff_hz, float dt)
{
  float w = 2.0f * PI_F * cutoff_hz * dt;
  float s = sinf(w), c = cosf(w), alpha = s / (2.0f * 0.7071f);
  biquad_set(f, (1.0f - c) / 2.0f, 1.0f - c, (1.0f - c) / 2.0f, 1.0f + alpha, -2.0f * c, 1.0f - alpha);
}

float biquad_apply(biquad_t *f, float x)
{
  float y = f->b0 * x + f->z1;
  f->z1 = f->b1 * x - f->a1 * y + f->z2;
  f->z2 = f->b2 * x - f->a2 * y;
  return y;
}
