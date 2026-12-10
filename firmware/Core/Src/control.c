#include "control.h"
#include "config.h"
#include <math.h>
#include <string.h>

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* ---------------- PID (rate loop) ----------------
 * P on error, D on measurement (no derivative kick on stick moves), feed-forward on setpoint,
 * I clamped and frozen while the output saturates or the drone is on the ground. */
void pid_init(pidc_t *p, float kp, float ki, float kd, float kff, float dt)
{
  memset(p, 0, sizeof *p);
  p->kp = kp; p->ki = ki; p->kd = kd; p->kff = kff;
  pt1_init(&p->dterm_lpf, DTERM_LPF_HZ, dt);
}

void pid_reset(pidc_t *p)
{
  p->i = 0.0f;
  p->dterm_lpf.y = 0.0f;
  p->prev_meas = 0.0f;
}

float pid_update(pidc_t *p, float sp, float meas, float dt, float tpa, int integrate)
{
  float err = sp - meas;
  p->p_out = p->kp * tpa * err;

  float dmeas = (meas - p->prev_meas) / dt;
  p->prev_meas = meas;
  p->d_out = -p->kd * tpa * pt1_apply(&p->dterm_lpf, dmeas);

  p->ff_out = p->kff * sp;

  float unsat = p->p_out + p->i + p->d_out + p->ff_out;
  /* conditional integration: don't push further into saturation */
  int saturated = (unsat > RATE_OUT_LIMIT && err > 0) || (unsat < -RATE_OUT_LIMIT && err < 0);
  if (integrate && !saturated)
    p->i = clampf(p->i + p->ki * err * dt, -RATE_I_LIMIT, RATE_I_LIMIT);
  p->i_out = p->i;

  return clampf(p->p_out + p->i + p->d_out + p->ff_out, -RATE_OUT_LIMIT, RATE_OUT_LIMIT);
}

/* ---------------- Mixer ----------------
 *   M4 FL (CW)    M2 FR (CCW)          roll +  = right side down  -> left motors up
 *          \      /                    pitch + = nose up          -> front motors up
 *           [ FC ]  -> front            yaw +   = nose right (CW)  -> CCW motors up
 *          /      \                              (their reaction torque turns the frame CW)
 *   M3 RL (CCW)   M1 RR (CW)
 */
static const float MIX[4][3] = {
  /*            roll   pitch   yaw */
  /* M1 RR */ { -1.0f, -1.0f, -1.0f },
  /* M2 FR */ { -1.0f, +1.0f, +1.0f },
  /* M3 RL */ { +1.0f, -1.0f, +1.0f },
  /* M4 FL */ { +1.0f, +1.0f, -1.0f },
};

void mixer_quadx(float thr, float roll, float pitch, float yaw, float out[4])
{
  float mx = -1e9f, mn = 1e9f;
  for (int i = 0; i < 4; i++) {
    out[i] = MIX[i][0] * roll + MIX[i][1] * pitch + MIX[i][2] * yaw;
    if (out[i] > mx) mx = out[i];
    if (out[i] < mn) mn = out[i];
  }
  /* Keep the attitude correction intact by moving throttle (desaturation). */
  float range = mx - mn;
  if (range > 1.0f) {                       /* correction alone exceeds full range: scale it */
    for (int i = 0; i < 4; i++) out[i] /= range;
    mx /= range; mn /= range;
  }
  if (thr + mx > 1.0f) thr = 1.0f - mx;
  if (thr + mn < 0.0f) thr = -mn;
  for (int i = 0; i < 4; i++) out[i] = clampf(thr + out[i], 0.0f, 1.0f);
}

/* ---------------- Relay autotune ----------------
 * The relay forces a limit cycle in the rate loop. From its period Tu and amplitude a:
 *   Ku = 4 d / (pi a)
 * Tyreus-Luyben (less aggressive than Ziegler-Nichols, good for flying machines):
 *   Kp = Ku / 3.2,   Ti = 2.2 Tu,   Td = Tu / 6.3
 * Run only with the drone on a 1-axis test rig (seesaw / gimbal), never in free flight. */
void tune_start(relay_tune_t *t, int axis, uint32_t now_us)
{
  memset(t, 0, sizeof *t);
  t->active = 1;
  t->axis = axis;
  t->out = TUNE_RELAY_AMP;
  t->t_last_switch_us = now_us;
  t->peak_hi = -1e9f; t->peak_lo = 1e9f;
}

float tune_update(relay_tune_t *t, float rate, uint32_t now_us)
{
  if (!t->active) return 0.0f;
  if (rate > t->peak_hi) t->peak_hi = rate;
  if (rate < t->peak_lo) t->peak_lo = rate;

  int sw = 0;
  if (t->out > 0 && rate > TUNE_HYST_DPS) { t->out = -TUNE_RELAY_AMP; sw = 1; }
  else if (t->out < 0 && rate < -TUNE_HYST_DPS) { t->out = TUNE_RELAY_AMP; sw = 1; }

  if (sw) {
    t->switches++;
    if (t->switches % 2 == 0) {                 /* one full cycle */
      if (t->switches > 4) {                   /* skip the first two cycles (transient) */
        if (t->cycles < 16) t->periods_us[t->cycles] = now_us - t->t_last_switch_us;
        t->amp_sum += (t->peak_hi - t->peak_lo) / 2.0f;
        t->cycles++;
      }
      t->t_last_switch_us = now_us;
      t->peak_hi = -1e9f; t->peak_lo = 1e9f;
    }
    if (t->cycles >= TUNE_CYCLES) {
      float tu = 0;
      for (unsigned i = 0; i < t->cycles && i < 16; i++) tu += t->periods_us[i];
      t->tu = tu / (float)t->cycles * 1e-6f;
      float a = t->amp_sum / (float)t->cycles;
      t->ku = 4.0f * TUNE_RELAY_AMP / (3.14159265f * a);
      t->kp = t->ku / 3.2f;
      t->ki = t->kp / (2.2f * t->tu);
      t->kd = t->kp * t->tu / 6.3f;
      t->active = 0;
      t->done = 1;
      return 0.0f;
    }
  }
  return t->out;
}
