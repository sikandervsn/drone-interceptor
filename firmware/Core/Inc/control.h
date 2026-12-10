#ifndef CONTROL_H
#define CONTROL_H
#include <stdint.h>
#include "filters.h"

typedef struct {
  float kp, ki, kd, kff;
  float i;            /* integrator state */
  float prev_meas;
  pt1_t dterm_lpf;
  float p_out, i_out, d_out, ff_out; /* last terms, for logging */
} pidc_t;

void  pid_init(pidc_t *p, float kp, float ki, float kd, float kff, float dt);
void  pid_reset(pidc_t *p);
/* setpoint/measurement in deg/s. tpa scales P and D. integrate=0 freezes I (anti-windup / on ground). */
float pid_update(pidc_t *p, float setpoint, float meas, float dt, float tpa, int integrate);

/* Quad-X mixer. Inputs: throttle 0..1, roll/pitch/yaw corrections (fractions).
 * Output: 4 motor commands 0..1 in motor order M1..M4 (see docs/WIRING.md). */
void mixer_quadx(float thr, float roll, float pitch, float yaw, float out[4]);

/* Relay-feedback autotune (Astrom-Hagglund) for one rate axis. */
typedef struct {
  int   active, done;
  int   axis;
  float out;                  /* current relay output */
  uint32_t t_last_switch_us;
  uint32_t periods_us[16];
  float peak_hi, peak_lo;
  float amp_sum;
  uint8_t switches, cycles;
  float ku, tu;               /* results */
  float kp, ki, kd;           /* suggested rate PID (Tyreus-Luyben, conservative) */
} relay_tune_t;

void  tune_start(relay_tune_t *t, int axis, uint32_t now_us);
/* Feed measured rate (deg/s) of the axis; returns the correction to put on that axis. */
float tune_update(relay_tune_t *t, float rate_dps, uint32_t now_us);

#endif
