/*
 * Host-side tests for the flight math. Compiles the REAL ahrs.c / control.c / filters.c from Core/Src.
 *   1. Sign conventions of the AHRS (roll/pitch/yaw) and the mixer (which motor speeds up).
 *   2. Closed-loop simulation of one axis (rigid body + motor lag + sensor noise) in angle mode.
 *   3. Relay autotune on the same simulated plant.
 * Build & run: test\run_tests.ps1  (MSVC)  or  gcc -I../Core/Inc sim_test.c ../Core/Src/{ahrs,control,filters}.c -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ahrs.h"
#include "control.h"
#include "config.h"

static int fails;
#define CHECK(cond, ...) do { if (cond) printf("  ok   "); else { printf("  FAIL "); fails++; } printf(__VA_ARGS__); printf("\n"); } while (0)

static void test_ahrs_signs(void)
{
  printf("AHRS sign conventions (FRD body: roll+ right down, pitch+ nose up, yaw+ nose right)\n");
  ahrs_t a;
  const float bad_acc[3] = {0, 0, -3.0f};   /* |a| = 3 g -> accel ignored, pure gyro integration */
  float g[3];

  /* accel only: tilted 30 deg right-side-down. Gravity (down) in body = (0, sin30, cos30); accel = -down */
  ahrs_init(&a);
  float acc_r[3] = {0.0f, -0.5f, -0.8660254f};
  ahrs_seed(&a, acc_r);
  CHECK(fabsf(a.roll - 30.0f) < 0.1f, "accel: right side down 30 deg -> roll %.2f", a.roll);

  float acc_p[3] = {0.5f, 0.0f, -0.8660254f};  /* nose up 30: down in body = (-sin30, 0, cos30) */
  ahrs_seed(&a, acc_p);
  CHECK(fabsf(a.pitch - 30.0f) < 0.1f, "accel: nose up 30 deg -> pitch %.2f", a.pitch);

  for (int axis = 0; axis < 3; axis++) {
    ahrs_init(&a);
    for (int i = 0; i < 1000; i++) {
      g[0] = g[1] = g[2] = 0; g[axis] = 20.0f;   /* 20 deg/s for 1 s */
      ahrs_update(&a, g, bad_acc, 0.001f);
    }
    float v = axis == 0 ? a.roll : axis == 1 ? a.pitch : a.yaw;
    CHECK(fabsf(v - 20.0f) < 0.2f, "gyro axis %d +20 dps for 1 s -> %s %.2f", axis,
          axis == 0 ? "roll" : axis == 1 ? "pitch" : "yaw", v);
  }

  /* accel pulls a wrong gyro-only estimate back to level */
  ahrs_init(&a);
  float acc_lvl[3] = {0, 0, -1.0f};
  float zero[3] = {0, 0, 0};
  a.q[0] = 0.9914449f; a.q[1] = 0.1305262f; /* start at 15 deg roll */
  for (int i = 0; i < 10000; i++) ahrs_update(&a, zero, acc_lvl, 0.001f);
  CHECK(fabsf(a.roll) < 0.5f, "accel correction: 15 deg error -> %.2f deg after 10 s", a.roll);
}

static void test_mixer(void)
{
  printf("Mixer (M1 RR CW, M2 FR CCW, M3 RL CCW, M4 FL CW)\n");
  float m[4];
  mixer_quadx(0.5f, 0.1f, 0, 0, m);
  CHECK(m[2] > 0.5f && m[3] > 0.5f && m[0] < 0.5f && m[1] < 0.5f, "roll+  -> left (M3,M4) up:   %.2f %.2f %.2f %.2f", m[0], m[1], m[2], m[3]);
  mixer_quadx(0.5f, 0, 0.1f, 0, m);
  CHECK(m[1] > 0.5f && m[3] > 0.5f && m[0] < 0.5f && m[2] < 0.5f, "pitch+ -> front (M2,M4) up:  %.2f %.2f %.2f %.2f", m[0], m[1], m[2], m[3]);
  mixer_quadx(0.5f, 0, 0, 0.1f, m);
  CHECK(m[1] > 0.5f && m[2] > 0.5f && m[0] < 0.5f && m[3] < 0.5f, "yaw+   -> CCW (M2,M3) up:    %.2f %.2f %.2f %.2f", m[0], m[1], m[2], m[3]);
  mixer_quadx(0.95f, 0.2f, 0, 0, m);
  CHECK(fabsf((m[2] - m[0]) - 0.4f) < 1e-4f, "desaturation keeps the full roll differential at high throttle (%.2f)", m[2] - m[0]);
  mixer_quadx(0.0f, 0.2f, 0, 0, m);
  CHECK(fabsf((m[2] - m[0]) - 0.4f) < 1e-4f && m[0] >= 0.0f, "...and at zero throttle (%.2f)", m[2] - m[0]);
}

/* ---- one-axis plant: roll of a ~0.95 kg quad, A2212 2200KV + 6x4, 3S ----
 * max thrust/motor ~5.9 N, arm (roll moment) 0.117 m, Ixx ~0.010 kg m^2, motor time constant ~45 ms.
 * Command u (fraction) on the roll axis: 4 motors each change by u -> torque = 4*u*5.9*0.117 */
typedef struct { float angle, rate, u_motor; } plant_t;
static float frand(void) { return (float)rand() / RAND_MAX * 2.0f - 1.0f; }

static void plant_step(plant_t *p, float u_cmd, float disturb_nm, float dt)
{
  const float tau = 0.045f, k_torque = 4.0f * 5.9f * 0.117f, inertia = 0.010f;
  p->u_motor += (u_cmd - p->u_motor) * dt / tau;
  float acc = (k_torque * p->u_motor + disturb_nm) / inertia;  /* rad/s^2 */
  p->rate += acc * 57.29578f * dt;
  p->angle += p->rate * dt;
}

static void test_closed_loop(void)
{
  printf("Closed loop, roll axis, angle mode, starting gains from config.h\n");
  pidc_t pid;
  const float dt = 1.0f / LOOP_HZ;
  pid_init(&pid, RATE_RP_KP, RATE_RP_KI, RATE_RP_KD, RATE_RP_KFF, dt);
  plant_t p = { 20.0f, 0.0f, 0.0f };    /* released at 20 deg */
  float worst_after_2s = 0, overshoot = 0;
  /* battery 10 mm off-centre: 0.19 kg * 9.81 * 0.01 m = 0.019 N m constant disturbance */
  const float cg_offset_torque = 0.019f;
  for (int i = 0; i < 6000; i++) {
    float meas_rate = p.rate + 0.5f * frand();
    float sp_angle = 0.0f;
    float rate_sp = ANGLE_KP * (sp_angle - p.angle);
    if (rate_sp > ANGLE_MAX_RATE_DPS) rate_sp = ANGLE_MAX_RATE_DPS;
    if (rate_sp < -ANGLE_MAX_RATE_DPS) rate_sp = -ANGLE_MAX_RATE_DPS;
    float u = pid_update(&pid, rate_sp, meas_rate, dt, 1.0f, 1);
    plant_step(&p, u, cg_offset_torque, dt);
    if (p.angle < overshoot) overshoot = p.angle;
    if (i > 2000 && fabsf(p.angle) > worst_after_2s) worst_after_2s = fabsf(p.angle);
  }
  CHECK(worst_after_2s < 1.0f, "20 deg release + CG-offset torque: |angle| after 2 s <= %.2f deg", worst_after_2s);
  CHECK(overshoot > -5.0f, "overshoot past level: %.2f deg", overshoot);
  CHECK(fabsf(pid.i) > 0.001f, "integrator absorbed the CG offset (I = %.4f)", pid.i);
}

static void test_relay_tune(void)
{
  printf("Relay autotune on the simulated plant\n");
  relay_tune_t t;
  plant_t p = { 0, 0, 0 };
  const float dt = 1.0f / LOOP_HZ;
  uint32_t us = 0;
  tune_start(&t, 0, us);
  for (int i = 0; i < 20000 && !t.done; i++) {
    us += 1000;
    float u = tune_update(&t, p.rate, us);
    plant_step(&p, u, 0.0f, dt);
  }
  CHECK(t.done, "finished: Ku=%.5f Tu=%.3f s -> kp=%.6f ki=%.6f kd=%.7f", t.ku, t.tu, t.kp, t.ki, t.kd);

  /* the suggested gains must stabilise the plant on their own (rate step 100 dps) */
  pidc_t pid;
  pid_init(&pid, t.kp, t.ki, t.kd, 0.0f, dt);
  p.angle = p.rate = p.u_motor = 0;
  float err_end = 0;
  for (int i = 0; i < 3000; i++) {
    float u = pid_update(&pid, 100.0f, p.rate, dt, 1.0f, 1);
    plant_step(&p, u, 0.0f, dt);
    if (i > 2000) err_end = fmaxf(err_end, fabsf(p.rate - 100.0f));
  }
  CHECK(err_end < 5.0f, "autotuned gains track a 100 dps step, error after 2 s <= %.2f dps", err_end);
}

int main(void)
{
  test_ahrs_signs();
  test_mixer();
  test_closed_loop();
  test_relay_tune();
  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
