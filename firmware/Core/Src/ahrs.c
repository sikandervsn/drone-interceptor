/*
 * Mahony AHRS (R. Mahony et al., "Nonlinear complementary filters on the special orthogonal group", 2008).
 * Body frame FRD, world NED. At rest the accelerometer measures (0, 0, -1) g in FRD
 * (it measures the reaction to gravity, i.e. "up"), so the estimated "up" direction is -gravity.
 */
#include "ahrs.h"
#include "config.h"
#include <math.h>

#define DEG2RAD 0.01745329252f
#define RAD2DEG 57.2957795f

void ahrs_init(ahrs_t *a)
{
  a->q[0] = 1.0f; a->q[1] = a->q[2] = a->q[3] = 0.0f;
  a->bias[0] = a->bias[1] = a->bias[2] = 0.0f;
  a->roll = a->pitch = a->yaw = 0.0f;
}

static void to_euler(ahrs_t *a)
{
  float w = a->q[0], x = a->q[1], y = a->q[2], z = a->q[3];
  a->roll  = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD2DEG;
  float s = 2.0f * (w * y - z * x);
  if (s > 1.0f) s = 1.0f; else if (s < -1.0f) s = -1.0f;
  a->pitch = asinf(s) * RAD2DEG;
  a->yaw   = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD2DEG;
}

void ahrs_seed(ahrs_t *a, const float acc[3])
{
  /* gravity direction in body = -acc. roll = atan2(gy, gz), pitch = atan2(-gx, sqrt(gy^2+gz^2)) */
  float gx = -acc[0], gy = -acc[1], gz = -acc[2];
  float roll = atan2f(gy, gz);
  float pitch = atan2f(-gx, sqrtf(gy * gy + gz * gz));
  float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
  a->q[0] = cr * cp; a->q[1] = sr * cp; a->q[2] = cr * sp; a->q[3] = -sr * sp;
  to_euler(a);
}

void ahrs_update(ahrs_t *a, const float gyro_dps[3], const float acc[3], float dt)
{
  float gx = gyro_dps[0] * DEG2RAD, gy = gyro_dps[1] * DEG2RAD, gz = gyro_dps[2] * DEG2RAD;
  float *q = a->q;

  float an = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (an > 1.0f - AHRS_ACC_TRUST_G && an < 1.0f + AHRS_ACC_TRUST_G) {
    /* measured gravity direction (body), normalised */
    float mx = -acc[0] / an, my = -acc[1] / an, mz = -acc[2] / an;
    /* estimated gravity direction (body) = R^T * (0,0,1) */
    float vx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    float vy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    float vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
    /* error = measured x estimated */
    float ex = my * vz - mz * vy;
    float ey = mz * vx - mx * vz;
    float ez = mx * vy - my * vx;
    a->bias[0] += AHRS_KI * ex * dt;
    a->bias[1] += AHRS_KI * ey * dt;
    a->bias[2] += AHRS_KI * ez * dt;
    gx += AHRS_KP * ex + a->bias[0];
    gy += AHRS_KP * ey + a->bias[1];
    gz += AHRS_KP * ez + a->bias[2];
  }

  float hw = 0.5f * dt;
  float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
  q[0] += (-q1 * gx - q2 * gy - q3 * gz) * hw;
  q[1] += ( q0 * gx + q2 * gz - q3 * gy) * hw;
  q[2] += ( q0 * gy - q1 * gz + q3 * gx) * hw;
  q[3] += ( q0 * gz + q1 * gy - q2 * gx) * hw;
  float n = 1.0f / sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  q[0] *= n; q[1] *= n; q[2] *= n; q[3] *= n;
  to_euler(a);
}
