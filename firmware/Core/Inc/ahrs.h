#ifndef AHRS_H
#define AHRS_H

/* Mahony nonlinear complementary filter on the quaternion (body FRD, world NED). */
typedef struct {
  float q[4];            /* w x y z */
  float bias[3];         /* integral term, rad/s */
  float roll, pitch, yaw; /* degrees */
} ahrs_t;

void ahrs_init(ahrs_t *a);
/* Seed the attitude from one accelerometer sample so it starts level-correct. */
void ahrs_seed(ahrs_t *a, const float acc_g[3]);
void ahrs_update(ahrs_t *a, const float gyro_dps[3], const float acc_g[3], float dt);

#endif
