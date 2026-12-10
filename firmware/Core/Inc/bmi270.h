#ifndef BMI270_H
#define BMI270_H
#include <stdint.h>

typedef struct {
  float gyro_dps[3];   /* sensor axes */
  float acc_g[3];
} imu_raw_t;

/* Returns 0 on success, <0 on failure (see bmi270_last_error()). */
int bmi270_init(void);
int bmi270_read(imu_raw_t *out);
const char *bmi270_last_error(void);

#endif
