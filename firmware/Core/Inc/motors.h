#ifndef MOTORS_H
#define MOTORS_H
#include <stdint.h>

void motors_init(void);                 /* starts TIM2 with all outputs at MOTOR_STOP_US */
void motors_write_us(const uint16_t us[4]);
void motors_stop(void);
/* armed: 0..1 command -> MOTOR_IDLE_US..MOTOR_MAX_US */
void motors_write_cmd(const float cmd[4]);

#endif
