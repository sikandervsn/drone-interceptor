/*
 * ESC outputs on TIM2 (32-bit, 144 MHz kernel clock), all four channels on one timer so every
 * motor pulse starts at the same instant.
 *   PA0 TIM2_CH1 -> M1 rear-right     PA1 TIM2_CH2 -> M2 front-right
 *   PA2 TIM2_CH3 -> M3 rear-left      PA3 TIM2_CH4 -> M4 front-left
 * PWM400:     1 MHz tick, 2500 us period, pulse 1000..2000 us.
 * OneShot125: 8 MHz tick, 500 us period (2 kHz), pulse 125..250 us (= PWM us / 8).
 */
#include "motors.h"
#include "config.h"
#include "board.h"
#include "main.h"

static TIM_HandleTypeDef htim2;

#if MOTOR_PROTOCOL == MOTOR_PROTOCOL_ONESHOT125
#define TICK_HZ   8000000u
#define PERIOD    4000u           /* 500 us at 8 MHz -> 2 kHz */
#define US_TO_TICKS(us) ((uint32_t)(us))     /* 1000..2000 "PWM us" -> 125..250 us real = 1000..2000 ticks */
#else
#define TICK_HZ   1000000u
#define PERIOD    2500u           /* 400 Hz */
#define US_TO_TICKS(us) ((uint32_t)(us))
#endif

void motors_init(void)
{
  __HAL_RCC_TIM2_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
  g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLDOWN; g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &g);

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = SYSCLK_HZ / TICK_HZ - 1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = PERIOD - 1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) Error_Handler();

  TIM_OC_InitTypeDef oc = {0};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = US_TO_TICKS(MOTOR_STOP_US);
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  const uint32_t ch[4] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };
  for (int i = 0; i < 4; i++) {
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &oc, ch[i]) != HAL_OK) Error_Handler();
    HAL_TIM_PWM_Start(&htim2, ch[i]);
  }
  motors_stop();
}

void motors_write_us(const uint16_t us[4])
{
  uint16_t v[4];
  for (int i = 0; i < 4; i++) {
    v[i] = us[i];
    if (v[i] < MOTOR_STOP_US) v[i] = MOTOR_STOP_US;
    if (v[i] > 2000u) v[i] = 2000u;
  }
  TIM2->CCR1 = US_TO_TICKS(v[0]);
  TIM2->CCR2 = US_TO_TICKS(v[1]);
  TIM2->CCR3 = US_TO_TICKS(v[2]);
  TIM2->CCR4 = US_TO_TICKS(v[3]);
}

void motors_stop(void)
{
  const uint16_t s[4] = { MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US };
  motors_write_us(s);
}

void motors_write_cmd(const float cmd[4])
{
  uint16_t us[4];
  for (int i = 0; i < 4; i++) {
    float c = cmd[i] < 0.0f ? 0.0f : (cmd[i] > 1.0f ? 1.0f : cmd[i]);
    us[i] = (uint16_t)(MOTOR_IDLE_US + c * (float)(MOTOR_MAX_US - MOTOR_IDLE_US) + 0.5f);
  }
  motors_write_us(us);
}
