/*
 * Flight controller main loop. STM32G431CBU6 @ 144 MHz, 1 kHz control loop.
 *
 *   BMI270 --> gyro LPF/notch --> Mahony AHRS --> angle P --> rate PID --> mixer --> TIM2 PWM --> ESCs
 *                                                     ^             ^
 *   nRF24 ctrl packets (pilot sticks, arm, mode) -----+-------------+
 *
 * USB CDC: CSV log at 100 Hz (see tools/usb_logger.py). Open the port at 1200 baud to reboot into DFU
 * (only while disarmed).
 *
 * SAFETY: test with PROPS OFF until docs/TUNING.md says otherwise.
 */
#include "main.h"
#include "board.h"
#include "config.h"
#include "bmi270.h"
#include "nrf24.h"
#include "ahrs.h"
#include "filters.h"
#include "control.h"
#include "motors.h"
#include "protocol.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;
volatile int g_enter_bootloader;      /* set by USB CDC when the host opens the port at 1200 baud */

static IWDG_HandleTypeDef hiwdg;

typedef enum { ST_DISARMED, ST_ARMED, ST_FAILSAFE } fc_state_t;

/* ---------------- state ---------------- */
static ahrs_t ahrs;
static pt1_t gyro_lpf[3], acc_lpf[3];
static biquad_t gyro_notch[3];
static pidc_t pid_rate[3];
static relay_tune_t tune;
static float gyro_bias[3];
static float acc_trim[3];
static float gyro_f[3], acc_f[3];          /* filtered, body frame */
static float rate_sp[3], pid_out[3], motor_cmd[4];
static float vbat = 0.0f;
static int imu_ok, radio_ok;

static ctrl_packet_t rc;                   /* last valid packet */
static uint32_t rc_last_ms;
static uint8_t rc_count;                   /* packets in the current second */
static uint8_t link_pct;
static uint8_t prev_arm_flag = 1;          /* require an off->on edge to arm (no arming at power-up) */
static fc_state_t state = ST_DISARMED;
static uint8_t state_bits;
static float fs_throttle;
static uint32_t fs_start_ms, tilt_start_ms;
static uint32_t loop_us_max, loop_us_report;

/* ---------------- helpers ---------------- */
static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float stick(int16_t v)                 /* -500..500 -> -1..1 with expo */
{
  float x = clampf(v / 500.0f, -1.0f, 1.0f);
  return x * (1.0f - STICK_EXPO) + x * x * x * STICK_EXPO;
}

static void usb_print(const char *fmt, ...)
{
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof buf - 1) n = sizeof buf - 1;
  CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n);   /* non-blocking: drops the line if busy */
}

static void jump_to_bootloader(void)
{
  extern PCD_HandleTypeDef hpcd_USB_FS;
  const uint32_t sysmem = 0x1FFF0000;
  motors_stop();
  HAL_Delay(50);
  HAL_PCD_Stop(&hpcd_USB_FS);
  HAL_PCD_DeInit(&hpcd_USB_FS);
  HAL_Delay(300);
  __disable_irq();
  SysTick->CTRL = 0; SysTick->LOAD = 0; SysTick->VAL = 0;
  HAL_RCC_DeInit();
  for (int i = 0; i < 8; i++) { NVIC->ICER[i] = 0xFFFFFFFF; NVIC->ICPR[i] = 0xFFFFFFFF; }
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();
  __set_MSP(*(volatile uint32_t *)sysmem);
  __enable_irq();
  void (*boot)(void) = (void (*)(void))(*(volatile uint32_t *)(sysmem + 4));
  boot();
  while (1) {}
}

static void watchdog_init(void)
{
  /* LSI 32 kHz / 32 = 1 kHz tick, reload 100 -> 100 ms. A hung loop resets the MCU,
   * which drops the PWM outputs low -> ESCs see no signal and stop. */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
  hiwdg.Init.Reload = 100;
  HAL_IWDG_Init(&hiwdg);
}

static int read_imu_body(float gyro[3], float acc[3])
{
  imu_raw_t r;
  if (bmi270_read(&r) != 0) return -1;
  const float *g = r.gyro_dps, *a = r.acc_g;
  gyro[0] = IMU_TO_BODY_X(g[0], g[1], g[2]);
  gyro[1] = IMU_TO_BODY_Y(g[0], g[1], g[2]);
  gyro[2] = IMU_TO_BODY_Z(g[0], g[1], g[2]);
  acc[0] = IMU_TO_BODY_X(a[0], a[1], a[2]);
  acc[1] = IMU_TO_BODY_Y(a[0], a[1], a[2]);
  acc[2] = IMU_TO_BODY_Z(a[0], a[1], a[2]);
  return 0;
}

/* Average the gyro while the frame is still. Retries until the variance is low (nobody touching it). */
static void calibrate_gyro(void)
{
  for (;;) {
    float sum[3] = {0}, sq[3] = {0}, g[3], a[3];
    const int n = 1000;
    for (int i = 0; i < n; i++) {
      if (read_imu_body(g, a) != 0) { i--; HAL_Delay(1); continue; }
      for (int k = 0; k < 3; k++) { sum[k] += g[k]; sq[k] += g[k] * g[k]; }
      HAL_IWDG_Refresh(&hiwdg);
      HAL_Delay(1);
      led((i / 50) & 1);
    }
    float var = 0;
    for (int k = 0; k < 3; k++) {
      gyro_bias[k] = sum[k] / n;
      var += sq[k] / n - gyro_bias[k] * gyro_bias[k];
    }
    if (var < 0.5f) break;                   /* dps^2: moved during calibration -> repeat */
    usb_print("# gyro cal: moved (var %.2f), retrying\r\n", (double)var);
  }
}

static float read_vbat(void)
{
  HAL_ADC_Start(&hadc1);
  if (HAL_ADC_PollForConversion(&hadc1, 1) != HAL_OK) return vbat;
  uint32_t raw = HAL_ADC_GetValue(&hadc1);
  return raw * (3.3f / 4095.0f) * VBAT_DIVIDER * VBAT_CAL;
}

/* ---------------- radio ---------------- */
static void radio_task(uint32_t now_ms)
{
  uint8_t buf[32];
  int n;
  while ((n = nrf24_poll(buf, sizeof buf)) > 0) {
    if (n != sizeof(ctrl_packet_t)) continue;
    ctrl_packet_t p;
    memcpy(&p, buf, sizeof p);
    if (p.magic != CTRL_MAGIC || p.check != proto_xor(&p, sizeof p - 1)) continue;
    rc = p;
    rc_last_ms = now_ms;
    rc_count++;

    telem_packet_t t = {0};
    t.magic = TELEM_MAGIC;
    t.state = state_bits;
    t.vbat_mv = (uint16_t)(vbat * 1000.0f);
    t.roll_cd = (int16_t)(ahrs.roll * 100.0f);
    t.pitch_cd = (int16_t)(ahrs.pitch * 100.0f);
    t.yaw_cd = (int16_t)(ahrs.yaw * 100.0f);
    t.loop_us = (uint16_t)loop_us_report;
    t.link_pct = link_pct;
    t.check = proto_xor(&t, sizeof t - 1);
    nrf24_queue_ack(&t, sizeof t);
  }
}

/* ---------------- arming / failsafe state machine ---------------- */
static int arm_checks_ok(void)
{
  if (!imu_ok) return 0;
  if (rc.throttle > ARM_MAX_THROTTLE) return 0;
  if (fabsf(ahrs.roll) > ARM_MAX_TILT_DEG || fabsf(ahrs.pitch) > ARM_MAX_TILT_DEG) return 0;
  if (vbat > VBAT_PRESENT_V && vbat < VBAT_MIN_ARM_V) return 0;
  return 1;
}

static void reset_controllers(void)
{
  for (int i = 0; i < 3; i++) pid_reset(&pid_rate[i]);
  tune.active = 0;
}

static void state_task(uint32_t now_ms)
{
  int link = rc_last_ms != 0 && (now_ms - rc_last_ms) < FAILSAFE_TIMEOUT_MS;
  int arm_flag = link && (rc.flags & CTRL_FLAG_ARM);

  state_bits &= ~TELEM_ARM_BLOCKED;
  switch (state) {
  case ST_DISARMED:
    if (arm_flag && !prev_arm_flag) {
      if (arm_checks_ok()) { state = ST_ARMED; reset_controllers(); ahrs.yaw = 0; }
    }
    if (arm_flag && state == ST_DISARMED) state_bits |= TELEM_ARM_BLOCKED;
    break;
  case ST_ARMED:
    if (!link) { state = ST_FAILSAFE; fs_start_ms = now_ms; fs_throttle = rc.throttle / 1000.0f; break; }
    if (!arm_flag) { state = ST_DISARMED; break; }
    /* crash detection (angle mode only) */
    if (!(rc.flags & CTRL_FLAG_ACRO) && (fabsf(ahrs.roll) > CRASH_TILT_DEG || fabsf(ahrs.pitch) > CRASH_TILT_DEG)) {
      if (tilt_start_ms == 0) tilt_start_ms = now_ms;
      else if (now_ms - tilt_start_ms > CRASH_TIME_MS) { state = ST_DISARMED; tilt_start_ms = 0; }
    } else tilt_start_ms = 0;
    break;
  case ST_FAILSAFE:
    if (link) { state = arm_flag ? ST_ARMED : ST_DISARMED; break; }
    if (now_ms - fs_start_ms > FAILSAFE_DISARM_MS || fs_throttle <= 0.0f) state = ST_DISARMED;
    break;
  }
  if (link) prev_arm_flag = (uint8_t)arm_flag;
  else prev_arm_flag = 1;                     /* after a link loss the pilot must toggle arm again */

  state_bits &= TELEM_ARM_BLOCKED | TELEM_TUNE_DONE;
  if (state == ST_ARMED) state_bits |= TELEM_ARMED;
  if (state == ST_FAILSAFE) state_bits |= TELEM_ARMED | TELEM_FAILSAFE;
  if (!imu_ok) state_bits |= TELEM_IMU_FAIL;
  if (vbat > VBAT_PRESENT_V && vbat < VBAT_WARN_V) state_bits |= TELEM_LOW_BATT;
  if (tune.active) state_bits |= TELEM_TUNING;
}

/* ---------------- control ---------------- */
static void control_task(float dt, uint32_t now_us)
{
  if (state == ST_DISARMED) {
    uint16_t us[4] = { MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US };
    /* motor test: one motor, slow, only with a fresh link, arm flag off and throttle at zero */
    if ((rc.flags & CTRL_FLAG_MOTORTEST) && !(rc.flags & CTRL_FLAG_ARM) && rc.throttle == 0 &&
        HAL_GetTick() - rc_last_ms < 100 && rc.aux >= 1 && rc.aux <= 4)
      us[rc.aux - 1] = MOTOR_TEST_US;
    motors_write_us(us);
    reset_controllers();
    for (int i = 0; i < 4; i++) motor_cmd[i] = 0;
    return;
  }

  float thr;
  int acro = (rc.flags & CTRL_FLAG_ACRO) != 0;
  float sp_roll = 0, sp_pitch = 0, sp_yaw_rate = 0;
  if (state == ST_FAILSAFE) {
    fs_throttle -= FAILSAFE_DESCEND_PER_S * dt;
    thr = clampf(fs_throttle, 0.0f, 1.0f);
    acro = 0;
  } else {
    thr = clampf(rc.throttle / 1000.0f, 0.0f, 1.0f);
    sp_roll = stick(rc.roll);
    sp_pitch = stick(rc.pitch);
    sp_yaw_rate = stick(rc.yaw) * MAX_RATE_YAW_DPS;
  }

  if (acro) {
    rate_sp[0] = sp_roll * MAX_RATE_RP_DPS;
    rate_sp[1] = sp_pitch * MAX_RATE_RP_DPS;
  } else {
    float ang_sp_r = sp_roll * MAX_ANGLE_DEG, ang_sp_p = sp_pitch * MAX_ANGLE_DEG;
    rate_sp[0] = clampf(ANGLE_KP * (ang_sp_r - ahrs.roll), -ANGLE_MAX_RATE_DPS, ANGLE_MAX_RATE_DPS);
    rate_sp[1] = clampf(ANGLE_KP * (ang_sp_p - ahrs.pitch), -ANGLE_MAX_RATE_DPS, ANGLE_MAX_RATE_DPS);
  }
  rate_sp[2] = sp_yaw_rate;

  float tpa = 1.0f;
  if (thr > TPA_BREAKPOINT) tpa = 1.0f - TPA_RATE * (thr - TPA_BREAKPOINT) / (1.0f - TPA_BREAKPOINT);
  int integrate = thr > I_TERM_MIN_THROTTLE;

  for (int i = 0; i < 3; i++) pid_out[i] = pid_update(&pid_rate[i], rate_sp[i], gyro_f[i], dt, tpa, integrate);

  /* relay autotune: replaces the PID on one axis while the TUNE flag is held (rig only) */
  if ((rc.flags & CTRL_FLAG_TUNE) && state == ST_ARMED) {
    int axis = rc.aux < 3 ? rc.aux : 0;
    if (!tune.active && !tune.done) { tune_start(&tune, axis, now_us); state_bits &= ~TELEM_TUNE_DONE; }
    if (tune.active) pid_out[tune.axis] = tune_update(&tune, gyro_f[tune.axis], now_us);
    if (tune.done) state_bits |= TELEM_TUNE_DONE;
  } else if (!(rc.flags & CTRL_FLAG_TUNE)) {
    tune.done = 0;
  }

#if VBAT_COMPENSATION
  if (vbat > VBAT_PRESENT_V) {
    float k = clampf(VBAT_NOMINAL_V / vbat, 0.8f, 1.3f);
    for (int i = 0; i < 3; i++) pid_out[i] *= k;
  }
#endif

  mixer_quadx(thr, pid_out[0], pid_out[1], pid_out[2], motor_cmd);
  motors_write_cmd(motor_cmd);
}

/* ---------------- main ---------------- */
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  board_init();
  motors_init();                 /* ESCs see a valid 1000 us "stop" signal as early as possible */
  MX_USB_Device_Init();

#if ESC_CALIBRATION
  /* ESC throttle-range calibration (PROPS OFF): max until KEY pressed, then min forever. */
  {
    const uint16_t hi[4] = { 2000, 2000, 2000, 2000 };
    motors_write_us(hi);
    /* wait for the button level to change (works whichever way the board wires it), debounced */
    GPIO_PinState idle = HAL_GPIO_ReadPin(KEY_PORT, KEY_PIN);
    uint32_t changed_since = 0;
    for (;;) {
      led((HAL_GetTick() / 100) & 1);
      if (HAL_GPIO_ReadPin(KEY_PORT, KEY_PIN) != idle) {
        if (!changed_since) changed_since = HAL_GetTick();
        else if (HAL_GetTick() - changed_since > 50) break;
      } else changed_since = 0;
    }
    motors_stop();
    while (1) { led((HAL_GetTick() / 1000) & 1); }
  }
#endif
  watchdog_init();

  const float dt = 1.0f / LOOP_HZ;
  for (int i = 0; i < 3; i++) {
    pt1_init(&gyro_lpf[i], GYRO_LPF_HZ, dt);
    pt1_init(&acc_lpf[i], ACC_LPF_HZ, dt);
    if (GYRO_NOTCH_HZ > 0.0f) biquad_notch_init(&gyro_notch[i], GYRO_NOTCH_HZ, GYRO_NOTCH_Q, dt);
  }
  pid_init(&pid_rate[0], RATE_RP_KP, RATE_RP_KI, RATE_RP_KD, RATE_RP_KFF, dt);
  pid_init(&pid_rate[1], RATE_RP_KP, RATE_RP_KI, RATE_RP_KD, RATE_RP_KFF, dt);
  pid_init(&pid_rate[2], RATE_YAW_KP, RATE_YAW_KI, RATE_YAW_KD, RATE_YAW_KFF, dt);
  ahrs_init(&ahrs);

  for (int tries = 0; tries < 5 && !imu_ok; tries++) {
    imu_ok = bmi270_init() == 0;
    HAL_IWDG_Refresh(&hiwdg);
    if (!imu_ok) HAL_Delay(50);
  }
  radio_ok = nrf24_init() == 0;

  if (imu_ok) {
    calibrate_gyro();
    float g[3], a[3];
    if (read_imu_body(g, a) == 0) {
      ahrs_seed(&ahrs, a);
      for (int i = 0; i < 3; i++) acc_lpf[i].y = a[i];
    }
  }
  vbat = read_vbat();

  uint32_t next_us = micros();
  uint32_t last_ms_1s = HAL_GetTick(), last_log_ms = 0, last_vbat_ms = 0;

  while (1) {
    /* ---- wait for the next 1 ms slot ---- */
    while ((int32_t)(micros() - next_us) < 0) {}
    uint32_t t0 = micros();
    next_us += 1000000u / LOOP_HZ;
    if ((int32_t)(t0 - next_us) > 5000) next_us = t0;   /* fell far behind (USB enumeration etc.) */
    uint32_t now_ms = HAL_GetTick();
    HAL_IWDG_Refresh(&hiwdg);

    /* ---- sensors ---- */
    float g[3], a[3];
    if (imu_ok && read_imu_body(g, a) == 0) {
      for (int i = 0; i < 3; i++) {
        float x = g[i] - gyro_bias[i];
        if (GYRO_NOTCH_HZ > 0.0f) x = biquad_apply(&gyro_notch[i], x);
        gyro_f[i] = pt1_apply(&gyro_lpf[i], x);
        acc_f[i] = pt1_apply(&acc_lpf[i], a[i] - acc_trim[i]);
      }
      ahrs_update(&ahrs, gyro_f, acc_f, dt);
    } else if (imu_ok) {
      imu_ok = 0;                 /* IMU lost: disarm immediately (no attitude = no control) */
      state = ST_DISARMED;
    }

    if (radio_ok) radio_task(now_ms);
    state_task(now_ms);
    control_task(dt, t0);

    /* ---- slow tasks ---- */
    if (now_ms - last_vbat_ms >= 10) {
      last_vbat_ms = now_ms;
      float v = read_vbat();
      vbat = vbat < 1.0f ? v : vbat + 0.05f * (v - vbat);
    }

    /* level calibration: hold the drone level, disarmed, set the LEVELCAL flag for a moment */
    if (state == ST_DISARMED && (rc.flags & CTRL_FLAG_LEVELCAL) && now_ms - rc_last_ms < 100) {
      acc_trim[0] = acc_f[0] + acc_trim[0];
      acc_trim[1] = acc_f[1] + acc_trim[1];
      ahrs_seed(&ahrs, (float[]){0.0f, 0.0f, -1.0f});
    }

    if (now_ms - last_ms_1s >= 1000) {
      last_ms_1s = now_ms;
      link_pct = rc_count > 100 ? 100 : rc_count;
      rc_count = 0;
      loop_us_report = loop_us_max;
      loop_us_max = 0;
      if (tune.done)
        usb_print("# autotune axis %d: Ku=%.5f Tu=%.4f s -> kp=%.6f ki=%.6f kd=%.7f\r\n", tune.axis,
                  (double)tune.ku, (double)tune.tu, (double)tune.kp, (double)tune.ki, (double)tune.kd);
      if (!imu_ok) usb_print("# IMU: %s\r\n", bmi270_last_error());
      if (!radio_ok) usb_print("# nRF24 not answering: check SPI2 wiring / 3.3 V supply\r\n");
    }

    if (now_ms - last_log_ms >= 1000u / USB_LOG_HZ) {
      last_log_ms = now_ms;
      /* t_ms,state,thr,roll,pitch,yaw,sp_r,sp_p,sp_y,gx,gy,gz,out_r,out_p,out_y,m1,m2,m3,m4,vbat,link,loop_us */
      usb_print("%lu,%d,%u,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.2f,%u,%lu\r\n",
                (unsigned long)now_ms, (int)state, rc.throttle,
                (double)ahrs.roll, (double)ahrs.pitch, (double)ahrs.yaw,
                (double)rate_sp[0], (double)rate_sp[1], (double)rate_sp[2],
                (double)gyro_f[0], (double)gyro_f[1], (double)gyro_f[2],
                (double)pid_out[0], (double)pid_out[1], (double)pid_out[2],
                (double)motor_cmd[0], (double)motor_cmd[1], (double)motor_cmd[2], (double)motor_cmd[3],
                (double)vbat, link_pct, (unsigned long)loop_us_report);
    }

    /* LED: solid = armed, slow blink = ready, fast blink = error (IMU/radio) */
    int blink_ms = (!imu_ok || !radio_ok) ? 100 : 500;
    led(state != ST_DISARMED ? 1 : ((now_ms / blink_ms) & 1));
    buzzer((state_bits & TELEM_LOW_BATT) && ((now_ms / 250) & 1));

    if (g_enter_bootloader && state == ST_DISARMED) jump_to_bootloader();
    g_enter_bootloader = 0;

    uint32_t el = micros() - t0;
    if (el > loop_us_max) loop_us_max = el;
  }
}

/* 144 MHz from HSI16 (no crystal needed). USB runs from HSI48 + CRS (see usb_device.c). */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  osc.HSIState = RCC_HSI_ON;
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  osc.PLL.PLLM = RCC_PLLM_DIV4;
  osc.PLL.PLLN = 72;
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = RCC_PLLQ_DIV2;
  osc.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV1;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
  /* Outputs go low (no pulses) -> ESCs stop. */
  TIM2->CCR1 = TIM2->CCR2 = TIM2->CCR3 = TIM2->CCR4 = 0;
  __disable_irq();
  while (1) {}
}
