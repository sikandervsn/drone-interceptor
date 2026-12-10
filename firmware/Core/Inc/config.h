/*
 * Every tunable and every pin choice lives here. Change, rebuild, reflash.
 * Sign conventions (body frame, FRD):  +X forward, +Y right, +Z down.
 *   roll  + = right side down      pitch + = nose up      yaw + = nose turns right (CW from above)
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------------- Loop ---------------- */
#define LOOP_HZ               1000u
#define SYSCLK_HZ             144000000u

/* ---------------- IMU ---------------- */
/* 0 = BMI270 on I2C1 (PA15 SCL, PB7 SDA). Default: the 4-pin breakout (VCC/GND/SCL/SDA) is I2C-only.
 *     400 kHz, a 12-byte read takes ~350 us, which fits the 1 kHz loop.
 * 1 = BMI270 on SPI1 (PA5 SCK, PA6 MISO, PA7 MOSI, PA4 CS) for a breakout that exposes CS and SDO */
#define IMU_USE_SPI           0

/* How the BMI270 breakout is mounted. Sensor axes -> body axes (FRD).
 * Default: breakout flat, component side up, its X arrow pointing to the FRONT of the drone.
 * BMI270 is right-handed with Z up, so body = (sx, -sy, -sz).
 * If you mount it rotated, change these three lines (see docs/WIRING.md, "IMU orientation"). */
#define IMU_TO_BODY_X(sx, sy, sz)   ( (sx))
#define IMU_TO_BODY_Y(sx, sy, sz)   (-(sy))
#define IMU_TO_BODY_Z(sx, sy, sz)   (-(sz))

/* ---------------- Filters ---------------- */
#define GYRO_LPF_HZ           90.0f   /* PT1 on gyro (props are 2-blade 6": low noise freq) */
#define DTERM_LPF_HZ          60.0f   /* PT1 on the D term */
#define GYRO_NOTCH_HZ         0.0f    /* 0 = off. Set after reading a noise log (tools/analyze_log.py) */
#define GYRO_NOTCH_Q          3.0f
#define ACC_LPF_HZ            10.0f

/* ---------------- Attitude estimator (Mahony) ---------------- */
#define AHRS_KP               0.6f    /* accel correction strength */
#define AHRS_KI               0.005f  /* gyro bias learning */
#define AHRS_ACC_TRUST_G      0.15f   /* ignore accel when |a| differs from 1 g by more than this */

/* ---------------- Pilot rates ---------------- */
#define MAX_ANGLE_DEG         30.0f   /* angle mode tilt limit */
#define MAX_RATE_RP_DPS       300.0f  /* acro mode roll/pitch */
#define MAX_RATE_YAW_DPS      150.0f
#define STICK_EXPO            0.3f

/* ---------------- Controller gains ----------------
 * Outer loop: angle error (deg) -> rate setpoint (deg/s).
 * Inner loop: rate error (deg/s) -> motor command (fraction of full throttle range).
 * These are conservative STARTING values for ~0.9-1.0 kg, A2212 2200KV, 6x4 props, 3S. Tune on a rig. */
#define ANGLE_KP              4.0f
#define ANGLE_MAX_RATE_DPS    150.0f

#define RATE_RP_KP            0.0010f
#define RATE_RP_KI            0.0015f
#define RATE_RP_KD            0.000020f
#define RATE_RP_KFF           0.0002f   /* feed-forward on setpoint */
#define RATE_YAW_KP           0.0025f
#define RATE_YAW_KI           0.0020f
#define RATE_YAW_KD           0.0f
#define RATE_YAW_KFF          0.0f
#define RATE_I_LIMIT          0.20f     /* anti-windup clamp (fraction) */
#define RATE_OUT_LIMIT        0.40f

#define TPA_BREAKPOINT        0.60f     /* above this throttle, P and D shrink ... */
#define TPA_RATE              0.30f     /* ... by up to 30 % at full throttle */
#define I_TERM_MIN_THROTTLE   0.15f     /* don't integrate while sitting on the ground */
#define VBAT_COMPENSATION     1         /* scale PID output by 11.1 V / vbat */

/* ---------------- Motors / ESC ----------------
 * Generic 40 A ESCs accept 50-490 Hz standard PWM. OneShot125 only if your ESC firmware is
 * SimonK or BLHeli (check its manual). PWM 400 Hz works with every ESC. */
#define MOTOR_PROTOCOL_PWM400    0
#define MOTOR_PROTOCOL_ONESHOT125 1
#define MOTOR_PROTOCOL        MOTOR_PROTOCOL_PWM400

#define MOTOR_STOP_US         1000u   /* disarmed */
#define MOTOR_IDLE_US         1080u   /* armed, throttle at zero: props spin slowly */
#define MOTOR_MAX_US          1900u   /* A2212 2200KV on 6" props runs hot at 100 %: cap ~90 % */
#define MOTOR_TEST_US         1150u   /* motor-direction test pulse (props OFF) */

/* 1 = ESC throttle-range calibration build: outputs 2000 us on all motors until the board's
 * KEY button (PC13) is pressed, then 1000 us. PROPS OFF. See docs/TUNING.md step 3. Set back to 0! */
#define ESC_CALIBRATION       0

/* ---------------- Battery (3S) ---------------- */
/* Divider: VBAT -- 10k --+-- 2.2k -- GND, junction to PB1 (ADC1_IN12). */
#define VBAT_DIVIDER          ((10.0f + 2.2f) / 2.2f)
#define VBAT_CAL              1.000f  /* adjust after comparing with a multimeter */
#define VBAT_NOMINAL_V        11.1f
#define VBAT_WARN_V           10.5f   /* 3.5 V/cell under load */
#define VBAT_MIN_ARM_V        10.8f   /* refuse to arm below this (but 0 = USB-only bench, allowed) */
#define VBAT_PRESENT_V        6.0f

/* ---------------- Safety ---------------- */
#define ARM_MAX_THROTTLE      50u     /* of 1000: throttle must be low to arm */
#define ARM_MAX_TILT_DEG      25.0f
#define FAILSAFE_TIMEOUT_MS   200u    /* no packet for this long -> failsafe (self-level, descend) */
#define FAILSAFE_DESCEND_PER_S 0.10f  /* throttle fraction lost per second during failsafe */
#define FAILSAFE_DISARM_MS    6000u   /* failsafe this long -> motors off */
#define CRASH_TILT_DEG        75.0f   /* angle mode: tilted past this for ... */
#define CRASH_TIME_MS         400u    /* ... this long -> disarm */

/* ---------------- Relay autotune (rig only) ---------------- */
#define TUNE_RELAY_AMP        0.06f   /* +- motor fraction applied by the relay */
#define TUNE_HYST_DPS         5.0f
#define TUNE_CYCLES           8u

/* ---------------- Logging over USB ---------------- */
#define USB_LOG_HZ            100u

#endif
