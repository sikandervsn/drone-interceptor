/*
 * Radio protocol shared by the ground station (ESP32, Arduino) and the flight controller (STM32).
 * The firmware Makefile includes this exact file, so there is only one copy.
 *
 * Link: nRF24L01+ PA/LNA, 250 kbps, CRC16, auto-ack, dynamic payloads, ack payloads.
 * Ground station = PTX (sends ctrl_packet_t at 100 Hz).
 * Drone          = PRX (replies with telem_packet_t inside the auto-ack).
 * Both sides are little-endian, structs are packed.
 */
#ifndef DRONE_PROTOCOL_H
#define DRONE_PROTOCOL_H
#include <stdint.h>

#define RADIO_CHANNEL      108            /* 2508 MHz, above most Wi-Fi channels */
#define RADIO_ADDR         "CUBA1"        /* 5-byte pipe address (change to pair your own drone) */
#define RADIO_ADDR_LEN     5

#define CTRL_MAGIC         0xC5
#define TELEM_MAGIC        0xA7

/* ctrl flags */
#define CTRL_FLAG_ARM      0x01  /* 1 = pilot wants motors armed            */
#define CTRL_FLAG_ACRO     0x02  /* 1 = rate (acro) mode, 0 = angle (self-level) */
#define CTRL_FLAG_TUNE     0x04  /* 1 = run relay autotune (test rig only!)  */
#define CTRL_FLAG_LEVELCAL 0x08  /* 1 = capture accelerometer level trim (disarmed only) */
#define CTRL_FLAG_MOTORTEST 0x10 /* 1 = spin motor <aux> (1..4) slowly. Disarmed only. PROPS OFF. */

/* aux: relay autotune axis (0 roll, 1 pitch, 2 yaw), or motor number 1..4 for the motor test */

typedef struct __attribute__((packed)) {
  uint8_t  magic;      /* CTRL_MAGIC */
  uint8_t  seq;        /* increments every packet, used for link-quality */
  uint16_t throttle;   /* 0 .. 1000 */
  int16_t  roll;       /* -500 .. 500, + = roll right  */
  int16_t  pitch;      /* -500 .. 500, + = nose UP (stick pulled back) */
  int16_t  yaw;        /* -500 .. 500, + = yaw right (nose clockwise seen from above) */
  uint8_t  flags;      /* CTRL_FLAG_* */
  uint8_t  aux;
  uint8_t  check;      /* XOR of all previous bytes */
} ctrl_packet_t;

/* telem state bits */
#define TELEM_ARMED        0x01
#define TELEM_FAILSAFE     0x02
#define TELEM_IMU_FAIL     0x04
#define TELEM_LOW_BATT     0x08
#define TELEM_ARM_BLOCKED  0x10  /* arm requested but refused (throttle up, tilted, no gyro cal...) */
#define TELEM_TUNING       0x20
#define TELEM_TUNE_DONE    0x40

typedef struct __attribute__((packed)) {
  uint8_t  magic;      /* TELEM_MAGIC */
  uint8_t  state;      /* TELEM_* bits */
  uint16_t vbat_mv;
  int16_t  roll_cd;    /* centidegrees */
  int16_t  pitch_cd;
  int16_t  yaw_cd;
  uint16_t loop_us;    /* worst loop time in the last second */
  uint8_t  link_pct;   /* packets received in the last second, % of 100 */
  uint8_t  check;
} telem_packet_t;

static inline uint8_t proto_xor(const void *p, uint8_t len_without_check)
{
  const uint8_t *b = (const uint8_t *)p;
  uint8_t x = 0;
  for (uint8_t i = 0; i < len_without_check; i++) x ^= b[i];
  return x;
}

#endif
