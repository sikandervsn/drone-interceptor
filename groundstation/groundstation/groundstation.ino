/*
 * Ground station: ESP32 DevKit V1 + 2 analog joysticks + nRF24L01+ PA/LNA.
 * Library: "RF24" by TMRh20 (Arduino Library Manager).
 *
 * Mode 2 layout:
 *   Left  stick  Y = throttle, X = yaw        Left  button = KILL (disarm now)
 *   Right stick  Y = pitch,    X = roll       Right button = toggle ANGLE / ACRO (hold 1 s)
 *   ARM toggle switch (GPIO27 to GND = armed). Strongly recommended. Without it set USE_ARM_SWITCH 0
 *   and arm by holding BOTH stick buttons for 1.5 s with throttle at zero.
 *
 * Joysticks are spring-centred, so throttle defaults to INCREMENTAL: push up = throttle rises, centre = hold,
 * pull down = throttle falls. If you remove the throttle spring, set THROTTLE_ABSOLUTE 1.
 *
 * Serial monitor 115200: telemetry + commands:
 *   m1 / m2 / m3 / m4 = spin that motor slowly for 2 s (disarmed, throttle 0, PROPS OFF) - mapping check
 *   l = level-calibrate accelerometer (drone disarmed and level)
 *   t0 / t1 / t2 = start relay autotune on roll / pitch / yaw (TEST RIG ONLY), t = stop
 */
#include <SPI.h>
#include <RF24.h>
#include "protocol.h"

/* ---------------- pins ---------------- */
#define PIN_NRF_CE    4
#define PIN_NRF_CSN   5        /* VSPI: SCK 18, MISO 19, MOSI 23 */
#define PIN_LX        34       /* left  X  (yaw)      ADC1 */
#define PIN_LY        35       /* left  Y  (throttle) ADC1 */
#define PIN_RX        32       /* right X  (roll)     ADC1 */
#define PIN_RY        33       /* right Y  (pitch)    ADC1 */
#define PIN_LBTN      25       /* left  stick button (SW) */
#define PIN_RBTN      26       /* right stick button (SW) */
#define PIN_ARM       27       /* arm toggle switch to GND */
#define PIN_LED       2        /* on-board LED: link status */

/* ---------------- options ---------------- */
#define USE_ARM_SWITCH     1
#define THROTTLE_ABSOLUTE  0
#define THROTTLE_RATE      600.0f  /* incremental mode: units (of 1000) per second at full stick */
#define DEADBAND           0.06f
#define SEND_HZ            100
/* Flip an axis if it moves the wrong way (check with the serial monitor before connecting the drone) */
#define INV_LX false
#define INV_LY true                /* most modules read LOW when pushed UP */
#define INV_RX false
#define INV_RY true

RF24 radio(PIN_NRF_CE, PIN_NRF_CSN);

static int centre[4];
static float throttle = 0;          /* 0..1000 */
static bool acro = false, killed = false;
static uint8_t seq = 0, flags_extra = 0, tune_axis = 0;
static uint32_t ok_count = 0, fail_count = 0;
static telem_packet_t telem;
static uint32_t telem_ms = 0;

static int readAvg(int pin)
{
  int s = 0;
  for (int i = 0; i < 4; i++) s += analogRead(pin);
  return s / 4;
}

/* raw ADC -> -1..1 around the calibrated centre, with deadband */
static float axis(int pin, int idx, bool inv)
{
  int raw = readAvg(pin);
  float v = raw >= centre[idx] ? (float)(raw - centre[idx]) / (4095 - centre[idx])
                               : (float)(raw - centre[idx]) / centre[idx];
  if (inv) v = -v;
  if (fabsf(v) < DEADBAND) return 0;
  v = (v - copysignf(DEADBAND, v)) / (1.0f - DEADBAND);
  return constrain(v, -1.0f, 1.0f);
}

void setup()
{
  Serial.begin(115200);
  pinMode(PIN_LBTN, INPUT_PULLUP);
  pinMode(PIN_RBTN, INPUT_PULLUP);
  pinMode(PIN_ARM, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  delay(300);                       /* sticks must be untouched now: calibrate centres */
  const int pins[4] = { PIN_LX, PIN_LY, PIN_RX, PIN_RY };
  for (int i = 0; i < 4; i++) {
    long s = 0;
    for (int k = 0; k < 64; k++) s += analogRead(pins[i]);
    centre[i] = s / 64;
  }

  if (!radio.begin()) {
    Serial.println("nRF24 not responding - check wiring and 3.3 V supply (add 10-100 uF at the module)");
    while (1) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(100); }
  }
  radio.setChannel(RADIO_CHANNEL);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_HIGH);   /* PA_MAX on a PA/LNA module can brown out weak supplies; try HIGH first */
  radio.setCRCLength(RF24_CRC_16);
  radio.setAddressWidth(RADIO_ADDR_LEN);
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.setRetries(5, 2);           /* 1500 us delay (needed for ack payloads at 250 kbps), 2 retries */
  radio.openWritingPipe((const uint8_t *)RADIO_ADDR);
  radio.stopListening();

  Serial.printf("ground station ready. centres: %d %d %d %d\n", centre[0], centre[1], centre[2], centre[3]);
  if (USE_ARM_SWITCH && digitalRead(PIN_ARM) == LOW)
    Serial.println("WARNING: ARM switch is ON at power-up. The drone will not arm until you switch it OFF and ON.");
}

static uint32_t motortest_until = 0;

static void handleSerial()
{
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'm') {                     /* m1..m4: spin one motor slowly for 2 s (disarmed, PROPS OFF) */
      delay(5);
      int a = Serial.read();
      if (a >= '1' && a <= '4') { tune_axis = a - '0'; flags_extra = CTRL_FLAG_MOTORTEST; motortest_until = millis() + 2000;
        Serial.printf("motor test M%d for 2 s - check position and spin direction (docs/WIRING.md)\n", tune_axis); }
    }
    else if (c == 'l') { flags_extra = CTRL_FLAG_LEVELCAL; Serial.println("level calibration requested"); }
    else if (c == 't') {
      delay(5);
      int a = Serial.peek();
      if (a >= '0' && a <= '2') { Serial.read(); tune_axis = a - '0'; flags_extra = CTRL_FLAG_TUNE;
        Serial.printf("relay autotune axis %d (RIG ONLY)\n", tune_axis); }
      else { flags_extra = 0; Serial.println("autotune off"); }
    }
  }
}

void loop()
{
  static uint32_t next = 0, last_print = 0, both_held_since = 0, rbtn_since = 0, levelcal_until = 0;
  static bool soft_armed = false;
  uint32_t now = millis();
  if ((int32_t)(now - next) < 0) return;
  next = now + 1000 / SEND_HZ;
  const float dt = 1.0f / SEND_HZ;

  handleSerial();
  if ((flags_extra & CTRL_FLAG_MOTORTEST) && (int32_t)(now - motortest_until) > 0) { flags_extra = 0; tune_axis = 0; }
  if (flags_extra & CTRL_FLAG_LEVELCAL) {
    if (!levelcal_until) levelcal_until = now + 500;
    if ((int32_t)(now - levelcal_until) > 0) { flags_extra &= ~CTRL_FLAG_LEVELCAL; levelcal_until = 0; }
  }

  float yaw = axis(PIN_LX, 0, INV_LX);
  float ly  = axis(PIN_LY, 1, INV_LY);
  float roll = axis(PIN_RX, 2, INV_RX);
  float pitch = axis(PIN_RY, 3, INV_RY);
  bool lbtn = digitalRead(PIN_LBTN) == LOW, rbtn = digitalRead(PIN_RBTN) == LOW;

#if THROTTLE_ABSOLUTE
  throttle = (ly + 1.0f) * 500.0f;
#else
  throttle = constrain(throttle + ly * THROTTLE_RATE * dt, 0.0f, 1000.0f);
#endif

  /* ---- arming ---- */
  bool want_arm;
#if USE_ARM_SWITCH
  bool sw = digitalRead(PIN_ARM) == LOW;
  if (!sw) killed = false;                 /* switching off re-enables the next arm */
  if (lbtn) killed = true;                 /* kill button wins until the switch is cycled */
  want_arm = sw && !killed;
#else
  if (lbtn && rbtn && throttle < 1) {
    if (!both_held_since) both_held_since = now;
    if (now - both_held_since > 1500) soft_armed = true;
  } else both_held_since = 0;
  if (lbtn && !rbtn) soft_armed = false;   /* left button alone = kill */
  want_arm = soft_armed;
#endif
  if (!want_arm && !THROTTLE_ABSOLUTE) throttle = 0;

  /* right button held 1 s toggles angle/acro (only when not pressing the left one) */
  if (rbtn && !lbtn) {
    if (!rbtn_since) rbtn_since = now;
    if (rbtn_since != 1 && now - rbtn_since > 1000) { acro = !acro; rbtn_since = 1;
      Serial.println(acro ? "mode: ACRO (rate)" : "mode: ANGLE (self-level)"); }
  } else rbtn_since = 0;

  /* ---- packet ---- */
  ctrl_packet_t p;
  p.magic = CTRL_MAGIC;
  p.seq = seq++;
  p.throttle = (uint16_t)throttle;
  p.roll = (int16_t)(roll * 500);
  p.pitch = (int16_t)(pitch * 500);
  p.yaw = (int16_t)(yaw * 500);
  p.flags = (want_arm ? CTRL_FLAG_ARM : 0) | (acro ? CTRL_FLAG_ACRO : 0) | flags_extra;
  p.aux = tune_axis;
  p.check = proto_xor(&p, sizeof p - 1);

  if (radio.write(&p, sizeof p)) {
    ok_count++;
    while (radio.available()) {
      uint8_t n = radio.getDynamicPayloadSize();
      uint8_t buf[32];
      radio.read(buf, n);
      if (n == sizeof(telem_packet_t)) {
        telem_packet_t t;
        memcpy(&t, buf, sizeof t);
        if (t.magic == TELEM_MAGIC && t.check == proto_xor(&t, sizeof t - 1)) { telem = t; telem_ms = now; }
      }
    }
  } else fail_count++;

  bool link = now - telem_ms < 300;
  digitalWrite(PIN_LED, link ? HIGH : ((now / 100) & 1));

  if (now - last_print >= 250) {
    last_print = now;
    uint32_t tot = ok_count + fail_count;
    Serial.printf("thr %4u r %4d p %4d y %4d %s %s | link %3u%% | ", p.throttle, p.roll, p.pitch, p.yaw,
                  want_arm ? "ARM" : "---", acro ? "ACRO " : "ANGLE", tot ? (unsigned)(ok_count * 100 / tot) : 0);
    if (link)
      Serial.printf("drone: %s%s%s%s%s vbat %.2fV roll %.1f pitch %.1f loop %uus rx %u%%\n",
                    telem.state & TELEM_ARMED ? "ARMED " : "disarmed ",
                    telem.state & TELEM_FAILSAFE ? "FAILSAFE " : "",
                    telem.state & TELEM_ARM_BLOCKED ? "ARM-BLOCKED(throttle/tilt/batt) " : "",
                    telem.state & TELEM_LOW_BATT ? "LOW-BATT " : "",
                    telem.state & TELEM_TUNE_DONE ? "TUNE-DONE(see FC USB log) " : "",
                    telem.vbat_mv / 1000.0f, telem.roll_cd / 100.0f, telem.pitch_cd / 100.0f,
                    telem.loop_us, telem.link_pct);
    else
      Serial.println("drone: NO TELEMETRY");
    ok_count = fail_count = 0;
  }
}
