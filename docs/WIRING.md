# Wiring

> **Props OFF** for every step until `docs/TUNING.md` says otherwise. A 6" prop on a 2200KV motor
> at 3S will cut you badly.

Everything here matches `firmware/Core/Inc/board.h` and `groundstation/groundstation/groundstation.ino`.

---

## 1. Drone: power

```
 3S 2200 mAh LiPo (XT60)
        │
        ├──[ 470–1000 µF / 25 V low-ESR cap across + and − ]  (soaks up ESC voltage spikes)
        │
   ┌────┴──────── power distribution (PDB or wiring harness, 14 AWG) ─────────┐
   │                 │                 │                 │                    │
 ESC1 (M1)         ESC2 (M2)         ESC3 (M3)         ESC4 (M4)        VBAT divider
 thick +/−         thick +/−         thick +/−         thick +/−        (to PB1, below)
   │
   └─ BEC 5 V (red servo wire) ──►|── FC 5V pin       ◄── ONLY ESC1's red wire is connected.
                        1N5819 Schottky                   Pull the red pin out of ESC2–4's connectors
                        (stops USB back-feeding the BEC)  and tape it back.
```

* **Use only one 5 V source.** Four BECs in parallel fight each other and get hot.
* If your ESCs are **OPTO** (no BEC, no red wire output), or the BEC is noisy, use a small 5 V buck converter
  (MP1584 / LM2596 module set to 5.0 V) from the battery to the FC 5V pin instead. That's also the cleaner option.
* All grounds are common: battery −, ESC signal grounds, FC GND, IMU GND, nRF GND.

### Battery voltage sense (3S → PB1)

```
 VBAT+ ──[ 10 kΩ ]──┬──[ 2.2 kΩ ]── GND
                    │
                    ├──── PB1 (ADC1_IN12)
                    └──[ 100 nF ]── GND
```
At 12.6 V (full) PB1 sees 2.27 V, safely below 3.3 V. Afterwards, compare the logged `vbat` with a multimeter and adjust `VBAT_CAL`.

---

## 2. Drone: motors and ESCs (motor mapping)

### Motor positions and spin directions, **top view, front at the top**

```
                         FRONT
                           ▲
        M4  front-left            M2  front-right
          CW  ↻                      ↺  CCW
           PA3 (TIM2_CH4)          PA1 (TIM2_CH2)
               ╲                    ╱
                ╲     ┌──────┐     ╱
                 ╲────│  FC  │────╱        IMU arrow (X) → FRONT
                 ╱────│      │────╲
                ╱     └──────┘     ╲
               ╱                    ╲
           PA2 (TIM2_CH3)          PA0 (TIM2_CH1)
          CCW  ↺                     ↻  CW
        M3  rear-left              M1  rear-right
                           REAR
```

| Motor | Position | Spin (seen from above) | Prop | STM32 pin | Timer |
|---|---|---|---|---|---|
| **M1** | rear-right | **CW** ↻ | 6045**R** (CW, "R"/pusher) | **PA0** | TIM2_CH1 |
| **M2** | front-right | **CCW** ↺ | 6045 (normal) | **PA1** | TIM2_CH2 |
| **M3** | rear-left | **CCW** ↺ | 6045 (normal) | **PA2** | TIM2_CH3 |
| **M4** | front-left | **CW** ↻ | 6045**R** (CW) | **PA3** | TIM2_CH4 |

This is the standard Betaflight "Quad X, props-in" layout: the front blades move inward toward the
front of the nose. It's also what the mixer in `control.c` assumes, and `firmware/test/sim_test.c` checks
that the mixer raises the correct motors for each axis.

### Which edge leads

The **thick, rounded edge** of the blade leads in the direction of rotation, and the prop must blow air
**down**. A CW motor needs a CW prop (marked "R"). The wrong prop on a motor gives almost no lift, and the
drone flips the instant it lifts off.

### ESC connections

| ESC wire | Goes to |
|---|---|
| Thick red/black | Battery + / − (PDB) |
| 3 motor wires | Motor (any order at first; see the direction check below) |
| Signal (white/yellow/orange) | FC pin for that motor (PA0–PA3) |
| Signal ground (black/brown) | FC GND (**all four**, even when the red wire is unused) |
| BEC red (+5 V) | ESC1 only → FC 5V via the Schottky diode; others disconnected |

3.3 V PWM from the STM32 is enough for practically every ESC (logic threshold ~1.5–2 V).

### Setting each motor's direction (generic ESCs have no software reversal)

1. Props off. Flash the firmware, power the drone from the battery, run the ground station.
2. In the ground station serial monitor type `m1` and Enter. **Only M1 (rear-right) should spin**, slowly, for 2 s.
   * If a different motor spins, its signal wire is on the wrong pin. Fix the wiring, not the code.
3. Hold a strip of paper or tape near the bell. Check the spin matches the table (M1 = CW from above).
   * If it's wrong: **swap any two of the three motor wires** between that ESC and the motor.
4. Repeat with `m2`, `m3`, `m4`.

### Prop nuts

A2212 kits usually have right-hand threaded prop adapters on all motors. On the **CW** motors (M1, M4)
motor acceleration tends to *loosen* a right-hand nut. Tighten firmly, use thread-locker or nylon-insert
nuts, and check them before every flight.

---

## 3. Drone: BMI270 IMU, I²C (4-pin breakout: VCC, GND, SCL, SDA)

The firmware default is `IMU_USE_SPI 0` (I²C1 at 400 kHz). It's the same wiring your `bmi270_test` used.

| BMI270 breakout pin | STM32 pin | Note |
|---|---|---|
| VCC | **3V3** | |
| GND | **GND** | |
| SCL | **PA15** | I2C1_SCL |
| SDA | **PB7** | I2C1_SDA |

* The breakout has its own pull-up resistors, so no extra resistors are needed. The firmware finds the
  address (0x68 or 0x69) automatically.
* A 12-byte read takes ~350 µs at 400 kHz, which fits the 1 ms loop. I²C is more sensitive to noise than SPI,
  so keep **wires under 10 cm**, twist SCL and SDA each with a GND wire, and route them **away from ESC
  and battery leads**.
* **Board with CS and SDO pins?** Use SPI instead (faster, more noise-immune): SCL → PA5, SDA → PA7,
  SDO → PA6, CS → PA4, then set `IMU_USE_SPI 1`.

### IMU mounting and orientation

* Mount it near the **centre of the frame** (the CG), on a soft foam pad or 4 small rubber grommets.
  Vibration is the #1 cause of a drone that won't hold level.
* **Default orientation:** breakout flat, chip side up, the **X arrow on the board pointing to the FRONT**.
  The firmware converts to body axes as `body = (x, −y, −z)`.
* Mounted another way? Edit `IMU_TO_BODY_X/Y/Z` in `config.h`. Examples:
  * X arrow pointing **right**: `X = (sy)`, `Y = (sx)`, `Z = -(sz)`
  * X arrow pointing **back**: `X = -(sx)`, `Y = (sy)`, `Z = -(sz)`
  * Upside down, X to the front: `X = (sx)`, `Y = (sy)`, `Z = (sz)`
* **Check it** with the drone on the bench and the ground station telemetry (or the USB log):
  * nose **up** → pitch **positive**
  * right side **down** → roll **positive**
  * turn nose **right** → yaw **increases**

---

## 4. Drone: nRF24L01+ PA/LNA, SPI2

The 8-pin header (2×4), seen from the component side, is usually labelled:
`GND VCC / CE CSN / SCK MOSI / MISO IRQ`.

| nRF24 pin | STM32 pin |
|---|---|
| GND | GND |
| VCC | **3.3 V from a separate regulator** (see below) |
| CE | **PB11** |
| CSN | **PB12** |
| SCK | **PB13** (SPI2_SCK) |
| MOSI | **PB15** (SPI2_MOSI) |
| MISO | **PB14** (SPI2_MISO) |
| IRQ | **PB10** (optional, reserved) |

**Power is the classic PA/LNA failure.** These modules draw over 100 mA in short bursts and drop the link
if the supply sags.
* Best: the cheap **nRF24 socket adapter board** (it has an AMS1117-3.3), fed from the 5 V rail.
* Or: an AMS1117-3.3 or similar LDO from 5 V, plus **10–100 µF electrolytic + 100 nF ceramic** soldered right at the module's VCC/GND.
* Don't run it off the WeAct board's 3V3 pin alone.
* Antenna vertical, clear of ESC wires and the battery, and ideally pointing down when flying.
* Never power a PA/LNA module up without its antenna attached.

---

## 5. Drone: optional extras

| Part | Wiring |
|---|---|
| Buzzer (low-battery beeps) | PB6 → 1 kΩ → base of an NPN (S8050 / 2N2222). Emitter to GND. Buzzer between 5 V and the collector. |
| Status LED | On board (PC6): slow blink = ready, fast = IMU/radio error, solid = armed |
| KEY button | On board (PC13): used only by the ESC calibration build |

---

## 6. Drone: complete STM32G431 pin map

| Pin | Function | | Pin | Function |
|---|---|---|---|---|
| PA0 | M1 rear-right ESC | | PB0 | (SPI option) BMI270 INT1 |
| PA1 | M2 front-right ESC | | PB1 | VBAT sense (ADC) |
| PA2 | M3 rear-left ESC | | PB6 | Buzzer (optional) |
| PA3 | M4 front-left ESC | | PB7 | **BMI270 SDA (I²C)** |
| PA4 | (SPI option) BMI270 CS | | PB10 | nRF24 IRQ |
| PA5 | (SPI option) BMI270 SCK | | PB11 | nRF24 CE |
| PA6 | (SPI option) BMI270 SDO | | PB12 | nRF24 CSN |
| PA7 | (SPI option) BMI270 SDI | | PB13 | nRF24 SCK |
| PA11/12 | USB | | PB14 | nRF24 MISO |
| PA13/14 | SWD | | PB15 | nRF24 MOSI |
| PA15 | **BMI270 SCL (I²C)** | | PC6 / PC13 | LED / KEY |

Why these pins: all four motors are on **one 32-bit timer** (TIM2), so every pulse starts at the same instant.
IMU (I²C1) and radio (SPI2) are on separate buses, so radio traffic can never delay a gyro read. All pins avoid
USB, SWD and BOOT0 (PB8).

---

## 7. Ground station: ESP32 DevKit V1

```
                ┌──────────── ESP32 DevKit V1 ────────────┐
 Left stick     │ 3V3 ──► both joystick VCC (NOT 5 V!)      │
  VRx ─────────►│ GPIO34  (yaw)                             │
  VRy ─────────►│ GPIO35  (throttle)                        │
  SW  ─────────►│ GPIO25  (KILL)                            │
 Right stick    │                                           │
  VRx ─────────►│ GPIO32  (roll)                            │
  VRy ─────────►│ GPIO33  (pitch)                           │
  SW  ─────────►│ GPIO26  (hold 1 s: angle/acro)            │
 ARM switch ───►│ GPIO27 ── switch ── GND                   │
                │                                           │
 nRF24 PA/LNA   │ GPIO4  CE      GPIO18 SCK                 │
  (3.3 V reg.)  │ GPIO5  CSN     GPIO23 MOSI                │
                │                GPIO19 MISO                │
                └───────────────────────────────────────────┘
```

| Part | Pin | ESP32 |
|---|---|---|
| Left joystick | VCC / GND | 3V3 / GND |
| | VRx | GPIO34 (yaw) |
| | VRy | GPIO35 (throttle) |
| | SW | GPIO25 (kill) |
| Right joystick | VCC / GND | 3V3 / GND |
| | VRx | GPIO32 (roll) |
| | VRy | GPIO33 (pitch) |
| | SW | GPIO26 (mode) |
| Arm toggle switch | one side | GPIO27 |
| | other side | GND |
| nRF24 PA/LNA | VCC | 3.3 V from an adapter board / AMS1117 fed by VIN (5 V) + 10–100 µF |
| | GND | GND |
| | CE | GPIO4 |
| | CSN | GPIO5 |
| | SCK | GPIO18 |
| | MOSI | GPIO23 |
| | MISO | GPIO19 |
| | IRQ | not connected |

* **Joysticks on 3.3 V**, never 5 V: the ESP32 ADC reads 0–3.3 V, and 5 V on GPIO34/35/32/33 damages it.
* Only ADC1 pins (32–39) are used, so they keep working even if Wi-Fi is enabled later.
* The **arm toggle switch** is cheap and much safer than button combinations. Without one, set
  `USE_ARM_SWITCH 0` (arm = hold both stick buttons for 1.5 s at zero throttle).
* Check each axis direction in the serial monitor **before** pairing with the drone. Flip with `INV_xx`.
* Spring-centred sticks: throttle is **incremental** by default (up = climb slowly, centre = hold, down = lower).

---

## 8. Before connecting the battery, every time

1. Continuity check: no short between battery + and −.
2. FC powered from USB only. Check LED blink: slow = OK.
3. Props off for any bench test. Use a smoke stopper (or a 5 A fuse) for the first battery connection.
