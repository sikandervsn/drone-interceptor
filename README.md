# Drone Interceptor: flight controller and ground station

A from-scratch quadcopter flight stack.

| | Hardware |
|---|---|
| Flight controller | STM32G431CBU6 (WeAct core board), 144 MHz, 1 kHz control loop |
| IMU | Bosch BMI270 (I²C, SPI optional) |
| Radio | nRF24L01+ PA/LNA, 2.4 GHz, 250 kbps, telemetry in ack payloads |
| Ground station | ESP32 DevKit V1 + 2 analog joysticks + nRF24L01+ PA/LNA |
| Power | A2212 2200KV motors, 6" 2-blade props, 40 A ESCs, 3S 2200 mAh 60C LiPo |

## What's in the firmware

* **Estimation:** Mahony quaternion AHRS with accel gating and gyro-bias learning, plus a PT1 gyro filter, D-term filter and optional notch
* **Control:** cascaded angle-P → rate PID with feed-forward, D-on-measurement, anti-windup, TPA,
  battery-voltage compensation and a desaturating quad-X mixer
* **Modes:** angle (self-level) and acro (rate)
* **Tuning:** on-board relay-feedback autotune (Åström–Hägglund / Tyreus–Luyben), USB CSV logging, and a log analyser
* **Safety:** arm only on a switch edge at low throttle and level, a kill button, link-loss failsafe (self-level and descend),
  crash detection, IMU-loss disarm, a 100 ms hardware watchdog, low-battery arming block and buzzer

## Repository layout

```
firmware/                 STM32 flight controller (Makefile, HAL + bare registers)
  Core/Inc/config.h       every gain, limit and option
  Core/Inc/board.h        pin map
  test/                   host-side tests: sign conventions, mixer, closed-loop sim, autotune
groundstation/groundstation/
  groundstation.ino       ESP32 transmitter (Arduino, RF24 library)
  protocol.h              radio packets, shared by both sides
tools/                    usb_logger.py, analyze_log.py
docs/
  ALGORITHMS.md           every balancing algorithm considered, ranked for this drone, and the roadmap
  WIRING.md               full circuit, motor mapping, IMU orientation
  TUNING.md               bring-up checklist and tuning procedure
bmi270_test/              original BMI270 I²C bring-up sketch
```

## Build

**Flight controller** (needs `arm-none-eabi-gcc` and `make`; the ones bundled with STM32CubeIDE work, plus the STM32Cube G4 firmware package):
```
cd firmware
make
.\flash.ps1 COM5
```
**Host tests** (MSVC): `firmware\test\run_tests.ps1`

**Ground station:** Arduino IDE, board "ESP32 Dev Module", install the library "RF24" by TMRh20, open `groundstation/groundstation/groundstation.ino`.

## Safety

Props off until `docs/TUNING.md` step 9. Always test failsafe and kill before flying.
