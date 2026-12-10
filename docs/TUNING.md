# Bring-up and tuning, step by step

Do these in order. Don't skip ahead. Each step catches a mistake that would otherwise crash the drone.

| # | Step | Props | Pass when |
|---|---|---|---|
| 0 | Host tests: `firmware\test\run_tests.ps1` | — | "all passed" |
| 1 | Flash FC, USB only, open a serial monitor / `tools/usb_logger.py` | off | CSV lines stream. LED blinks slowly. |
| 2 | IMU orientation | off | nose up → pitch +, right down → roll +, nose right → yaw + |
| 3 | ESC throttle calibration | **off** | All 4 ESCs beep the "calibration done" tune |
| 4 | Ground station flashed, sticks checked in its serial monitor | off | Right stick right → `r +`, back → `p +`. Left stick up → throttle rises. Right → `y +`. |
| 5 | Radio link | off | Ground station shows `drone: disarmed vbat ...`, link ≥ 95 % at 10 m |
| 6 | Motor mapping and direction: `m1`..`m4` | **off** | Correct motor, correct direction (`docs/WIRING.md` §2) |
| 7 | Arm / disarm / failsafe | **off** | See below |
| 8 | Mixer sanity check, armed, props off | **off** | Tilt it by hand: the motors on the **low** side speed up (right side down → M1, M2 faster; nose down → M2, M4 faster) |
| 9 | Props on, **tethered or on a 1-axis rig**: relay autotune | on, rig | Autotune prints gains |
| 10 | First hover, open area, low height | on | Holds level. Logs look clean. |

---

### Step 1: flashing

```
cd firmware
make
.\flash.ps1 COM5        # your COM port; opening it at 1200 baud reboots the FC into DFU
```
First time, or if it hangs: hold BOOT0, tap RESET, release BOOT0, then run `flash.ps1`.

### Step 3: ESC throttle calibration (PROPS OFF)

Generic ESCs need to learn the 1000–2000 µs range once, or the 4 motors start at different throttles.
1. In `config.h` set `ESC_CALIBRATION 1`, then build and flash. FC on USB, **battery disconnected**.
2. LED blinks fast: the FC is outputting 2000 µs (full throttle) on all motors.
3. Connect the battery. ESCs beep (power-on tones, then a "max learned" beep, usually 2 short beeps).
4. Press the board's **KEY** button. The FC outputs 1000 µs. ESCs beep "min learned" and a confirmation.
5. Disconnect the battery. Set `ESC_CALIBRATION 0`, then rebuild and reflash. **Don't forget this.**

### Step 7: arming rules (all must be true)

* Link alive, and the ARM switch goes **off → on** (it never arms if the switch is already on at power-up or after a link loss)
* Throttle ≤ 5 %
* Tilt < 25°
* Battery ≥ 10.8 V (or no battery, for USB bench tests)
* IMU working

Disarms on: switch off, **KILL button**, IMU failure, crash detection (angle mode, tilted > 75° for 0.4 s),
or 6 s after link loss.
**Failsafe** (no packets for 200 ms): self-levels and lowers throttle by 10 %/s, then disarms.
Test it, props off: arm, raise throttle a little, unplug the ground station. The motors should slow and stop.

### Step 9: relay autotune on a rig

Build a **1-axis rig**: a rod (wooden dowel) through the frame along the pitch or roll axis, resting on two
supports, so the drone can only rotate around that axis. Put the rod through the CG.
1. Props on. Arm. Raise throttle to about where the drone would hover (~40–50 %).
2. In the ground station type `t0` (roll), or `t1` (pitch). The drone oscillates a few degrees for 2–3 s.
3. The ground station shows `TUNE-DONE`. The FC's USB log prints
   `# autotune axis 0: Ku=... Tu=... -> kp=... ki=... kd=...`.
4. Type `t` to stop. Put the numbers into `RATE_RP_KP/KI/KD` in `config.h` (average roll and pitch: a quad X
   is nearly symmetric). Rebuild.
5. Yaw (`t2`) can be done with the drone hanging from a string.

The suggested gains use the Tyreus–Luyben rule, which deliberately gives less overshoot than Ziegler–Nichols.
`firmware/test/sim_test.c` runs the same autotune against a simulated model of this drone, and checks that the
resulting gains are stable.

### Step 10: first hover and manual polish

Fly low (< 1 m), in angle mode, over grass. Record with `tools/usb_logger.py` over a long USB cable, or fly
then read the stats over telemetry.

```
python tools/analyze_log.py logs/hover1.csv
```

| Symptom | Fix |
|---|---|
| Fast buzzing / hot motors | Lower `RATE_RP_KD` or `DTERM_LPF_HZ`. Check for a noise peak and set `GYRO_NOTCH_HZ`. Check the IMU damping. |
| Slow wobble (1–3 Hz) | `RATE_RP_KP` too low, or `ANGLE_KP` too high |
| Fast oscillation (5–15 Hz) | `RATE_RP_KP` too high, back off 20 % |
| Overshoot, then bounce-back after a stick flick | More `RATE_RP_KD`, or less `RATE_RP_KFF` |
| Slowly drifts one way, needs constant stick | CG offset (move the battery in part 2), or run level calibration (`l`) |
| Yaw spins slowly | Raise `RATE_YAW_KI`. Check all motors are straight (not tilted). |
| One motor always hotter / higher command | `analyze_log.py` reports the CG direction. Move the battery. |

**Change one number at a time, by 10–20 %.**

### Battery placement (part 2) and the CG

Before the first hover, hang the drone from a string at the geometric centre of the 4 motors. It should
hang level. Slide the battery in part 2 until it does, and mark that position. The PID I term and the
Phase 2 ADRC observer can absorb a small CG error. A big one wastes thrust and makes the drone drift in angle mode.
