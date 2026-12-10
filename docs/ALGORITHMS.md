# Stabilisation algorithms: the full menu, and what this drone should use

Balancing a quadcopter is two problems:

1. **Estimation.** What is the attitude (roll/pitch/yaw) and angular rate *right now*, from a noisy gyro and a vibrating accelerometer?
2. **Control.** Given that estimate and the pilot's command, what should each of the 4 motors do?

Plus a third that decides whether the first two work in practice:

3. **Tuning and identification.** Finding the numbers.

This drone has specific constraints that rule some options in or out:

| Fact | Consequence |
|---|---|
| STM32G431 at 170 MHz (run at 144 MHz), FPU, 32 KB RAM | 1–2 kHz loops are easy. EKF, INDI and LQR fit. Full nonlinear MPC at 1 kHz does not. |
| BMI270: gyro up to 6.4 kHz, accel up to 1.6 kHz | Good rate data. Accel is very noisy on a frame with 2200KV motors, so it can only correct slowly. |
| Generic 40 A ESCs, PWM input, **no RPM telemetry** | Rules out RPM filtering and anything that needs measured motor speed (classic INDI with RPM feedback, dynamic idle). The ESC also adds 10–30 ms of lag, the largest lag in the loop. |
| A2212 2200KV + 6" 2-blade props, ~0.95 kg | Slow motor response (big props, low-cost motors), ~2.3–2.7:1 thrust-to-weight. Gentle, stable gains, not racing gains. |
| Battery sits in part 2 of the frame | Its position sets the centre of gravity (CG). A CG offset is a **constant torque disturbance**, which matters when choosing between plain PID and PID plus a disturbance observer. |
| No barometer, GPS or magnetometer | Attitude stabilisation only. Yaw drifts slowly (that's fine for a pilot-flown drone). No altitude hold. |

---

## 1. Attitude estimation

| # | Algorithm | How it works | Accuracy | Cost on G431 | Verdict |
|---|---|---|---|---|---|
| E1 | **Complementary filter (Euler)** | `angle = 0.98·(angle + gyro·dt) + 0.02·accel_angle` | OK when near level. Breaks down at large angles (Euler coupling, gimbal lock at 90° pitch). | trivial | Good for learning. Not used here. |
| E2 | **Mahony (nonlinear complementary filter on SO(3))** | Quaternion integration of the gyro, plus a PI correction from the cross-product between measured and predicted gravity. The I term learns gyro bias. | Very good for attitude. Two intuitive gains (Kp, Ki). | ~2 µs | **Used now** (`ahrs.c`). Best accuracy for the effort on a hobby FC, and it's what most open-source FCs use in some form. |
| E3 | **Madgwick (gradient descent)** | Same idea, but the correction is a gradient-descent step on the gravity error. One gain β. | Similar to Mahony. Slightly worse bias handling (no integral). | ~3 µs | Equivalent alternative. |
| E4 | **EKF (quaternion + gyro bias, 7 states)** | Kalman prediction with the gyro, update with the accel. Covariances replace hand-picked gains. | Better under vibration *if* the noise is tuned. Gives an uncertainty estimate. | ~40–80 µs | Phase 3 upgrade. |
| E5 | **Error-state / multiplicative EKF (MEKF)** | Filters the small attitude *error* (3 states + 3 bias) instead of the quaternion. No normalisation hacks. | The state of the art (PX4 EKF2 and ArduPilot EKF3 are error-state filters). | ~50–100 µs | Phase 3 option once a barometer or GPS is added: that's where it really pays off. |
| E6 | **UKF** | Sigma points instead of linearisation. | Marginally better than an EKF for strong nonlinearities. | 3–5× EKF | Not worth it here. |
| E7 | **Accel gating / adaptive gain** | Trust the accel less when \|a\| ≠ 1 g (during manoeuvres) | Large practical improvement | free | **Used now** (`AHRS_ACC_TRUST_G`). |

### Gyro and D-term filtering (more important than which estimator)

The rate loop runs straight off the gyro, so gyro noise goes straight to the motors.

| Filter | Purpose | Status |
|---|---|---|
| **PT1 low-pass on gyro** (90 Hz) | Remove broadband motor and prop noise | **Used now** |
| **PT1 low-pass on D term** (60 Hz) | D amplifies noise; filter it harder | **Used now** |
| **Static biquad notch** | Remove one frame resonance found in a log | **Built in**, off until you measure the frequency (`GYRO_NOTCH_HZ`) |
| PT2/PT3 or biquad low-pass | Steeper roll-off, more delay | Option |
| **Dynamic notch (FFT)** | Track the motor-noise peak, which moves with throttle | Phase 2 (G431 can run a 256-point FFT every few ms) |
| RPM filter | Notch at each motor's exact RPM harmonics | **Not possible** without bidirectional DShot ESCs |
| Gyro Kalman (EmuFlight style) | Adaptive smoothing | Option |

---

## 2. Control algorithms

### 2a. The PID family (the baseline every drone uses)

**Cascaded control, used now** (`control.c` + `main.c`):

```
angle setpoint ──► [ P ] ──► rate setpoint ──► [ PID + FF ] ──► mixer ──► motors
      ▲ angle (Mahony)                ▲ gyro rate (filtered)
```

The outer loop is slow and only needs P. The inner rate loop is fast and does the real work. This is
Betaflight's and ArduPilot's "angle/stabilise mode".

Enhancements, all of which pair *with* PID, and their status in this firmware:

| Enhancement | What it fixes | Status |
|---|---|---|
| **D on measurement** | No "derivative kick" when the stick moves suddenly | **Used** |
| **Feed-forward on setpoint** | Responds to the stick before an error builds up | **Used** (`RATE_RP_KFF`) |
| **Anti-windup** (clamp + conditional integration) | I term doesn't grow while motors are saturated or sitting on the ground | **Used** |
| **TPA** (throttle PID attenuation) | Less P/D at high throttle, where motors have more authority | **Used** |
| **Battery voltage compensation** | Same response on a full 12.6 V and a tired 10.5 V pack | **Used** |
| **Mixer desaturation ("air mode lite")** | Keeps attitude authority at zero or full throttle by shifting throttle | **Used** |
| I-term relax | Stops I-term bounce-back after fast flips | Phase 2 (acro only) |
| Anti-gravity | Boosts I during fast throttle changes | Phase 2 |
| Setpoint weighting / 2-DOF PID | Separate tracking and disturbance-rejection tuning | Phase 2 |
| Gain scheduling | Different gains per throttle or flight phase | Generalises TPA |

### 2b. Better than PID, or paired with it

Ranked by how much they suit **this** drone:

| Rank | Algorithm | Idea | Why it's better | Catch on this build | Plan |
|---|---|---|---|---|---|
| 1 | **ADRC / Extended State Observer (ESO) + PD** | An observer estimates the *total disturbance* (CG offset from the battery, unequal motors, wind, model error) and cancels it. The controller only has to handle a clean double integrator. | Much stronger disturbance rejection than PID's I term, with less overshoot. Ideal for "the battery in part 2 shifts the CG". Only 3 gains per axis (observer bandwidth, controller bandwidth, b0). | Needs a rough control gain b0 (which you get from the relay test or the sim). | **Phase 2**: first upgrade, as a drop-in replacement for the rate PID |
| 2 | **INDI (Incremental Nonlinear Dynamic Inversion)** | Measure angular *acceleration*, and command only the *increment* of torque needed. Model errors and disturbances cancel automatically because they're already in the measured acceleration. | Proven very robust (TU Delft, Paparazzi, "INDIflight" Betaflight fork). Almost no gain retuning when mass or CG changes. | Needs actuator feedback (RPM). Without RPM, use a first-order **motor model** (τ ≈ 40–50 ms) as a substitute. Needs a well-filtered angular-acceleration signal. | **Phase 3**: rate-loop alternative |
| 3 | **LQR / LQI** | Optimal state feedback from a linear model (inertia, motor lag). LQI adds integral action. | Systematic gain design. Coupled axes are handled together. | Needs a measured model: inertia (bifilar pendulum test) and motor time constant (step test). | Phase 3, offline: the gains it produces can also serve as PID gains |
| 4 | **Geometric control on SO(3)** (Lee, Leok, McClamroch) | Control law on the rotation matrix itself | No singularities, valid for large angles and flips | Overkill for an angle-mode drone | Option for acrobatics |
| 5 | **Sliding mode (SMC) / super-twisting** | Forces the state onto a stable surface with a switching term | Very robust to bounded disturbances | Chattering excites the frame. Super-twisting reduces it. Hard to tune by hand. | Research option |
| 6 | **Backstepping** | Recursive Lyapunov design through the cascade | Formal stability proof, handles nonlinearities | Similar result to a well-tuned cascade PID | Research option |
| 7 | **MRAC / L1 adaptive** | Adapts gains online so the drone follows a reference model | Copes with payload or battery changes | L1 needs a careful filter design. MRAC can drift. | Phase 4 |
| 8 | **MPC (linear, short horizon)** | Optimise future inputs under constraints (motor limits) every step | Explicit handling of motor saturation | Too heavy at 1 kHz on G431 unless it's an *explicit* MPC (precomputed) | Position loop only, if ever added |
| 9 | H∞ / loop shaping | Frequency-domain robust design | Guaranteed margins | Offline design work. The result is a filter plus gains. | Offline tool |
| 10 | Fuzzy PID / neural network / reinforcement learning | Learned or rule-based gain adjustment | Can adapt in odd regimes | Hard to verify, needs a sim and lots of data | Not recommended for the first build |

---

## 3. Tuning and identification algorithms

| Method | How | Status |
|---|---|---|
| **Relay-feedback autotune (Åström–Hägglund)** | Replace the PID with a ±d relay. Measure the limit-cycle period Tu and amplitude a. Then Ku = 4d/(πa), and gains follow from the **Tyreus–Luyben** rules (gentler than Ziegler–Nichols). | **Built into the firmware** (`tune_update`, ground-station command `t0`/`t1`/`t2`). **Use on a 1-axis rig only.** Verified in `firmware/test/sim_test.c`. |
| Ziegler–Nichols (ultimate gain) | Raise P until it oscillates steadily | Manual, risky on a real drone |
| Manual step tuning (Betaflight method) | P until it oscillates slightly, back off 30 %. Then D to remove overshoot. Then I for hold. | `docs/TUNING.md` |
| **Log-based step response / tracking analysis** | Compare setpoint against gyro in logs | **`tools/analyze_log.py`** |
| Noise spectrum → notch placement | FFT of the gyro at hover | `tools/analyze_log.py` (log at 500 Hz) |
| Chirp / frequency-sweep system ID | Inject a swept sine and fit a transfer function | Phase 2: gives the model for LQR, ADRC b0 and INDI |
| Bifilar pendulum | Measure Ixx, Iyy, Izz | Simple physical test, needed for LQR and INDI |
| Bayesian optimisation / Nelder–Mead | Automatically search gains, minimising a cost from rig logs | Phase 3 |

---

## 4. Recommended stack for this drone

| Phase | Estimation | Control | Tuning |
|---|---|---|---|
| **1. First flight (implemented)** | Mahony, accel gating, PT1 gyro/D filters, gyro calibration at boot | Cascaded angle-P → rate PID + FF, anti-windup, TPA, battery compensation, desaturating mixer | Relay autotune on a rig, then manual polish from logs |
| 2. Robustness | + static/dynamic notch from logs | **ADRC/ESO rate loop** (switchable with the PID), I-term relax, anti-gravity | Chirp system ID → model |
| 3. Performance | MEKF (when a baro or mag is added) | **INDI** rate loop with motor model, or LQI from the identified model | Automatic gain search |
| 4. Autonomy | + baro/GPS fusion | Altitude and position loops (PID or explicit MPC) | — |

Why not jump straight to INDI or LQR? Because they need the model numbers (inertia, motor time constant,
thrust curve) that you get from Phase 1–2 logs. A well-filtered cascade PID with feed-forward is how
almost every successful hobby drone flies, and every advanced controller here is tested against it.
