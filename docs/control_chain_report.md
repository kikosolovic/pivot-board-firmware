# Tilt control chain: AHRS → followTargets → ADRC

How the platform decides where to tilt and how it gets there, with the limits of each stage.
Sources: `src/bench/bench_io.cpp`, `src/control/attitude_estimator.*`,
`src/control/balance_algo/adrc_balance.*`, `lib/control/pivot_ahrs_ert_rtw/pivot_ahrs.c`,
`lib/control/pivot_adrc_ert_rtw/pivot_adrc.c`, `src/hal/imu.cpp`, `src/hal/actuators.cpp`,
`include/build_config.h`.

---

## 1. The chain at a glance

Runs once per control tick (10 ms, 100 Hz) in the `bench_io` task on core 1:

```
 BNO08x ──► imu.read() ──► AHRS (Kalman) ──► roll, pitch (measured)
                                                        │
 4 load cells ──► EMA ──► followTargets() ──► target tilt (where to go)
                              │  gain × CoP                          │
                              │  (+ disturbance in ACTIVE)           ▼
                              └────────────────────────► followAxisSp() ──► ADRC ──► u ──► H-bridge
                                                          (axis map, per-side cap)   (×cap)   (24 V)
```

| Block | Role | Kind |
|---|---|---|
| **AHRS** | *Where is the platform?* Fuses accel + gyro (+ mag) into roll/pitch | Kalman filter (error-state, 12 states) |
| **followTargets** | *Where should it be?* Turns the load distribution into a target tilt | Static law (gain × CoP) |
| **ADRC** | *How hard to push to get there?* Drives the measured tilt to the target | Controller with its own observer (ESO), not a Kalman filter |

The direction of motion ("toward the weight") is decided **only** in `followTargets`. The ADRC
follows whatever target it is given.

---

## 2. AHRS: attitude estimator

### 2.1 What it is
MATLAB `ahrsfilter`, generated with Simulink Embedded Coder (`pivot_ahrs_step()`), wrapped by
`AttitudeEstimator`.
- An **indirect (error-state) Kalman filter** with 12 error states: orientation error (3), gyro
  bias (3), linear acceleration (3), magnetic disturbance (3).
- Each step:
  1. Predict the orientation by integrating the gyro.
  2. Predict gravity and the magnetic field from that orientation.
  3. Compare them with the accelerometer and magnetometer.
  4. Correct the orientation, gyro bias and the disturbance estimates.
- Output: Euler angles (roll, pitch, yaw) and bias-corrected angular rate.

### 2.2 Inputs (built in `src/hal/imu.cpp`, `Bno08xImu::read`)

| Input | Source | Convention |
|---|---|---|
| `accel` | BNO08x accelerometer report, negated | m/s², NED body frame, level and still = (0, 0, +9.81) |
| `gyro` | BNO08x *calibrated* gyroscope (the hub already removes bias) | rad/s, body frame |
| `mag` | **Synthetic** (`IMU_USE_MAG 0`): a 17/0/46 µT reference field rotated to the roll/pitch the accelerometer reports | µT |

Chip → body mapping is `IMU_BODY_FROM_CHIP = {+1, −2, −3}`. A sample is rejected if it is older
than 40 ms, if |a|² < 4, or if it contains NaN.

Because the mag input always agrees with gravity, magnetic disturbances (motors, steel) cannot pull
roll/pitch. The cost is that **yaw is not observed** and drifts; the board doesn't use yaw.

### 2.3 Parameters
All noise parameters are the **MATLAB `ahrsfilter` defaults**. Nothing has been tuned for the
BNO08x or this platform.

| Parameter | Value | Meaning |
|---|---|---|
| AccelerometerNoise | 1.92e-4 (m/s²)² | accel measurement noise |
| GyroscopeNoise | 9.14e-5 (rad/s)² | gyro white noise |
| GyroscopeDriftNoise | 3.0e-13 | bias random walk (bias is practically frozen) |
| LinearAccelerationNoise / Decay | 9.6e-3 / 0.5 | how much of the accel reading may be motion instead of gravity |
| MagnetometerNoise / MagneticDisturbanceNoise / Decay | 0.1 / 0.5 / 0.5 | mag model |
| ExpectedMagneticFieldStrength | 50 µT | the synthetic field is 49 µT, so its "jamming" check never trips |
| Sensor / Kalman period | generated 5 ms, **overwritten to 10 ms** | see 2.4 |

### 2.4 Running at 100 Hz on a 200 Hz model
The filter was generated for 5 ms. `AttitudeEstimator::applyPeriod()` writes `pSensorPeriod` and
`pKalmanPeriod` = 0.01 s before and after every `pivot_ahrs_step()`. The generated code reads both
fields on every step:
- gyro integration: `pivot_ahrs.c` lines 621–625
- process model and noise: lines 705–990

So it really does integrate over 10 ms. Two traces of 5 ms are left, and both are negligible:
- the period² factor on gyro noise in the measurement covariance at init (line 1101): about 2e-9
  against about 1e-2
- the very first step after a reset

### 2.5 How the control task uses it (`bench_io.cpp` 1288–1305)
- **Stepped every tick** with the newest IMU sample, as long as that sample is ≤ 50 ms old
  (`kImuStaleMs`).
- **Settling**: after start or reset, the angle is ignored for 100 ticks (1 s, `kAhrsSettleTicks`).
  Until then `got = false`: homing, Follow and the session do not drive.
- **Reset**: if the IMU was gone for more than 1 s, the filter restarts when it comes back. Shorter
  gaps just continue.
- **Level offset**: `roll = AHRS roll − imu_off[0]` (and the same for pitch). The offsets are saved
  by the page's "Set level here" and loaded at boot. Homing does not change them.
- An accelerometer-only tilt (`roll_acc`/`pitch_acc`) is published next to it as a sanity check
  for the page.

### 2.6 Limits of the AHRS

| Limit | Effect |
|---|---|
| **Reuse of stale samples** | It steps on "fresh" (≤ 50 ms old), not on "new". During a BNO08x hiccup the same gyro sample is integrated up to 5 times. While moving at 10°/s, a 40 ms repeat adds about 0.4° of error, which the accelerometer then pulls back slowly |
| **Untuned noise model** | The default accel / linear-acceleration noise sets how fast gravity corrects the gyro. Fast actuator jerks can show up briefly as tilt (linear acceleration seen as gravity), or corrections can be slower than necessary |
| **1 s blind time** | After any reset (boot, IMU gap > 1 s) nothing moves for 1 s |
| **Euler output** | Fine for ±10°. The inclination limit is ±90° (irrelevant here) |
| **Level depends on NVS** | A wrong "Set level here" shifts every target and the 6° tilt fault by that offset. Homing doesn't fix it |
| **IMU rate** | The release build asks the BNO08x for 200 Hz reports (`IMU_BNO_REPORT_US = 5000`) but reads at 100 Hz. The bench build asks for 100 Hz. The driver drains until it has a new accel + gyro, so it's harmless, but it costs bus time |

---

## 3. followTargets: the setpoint law

### 3.1 What it computes (`bench_io.cpp:449`)
Input: `lc_fast`, the raw load-cell counts after a light EMA (α 0.3 per conversion, about 30 ms).
Steps:
1. **Per-cell load**: `kg[i] = max(0, (raw − tare) / scale)`. Negative loads are clipped to 0.
2. **Presence hysteresis** (only on the base call): loaded at ≥ 4 kg total; unloaded only after
   < 2 kg for 300 ms. When unloaded, the CoP is 0, so the target is level.
3. **ACTIVE only**: `kg[i] += offset[i] × body`, where body = the measured total and `offset` comes
   from the disturbance (one cell at a time, see 3.4).
4. **Centre of pressure** (FL, FR, BL, BR; `HALF_SPAN_MM = 200`):
   `x = 200 · ((FR+BR) − (FL+BL)) / total` (+ = right)
   `y = 200 · ((FL+FR) − (BL+BR)) / total` (+ = front)
5. **Target**, physical frame:
   `right-side-down = clamp(gain · x, ±max_deg)`
   `back-down = clamp(−gain · y, ±max_deg)`
   - `gain` is the page's Follow gain: default 0.02 °/mm, 0…0.2 allowed. **The same value is used
     for server sessions.**
   - `max_deg` is the largest homing tilt (4° after custom homing).

So: **weight right → right side goes down; weight front → front goes down.** The board tilts
*toward* the load.

### 3.2 From target to ADRC setpoint (`followAxisSp`)
The physical target goes to the roll/pitch axis through `ACT_ROLL_CHANNEL`, `ACT_*_DIR` and
`FOLLOW_CH_SIGN`. It is then clamped to the **per-side homed cap** `g_home.cap[axis][side]`
(custom homing: 4 / 2 / 4 / 3.5°).

### 3.3 Who uses it

| Mode | Target | Speed cap on u |
|---|---|---|
| Page **Follow load** (jog t=4) | measured CoP | page speed slider |
| **PASSIVE** | measured CoP | `SESSION_UMAX_BY_LEVEL[difficulty]` = 0.6 / 0.6 / 0.7 / 0.8 / 0.9 / 1.0 |
| **ACTIVE** | CoP of the **disturbed** loads | same |
| Pattern | waypoints × cap × 0.8 (not followTargets) | page / server speed |

### 3.4 What ACTIVE asks of the person
One cell gets up to `kDifficultyMaxBw[level]` (8 / 16 / 24 / 32 / 40 % of body weight, drawn
between 50 and 100 % of that). The board follows that fake CoP, so the person has to shift their
weight the other way to keep the board level. **The cancelling is meant to be done by the person,
not the board.**

Size of the effect for a person standing centred (gain 0.02 °/mm). One extra cell load of `o`
(fraction of body weight) shifts the CoP by `200·o/(1+o)` mm on both axes:

| Level | Offset drawn | CoP shift per axis | Target per axis |
|---|---|---|---|
| 1 | 4–8 % | 8–15 mm | **0.15–0.30°** |
| 2 | 8–16 % | 15–28 mm | 0.30–0.55° |
| 3 | 12–24 % | 21–39 mm | 0.43–0.77° |
| 4 | 16–32 % | 28–48 mm | 0.55–0.97° |
| 5 | 20–40 % | 33–57 mm | 0.67–1.14° |

### 3.5 Limits of followTargets

| Limit | Effect |
|---|---|
| **Level 1 is inside the ADRC hold zone** | Targets of 0.15–0.30° are below the 0.3° hold-enter threshold (§4.4), so a centred person at level 1 sees almost no motion. Level 2 is borderline |
| **Positive feedback via the person** | When the board tilts, a standing person's CoP moves downhill by about `h·sin θ`. With the centre of mass at h ≈ 1 m that's about 17 mm/°, so the loop gain is about `gain × 17`. At the default 0.02 that's ≈ 0.35, so the board shows 1/(1−0.35) ≈ 1.5× the lean. At ≈ 0.06 °/mm the loop gain reaches 1 and the board runs to its cap on its own. The page allows up to 0.2. (Estimate: rigid person who doesn't correct) |
| **Placeholder geometry** | `HALF_SPAN_MM = 200` is marked as a placeholder. A wrong span scales every CoP, and so every target, by the same factor |
| **Calibration-sensitive** | Uses the stored tare/scale on raw counts. A tare drift on one cell looks like a lean and tilts the board |
| **Negative loads clipped** | A cell drifting below tare reads 0 rather than negative, which biases the CoP away from that cell |
| **Body weight includes the board's reading only** | ACTIVE offsets scale with the measured total, so a person half off the board gets smaller disturbances |
| **Saturation** | `gain × x` saturates at `max_deg` (4°); per side at the homed cap; then again at 3° in the ADRC (§4.5) |

### 3.6 To make the board counter the weight instead
Flip the two signs in `followTargets` (`bench_io.cpp:486–487`): `−gain*x` and `+gain*y`. This
changes Follow, PASSIVE and ACTIVE together and leaves patterns and the telemetry angle convention
alone. A board that tilts *away* from the load is positive feedback with a standing person, so
whether it's the right exercise is a design decision.

---

## 4. ADRC: the tilt controller

### 4.1 What it is
A first-order **Active Disturbance Rejection Controller** per axis, generated from Simulink
(`pivot_adrc_step()`, 100 lines). It models each axis as

```
dθ/dt = b0 · u + f          f = everything not modelled (load, friction, model error)
```

and runs, every step (`pivot_adrc.c`):

```
u  = clamp( (Kp·(r − x1) − x2) / b0 , ±Umax )      control law + disturbance cancellation
e  = y − x1
x1 += (b0·u + x2 + λ1·e) · Ts                        ESO: estimated angle
x2 += λ2·e · Ts                                       ESO: estimated total disturbance f
```

The **ESO** (extended state observer) estimates the angle and the lumped disturbance; the control
law cancels the disturbance and adds a P-term on the error. The ESO is fed the *saturated* `u`.

Inputs: `r` = setpoint, `y` = AHRS angle (both in rad). Output: `u` in ±Umax, normalised to [−1, 1]
by `AdrcBalanceAlgo`. The generated code is a singleton, so each axis keeps its own state and
inputs and swaps them in around the step.

### 4.2 Tuning in use (`build_config.h`)

| Parameter | Value | Note |
|---|---|---|
| `b0` | 20 rad/s per unit u | "tilt rate at full command" |
| `wc` → `Kp` | 8 rad/s | closed-loop bandwidth (≈ 0.13 s time constant) |
| `wo` → `λ1 = 2·wo`, `λ2 = wo²` | 40 → 80, 1600 | observer bandwidth (5 × wc) |
| `Ts` | 0.01 s | `wo·Ts = 0.4`; the discrete ESO has a double pole at 0.6, so it is stable |
| `Umax` | 1.0 | the speed cap is applied **after** the ADRC (§4.5) |

These are the example numbers from `lib/control/main_loop_example.c`, which was written for
Ts = 5 ms. They are marked `TODO: tune on rig`.

### 4.3 How bench_io drives it (`bench_io.cpp` 1465–1503)
- **On** when Follow, a session or a pattern drives. When it switches on, the ESO is reset to the
  measured angle (`x1 = y`, `x2 = 0`), so there is no kick.
- **Setpoint**: always `sp_override` with the target from §3.2. The ADRC's own CoP laws
  (`follow_cop`, disruption shift in `adrc_balance.cpp`) are unused.
- **Output cap** (§3.3) is applied to `u` after the step.
- **Hold zone**: if both axes are within 0.3° of the setpoint, output is 0 and the ESO is re-seeded
  every tick. It leaves the zone when the error passes 0.6°.

### 4.4 Why the hold zone exists, and what it costs
The actuators don't move below about 12 V (u ≈ 0.5), and `ACT_DEADBAND_V = 0`, so small commands
produce voltage but no motion. Near the target, the ESO sees no motion, so `x2` integrates until
`u` jumps past 0.5. The actuator then lurches and overshoots, and the same happens the other way:
a hunt. The hold zone stops that. It also means:
- **Steady-state error up to 0.3°** (up to 0.6° before it re-engages).
- Small targets (< 0.3°) are never driven, which is why ACTIVE level 1 barely moves (§3.5).

### 4.5 Limits of the ADRC

**1. `b0` is about 100× too large.** This is the main one.
`b0` should be `actuator speed / lever arm`. `b0 = 20 rad/s` would need about 4000 mm/s at a 200 mm
lever. Linear actuators are about 5–50 mm/s, so a realistic `b0` is ≈ 0.025–0.25 rad/s. The
simulator itself uses 10°/s = 0.17 rad/s.

Consequence: the P-path `Kp·e/b0` is tiny. 1° of error gives u = 0.007, about 0.17 V. Motion only
starts once `x2` has wound up to about −0.5·b0 = −10 rad/s, so the loop becomes a slow integrator
with a dead time. A simple model shows this: actuator rate proportional to u, no motion below
|u| = 0.5, a 2° step, no hold zone. Script: `tools/adrc_step_sim.py`

| Actuator | b0 | First motion | Within 0.3° | Peak (target 2°) |
|---|---|---|---|---|
| 10°/s (sim) | **20 (now)** | **1.94 s** | 2.26 s | 2.52° |
| 10°/s | 2 | 0.16 s | 0.43 s | 2.20° |
| 10°/s | 0.17 (matched) | 0.00 s | 0.27 s | 2.08° |
| 10 mm/s @ 200 mm | **20 (now)** | **1.94 s** | 2.96 s | **3.49°** |
| 10 mm/s @ 200 mm | 0.05 (matched) | 0.00 s | 0.59 s | 2.02° |

With the current `b0`, every move starts about 2 s late and overshoots by 25–75 %. This matches the
"hunt" the hold zone was added for. The hold zone also resets `x2 = 0`, so each exit from the zone
pays the 2 s wind-up again. (Simplified model: no motor lag, no load, an ideal 12 V threshold.
Treat the numbers as qualitative.)

**2. The speed cap sits outside the ADRC.** `u` is clipped to 0.6–1.0 *after* the step, but the
ESO was told the unclipped `u` (up to 1) was applied. Its model then over-predicts motion and `x2`
compensates slowly. Passing the cap as `Umax` instead keeps the observer consistent.

**3. Setpoints are clamped at 3°.** `AdrcBalanceAlgo::step` clamps `sp_override` to
±`MAX_TILT_DEG` (3°). Custom homing allows 4° and 3.5° on some sides, so anything above 3° is cut
silently.

**4. Untuned for Ts = 10 ms.** `wo·Ts` doubled from 0.2 to 0.4. The observer is still stable (pole
0.6), but it has less margin against sensor noise and the AHRS's own lag.

**5. No deadband compensation.** `ACT_DEADBAND_V = 0`. Measuring it and setting it (u → 12 V +
|u|·12 V) would let small `u` move the actuators and shrink the need for the hold zone.

**6. Speed cap at level 1 is barely above the threshold.** 0.6 × 24 V = 14.4 V, just above the
≈ 12 V the actuators need, so motion at level 1 is slow and close to stalling.

**7. The same tuning for both axes.** Roll and pitch get identical `b0/wc/wo`, though their levers
may differ (`ACT_*_COUNTS_PER_DEG` are both placeholder 113).

---

## 5. Limits through the whole chain

From the person's lean to the actuator voltage, these are the limits in the order they're applied:

| # | Stage | Limit |
|---|---|---|
| 1 | Presence | < 2 kg for 300 ms → target level |
| 2 | followTargets | `gain` 0…0.2 °/mm; target clamped to ±`max_deg` (4° after custom homing) |
| 3 | followAxisSp | per-side homed cap (4 / 2 / 4 / 3.5°) |
| 4 | ADRC setpoint | ±3° (`MAX_TILT_DEG`) |
| 5 | Hold zone | error < 0.3° → 0 V (until > 0.6°) |
| 6 | ADRC output | ±`Umax` = 1 |
| 7 | Speed cap | Follow: slider; session: 0.6–1.0 by level; pattern: slider/server |
| 8 | Driver | \|u\| < 0.002 → off; volts = u × 24 V; no motion below ~12 V |
| 9 | Driver soft limits | homed encoder limits per channel (outward moves refused) |
| 10 | Driver protection | 50 ms reversal dead time; stall > 6 V without counts for 500 ms → fault; watchdog 100 ms |
| 11 | Safety monitor | \|tilt\| > 6° → FAULT (latched) |
| — | Not applied | slew-rate limit (`ActuatorOutput` / `ACTUATOR_MAX_SLEW_PER_S` exists but is unused) |

Preconditions for any of this to drive: homed, AHRS settled (`got`), no latched fault, no page jog
running, and for PASSIVE/Follow all four load cells fresh.

---

## 6. Recommended next steps (in order of impact)

1. **Measure the actuator speed and set `ADRC_B0`.** Jog at full command and log the tilt rate in
   rad/s. Expect about 0.05–0.25 instead of 20. This removes the 2 s dead time and most of the
   overshoot.
2. **Measure the motion threshold and set `ACT_DEADBAND_V`** (≈ 12 V). Then shrink or drop the
   hold zone.
3. **Pass the speed cap as the ADRC's `Umax`** instead of clipping afterwards.
4. **Raise `MAX_TILT_DEG` to the homed caps** (or stop clamping `sp_override` with it), or reduce
   `HOMING_CUSTOM_DEG`, so the two agree.
5. **Step the AHRS only on a new IMU sample**, or skip the step when `imu_count` didn't change.
6. **Re-check the ACTIVE scaling** against the hold zone. Level 1 is effectively off for a centred
   person; raise the per-level offsets or the gain for sessions.
7. **Cap the Follow gain** well below the self-runaway point (≈ 0.06 °/mm by the estimate in §3.5),
   or add a person-tilt compensation term.
8. Later: tune the AHRS noise for the BNO08x; give roll and pitch separate ADRC tuning once their
   levers are measured.
