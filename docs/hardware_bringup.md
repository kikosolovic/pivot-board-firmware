# Hardware bring-up: IMU, actuators, axis mapping, tuning

First bring-up is easiest with the bench build (`env:bench`, docs/bench_build.md):
same drivers and wiring, no control loop.

How to wire, configure, test and tune the real board. Every constant named here is in
`include/build_config.h` unless a file is given. Flash with the PlatformIO arrow
(`env:release`, the default) and run **Upload Filesystem Image** once, and again after any
change in `web_src` (`python tools/gzip_web.py` first). The page is at `http://pivot.local`.

## 1. Connections

As wired on the board. Based on the team's KiCad sheet (`Pivot_expert_in_teams/Electrical files/Wiring diagram`);
the DFR0601 channels are swapped relative to the sheet, other deviations are marked **(!)**. Pins live in `include/pins.h` only.

```
                       ESP32-DEV 38-pin (ESP32-WROOM-32)
                  ┌─────────────────────────────────────────────┐
  I2C ────────────┤ GPIO21 SDA ─┐                               │
                  │ GPIO22 SCL ─┴─ Qwiic TCA9548A mux (0x70)     │
                  │                  ch0 ─ NAU7802 (0x2A) ─ LC FL │
                  │                  ch1 ─ NAU7802 (0x2A) ─ LC FR │
                  │                  ch2 ─ NAU7802 (0x2A) ─ LC BL │
                  │                  ch3 ─ NAU7802 (0x2A) ─ LC BR │
                  │                  ch4 ─ BNO08x (0x4A) (!)      │  IMU_MUX_CHANNEL = 4
                  │ 3V3 ── mux 3V3 (Qwiic powers the boards behind it)
                  │                                              │
  DFR0601 ch1 ────┤ GPIO26 ── PWM1                ACTUATOR 1 (M1)│
                  │ GPIO5  ── INA1                               │
                  │ GPIO4  ── INB1   (!) GPIO4 must not also be on GND (sheet draws it there)
  M1 encoder ─────┤ GPIO34 ── ENC_A  input-only: EXTERNAL pull-up│
                  │ GPIO35 ── ENC_B  input-only: EXTERNAL pull-up│
                  │                                              │
  DFR0601 ch2 ────┤ GPIO25 ── PWM2                ACTUATOR 2 (M2)│
                  │ GPIO18 ── INA2                               │
                  │ GPIO19 ── INB2                               │
  M2 encoder ─────┤ GPIO32 ── ENC_A  internal pull-up            │
                  │ GPIO33 ── ENC_B  internal pull-up            │
                  │ GND ── DFR0601 GND, encoder ENC-, mux GND, PSU grounds (common!)
                  │ 5V/VIN ── 5 V PSU (!) not drawn on the sheet: the ESP32 needs a supply
                  └─────────────────────────────────────────────┘

  HRP-300-24 (24 V)  +V ──[ E-stop, NC ]── DFR0601 P+      -V ── DFR0601 P-  (and common GND (!))
  DFR0601 M1_A/M1_B ── actuator 1 MOTOR+/MOTOR-      M2_A/M2_B ── actuator 2 MOTOR+/MOTOR-
  Encoders: ENC+ from DFR0601 VCC, ENC- to GND
```

Things the KiCad sheet gets wrong or leaves open, and what the firmware assumes:

- **(!) DFR0601 pins differ from the sheet:** PWM1 26, INA1 5, INB1 4; PWM2 25, INA2 18,
  INB2 19; M1 encoder 34/35, M2 encoder 32/33. The sheet ties GPIO4 to GND: that wire must
  go, GPIO4 driven high while on GND is a short.
- **(!) The IMU is a BNO08x** (BNO080/085/086), not the MMA8451 drawn on the sheet (which
  is also not connected there). The firmware expects it on mux channel 4 at 0x4A
  (`IMU_MUX_CHANNEL`, `IMU_I2C_ADDR`; 0x4B with the ADR pin high), on its own channel;
  the load cells are on channels 0–3. Directly on SDA/SCL works too: set
  `IMU_MUX_CHANNEL = -1`. The earlier ICM-20948 driver is still there: `IMU_TYPE`.
- **(!) Ground and supply:** the sheet has no wire from the 24 V `-V` / DFR0601 `P-` to
  the logic GND, and none to the ESP32's 5V/VIN. Both are needed.
- **Encoder voltage:** ENC+ comes from the DFR0601 VCC. If that is 5 V and the encoder
  outputs push-pull 5 V, put a divider (e.g. 10 k / 20 k) on each of the four encoder
  lines: ESP32 inputs are 3.3 V only. Open-collector encoders: pull up to 3V3 instead.
- **Pull-ups on GPIO34/35:** input-only pins, no internal pull-up: 4.7 k to 3V3.
- **Boot:** GPIO5 is a strapping pin. Fit 10 k pull-downs on PWM1/PWM2 (GPIO26/25) so the motors
  stay off while the ESP32 boots.
- **E-stop:** a normally-closed switch in the 24 V line to the DFR0601. The firmware
  does not read it (`pins::kEstop = -1`). With it open, a driven actuator does not move,
  which shows as a stall (Clear fault after closing it).
- The old 2x IBT-2 bench wiring is still supported: `#define ACT_DRIVER ACT_DRIVER_IBT2`.

## 2. What to configure

| When | Constant | What |
|---|---|---|
| Before power-up | `ACT_SUPPLY_V` | measured supply voltage (duty = V / supply) |
| | `ACT_VOLT_CAP` | voltage at full command. Start at 12 V, raise to 20 V once everything behaves |
| | `IMU_TYPE`, `IMU_I2C_ADDR`, `IMU_MUX_CHANNEL` | BNO08x at 0x4A on mux channel 4; -1 = directly on the bus |
| | `IMU_BODY_FROM_CHIP` | how the chip is mounted (step 3) |
| After the IMU check | `IMU_BODY_FROM_CHIP` | fix if a sign/axis is wrong |
| After the jog test | `ACT_ROLL_CHANNEL`, `ACT_ROLL_DIR`, `ACT_PITCH_DIR`, `ACT_ENC_SIGN`, `ACT_*_COUNTS_PER_DEG` | printed by the page (step 4) |
| After identification | `ACT_DEADBAND_V` | smallest voltage that moves the actuator |
| From the bench data / you | `ADRC_B0` | step 7 |
| Optional | `MAG_HARD_IRON`, `MAG_SOFT_IRON`, `IMU_USE_MAG` | step 8 |
| Already measured | `ACT_MM_PER_COUNT` (30.96 µm), `ACT_STROKE_COUNTS` (3228), `ACT_SOFT_LIMIT_COUNTS` (±1300 ≈ ±40 mm), `ACT_STALL_*`, `ACT_HOME_*` | from the bench code |

## 3. IMU check (first, everything else depends on it)

The BNO08x is polled every control tick (200 Hz, the rate the generated AHRS needs). Its
sensor hub sends accelerometer and calibrated gyroscope reports at 200 Hz
(`IMU_BNO_REPORT_US`) and the uncalibrated magnetometer at 20 Hz; the hub's own fused
orientation is not used. The driver converts to what the AHRS expects: NED body axes (x forward, y right, z down),
accel as the gravity vector (level and still = (0, 0, +9.81)), gyro rad/s, mag µT.

`IMU_BODY_FROM_CHIP = {+1, -2, -3}` means: body x = chip X, body y = −chip Y,
body z = −chip Z. That is the chip with **its X arrow toward the front and its
component side up**. Other common mounts:

| Chip mounted | `IMU_BODY_FROM_CHIP` |
|---|---|
| X to the front, component side up | `{+1, -2, -3}` |
| X to the front, upside down (component side down) | `{+1, +2, +3}` |
| X to the right, component side up | `{-2, +1, -3}` |
| X to the back, component side up | `{-1, +2, -3}` |
| X to the left, component side up | `{+2, -1, -3}` |

Open the **IMU** panel on the page and check, with the actuators off:

1. Flat and still: accel ≈ (0, 0, +9.8), `|accel|` ≈ 9.81, "z points down". If z is
   negative, flip the sign of the third entry.
2. Lift the **front** edge by hand: pitch goes **+**, accel x goes **negative**, gyro y
   **+** while moving. Wrong sign → flip the first entry; roll moves instead → x and y
   are swapped (see the table).
3. Press the **right** side down: roll goes **+**, accel y goes **positive**, gyro x **+**.
4. Turn the board clockwise seen from above: gyro z **+** while turning.

Then reflash and repeat until all four pass. Only then do the actuator test: it
measures directions with the IMU.

## 4. Actuator identification and axis mapping

The **actuators** panel jogs each physical actuator, unmapped. It works in IDLE, READY,
FAULT and MAINTENANCE (not while calibrating or balancing), only while a button is
held. The board stops by itself 300 ms after the page stops sending (closed tab,
lost Wi-Fi).

1. Platform empty. Set the jog speed low (30 % = 3.6 V of a 12 V cap).
2. Tap **+** and **−** on actuator 1: the drive shows ±V and the position counts change.
   Nothing moves → check the 24 V, EN wiring and the E-stop. Counts don't change → check
   the encoder wiring and pull-ups.
3. **Hold + on actuator 1 for about a second, release.** The Identification box shows
   which axis it tilts (roll or pitch), which way "+" tilts it, and counts per degree.
4. Same for actuator 2.
5. With both done, the page prints the mapping lines:
   ```
   constexpr uint8_t  ACT_ROLL_CHANNEL       = 1U;
   constexpr int8_t   ACT_ROLL_DIR           = +1;
   constexpr int8_t   ACT_PITCH_DIR          = -1;
   constexpr int8_t   ACT_ENC_SIGN[2]        = {+1, -1};
   constexpr float    ACT_ROLL_COUNTS_PER_DEG  = 118.4F;
   constexpr float    ACT_PITCH_COUNTS_PER_DEG = 96.2F;
   ```
   Paste them into `build_config.h`, rebuild, upload. Repeat the test: the page then says
   "Matches the configuration in this firmware".
6. **Deadband:** lower the jog speed until a held button no longer moves the actuator;
   the last voltage that moved it is `ACT_DEADBAND_V`.
7. **Set centre here** takes the current positions as 0 (soft limits around them) if
   you want soft limits before the first calibration. Calibration homes properly.

Meaning of the mapping: `ACT_ROLL_DIR = +1` means a "+" drive (RPWM) on the roll
actuator tilts roll + (right side down); `ACT_ENC_SIGN` makes the count rise during a
"+" drive. The control code then only ever sees "u > 0 tilts the axis +, counts grow
with +tilt".

Alternatives if this is awkward: swap the two motor wires (M+/M-) or the two encoder
wires (A/B) instead of changing a sign, or swap the actuator cables between the IBT-2s
instead of changing `ACT_ROLL_CHANNEL`. Then the constants stay at their defaults.

## 5. Homing and calibration on the real board

**Calibrate** (platform empty) runs:

1. zero the load cells (2 s)
2. **home**: both actuators to their "−" end stop (no count for 0.5 s), then half a stroke
   (1614 counts) forward; that is count 0. The tilt fault is ignored while homing
   because the end stops can tilt past 6°. Timeout 20 s → actuator fault.
3. settle 0.5 s, measure the IMU level offset (2 s)
4. **one circle at `MAX_TILT_DEG`** (3°, 20 s), then right, left, level, front up, front
   down, level (2.5 s each)
5. back to level, checks, READY

With `CAL_SWEEP_USE_ADRC 0` (default) the sweep is driven by a position loop on the
encoders (`ACT_*_COUNTS_PER_DEG`, full speed when 1.5° away: `CAL_POS_FULL_SPEED_DEG`).
It needs no `ADRC_B0`, only the counts per degree from step 4. Watch it on the page's
AHRS chart: the circle should show as two sine waves 90° apart with ±3° amplitude.
If the amplitude is off, the counts per degree are off (ratio = 3 / amplitude).

With `CAL_SWEEP_USE_ADRC 1` the sweep runs through the IMU and the ADRC, as in the final
system; use it once `ADRC_B0` is set to check tracking.

Protections that are always on: soft limits ±1300 counts once homed, stall (> 6 V with
no count for 0.5 s → actuator fault), 100 ms watchdog (control task stops commanding →
coast), 50 ms coast before reversing, tilt fault at 6°. After an actuator fault, find
the cause, then **Clear fault**. Jog works in FAULT, so a platform stuck past the tilt
limit can be driven back.

## 6. Bring-up order

1. IMU alone (step 3), actuators unpowered (E-stop open).
2. Jog each actuator at 30 % (step 4), fix the mapping, reflash.
3. Calibrate with `CAL_SWEEP_USE_ADRC 0`. Check the circle amplitude.
4. Set `ADRC_B0` (step 7), Calibrate with `CAL_SWEEP_USE_ADRC 1`, compare.
5. Passive with someone on the board, E-stop in reach.
6. Active.

## 7. Tuning

| Parameter | What it does | How to set it |
|---|---|---|
| `ADRC_B0` | the controller's model of the plant: tilt rate at full command [rad/s] | **b0 = actuator speed at `ACT_VOLT_CAP` [mm/s] ÷ lever arm [mm]** per axis. Or measure directly: jog at 100 % and read the tilt rate on the AHRS (°/s ÷ 57.3). Err on the high side (too low → unstable, too high → sluggish). |
| `ADRC_WC` | closed-loop bandwidth [rad/s] | start 3–5. Raise until it overshoots or buzzes, then back off ~30 %. Must stay well below 1/τ of the actuator (τ ≈ 25 ms → 40 rad/s). |
| `ADRC_WO` | observer bandwidth [rad/s] | 3–5 × `ADRC_WC`. Too high → noisy u (IMU noise). |
| `ACTUATOR_MAX_SLEW_PER_S` | how fast u may change | 2 = 0 → full speed in 0.5 s. Lower if starts/stops are jerky. |
| `ACT_VOLT_CAP` | top speed | 12 V first, 20 V later. b0 scales with it: change both together. |
| `ACT_DEADBAND_V` | friction compensation | step 4.6. |
| `PASSIVE_TILT_DEG_PER_MM`, `BALANCE_TILT_DEG_PER_MM` | how far the board tilts per mm of CoP | feel / mechatronics. |

The same gains are used for roll and pitch (`control_task.cpp`, `AdrcTuning{...}`
twice). If the lever arms differ, give each axis its own b0 there.

On the page, the ADRC panel shows r, y, the observer estimate x1 and u. Good tuning:
y follows r with little lag and no overshoot, x1 lies on top of y, u is smooth.

## 8. Magnetometer

Roll and pitch do not need it. By default (`IMU_USE_MAG 0`) the AHRS gets a synthetic
field consistent with gravity, so motor currents and steel cannot disturb roll/pitch;
yaw then only drifts. Turn it on only if heading is needed:

1. Calibrate on the **assembled** board (the motors, steel frame and wiring bend the
   field: hard iron = a constant offset, soft iron = a distorted sphere). The platform
   only tilts a few degrees, so the whole board has to be turned by hand.
2. On the page: **Magnetometer calibration → Start**, slowly turn the board so each
   axis points up and down and around (a figure-of-eight in all directions), aim for a
   span of ~100 µT on each axis, **Stop**.
3. Paste the printed `MAG_HARD_IRON`, `MAG_SOFT_IRON` and `#define IMU_USE_MAG 1`.
4. Check: level, turning slowly through 360°, the field magnitude should stay ~50 µT and
   yaw should change smoothly by 360°. Run the actuators: if yaw jumps when they move,
   keep the magnetometer off or move the IMU away from the motors.

The page uses a min/max (diagonal) fit. A full ellipsoid fit (e.g. MATLAB `magcal` on a
logged recording) is more accurate; its offset and matrix go into the same constants.

## 9. Files

- `src/hal/imu.cpp`: BNO08x driver (Adafruit BNO08x library), ICM-20948 / MMA8451 drivers, axis mapping, mag.
- `src/hal/actuators.cpp`: IBT-2 driver: PWM (LEDC, 20 kHz), encoders (PCNT, x4),
  homing, soft limits, stall, watchdog. The simulator variant is in the same file.
- `src/control/control_task.cpp`: jog, encoder-mode calibration sweep.
- `web_src/app.js`: jog buttons, identification, IMU check, mag calibration.
