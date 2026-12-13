# Bench build (`env:bench`)

A test firmware with the real drivers and nothing else. It has:

- BLE provisioning: the mobile app sets up Wi-Fi as usual.
- One page at **http://pivot.local** with actuator controls, sensor readings and graphs.

It has no control loop and no game server. **Nothing moves unless a button on the page
is held**: jog stops 300 ms after the page stops asking (`ACT_JOG_DEADMAN_MS`), and the
driver watchdog coasts after 100 ms without a command.

Wiring: docs/hardware_bringup.md, section 1 (KiCad sheet plus the deviations to fix).

## Flash

In PlatformIO pick the **env:bench** environment (status bar, or the PROJECT TASKS tree),
then:

1. **Upload**: `pio run -e bench -t upload`
2. **Upload Filesystem Image**: `pio run -e bench -t uploadfs`. Run `python tools/gzip_web.py`
   first if you changed `web_src/bench.html`.

Without step 2 the board serves a short "page missing" notice instead of the page.

Wi-Fi works as in the release build:
- No credentials: BLE opens as `PIVOT_xxxxxx` for the app.
- 3 quick power cycles: forgets the Wi-Fi network.
- Wi-Fi failing for 3 min: reboots into BLE.

The page starts once BLE is off.

To go back, pick **env:release** and upload. Both builds share `data/`, so there's no
need to re-upload the filesystem.

## The page

| Card | What it does |
|---|---|
| **Actuators** | Speed slider (% of `ACT_VOLT_CAP`), hold **−/+** per physical actuator (keys 1/Q, 2/W, Esc = stop), live counts, mm and volts. **Max tilt** (default 3°) and **Home**: the homing sequence below. **Clear fault**. |
| **Identify actuators** | **Test actuator N** drives "+" for 1 s, measures the encoder and IMU change, then drives back. After both tests it prints the six mapping lines for `build_config.h`. **Tilt by axis** jogs roll/pitch through the mapping in the firmware, to check it. |
| **IMU** | Roll, pitch, gravity vector, gyro rates, raw magnetometer, read rate. **Set level here** stores the level offsets. Axis check: front up → pitch +, right side down → roll +. |
| **Load cells** | All four cells: raw, filtered, tare, counts/kg, kg, conversions per second. Also a platform view with the centre of pressure, and total kg. **Tare** (empty platform). Known weight on the platform → **scale all**, or on one cell → **FL/FR/BL/BR**. **Save to board** writes tare, scale and IMU level to NVS, where the release build reads them. |
| **Graphs** | 10 s at 50 Hz: tilt, the four load cells plus total, actuator positions, actuator volts. |
| **I2C bus** | **Scan** lists devices on the bus and on every mux channel. Expected: `bus: 70`, `ch0: 2A`, `ch1: 2A`, `ch2: 2A`, `ch3: 2A`, `ch4: 4A`. **Re-initialise sensors** after re-plugging. |

## Suggested order

1. **Actuator power off.** Open the page and run **Scan**. Every device should be listed.
2. **IMU check:** tilt the platform by hand and confirm the signs. If one is wrong, fix
   `IMU_BODY_FROM_CHIP`.
3. **Load cells:** confirm each cell reacts when you press its corner, and that FL/FR/BL/BR
   match the page. If not, change `LOAD_CELL_MUX_CHANNEL`. Then **Tare**, put a known weight
   on, **scale all**, and **Save to board**.
4. **Actuator power on, speed 20–30%.** Tap **+** on each actuator and confirm counts move
   and go up. Then run **Test actuator 1** and **Test actuator 2**, paste the printed lines
   into `build_config.h`, rebuild and upload.
5. **Tilt by axis:** roll + should lower the right side, pitch + should raise the front.
6. **Level the platform** with the actuator 1/2 buttons, set **Max tilt**, press **Home** and keep clear.
   It should end with "homed" and the limits for both axes.

## Homing sequence

Starts from a platform levelled by hand. Needs the IMU (it refuses to start without IMU
data and aborts if the IMU drops out for 100 ms).

1. **Zero** (1 s still): load cell tare, IMU level, encoder counts = 0.
2. **Left/right:** pitch + (left) until the IMU reads +max tilt, then pitch − (right) to
   −max tilt, back to 0. **Up/down:** roll − (up) to −max, roll + (down) to +max, back
   to 0. The encoder counts where each side reached max tilt are that side's limits.
3. **Centre:** both axes back to encoder 0: **homed**.

Each tilt or return move times out after 15 s. Wrong direction (`ACT_*_DIR`), an encoder
that counts the wrong way or not at all (`ACT_ENC_SIGN`, wiring) and actuator faults
abort it with a message. **STOP** aborts it too.

Rules: until homed only the raw actuator 1/2 buttons move (to level the platform);
Tilt by axis needs homed. Once the limits are measured, the driver refuses every move
past them, whatever asks for it (jog, identification, the sequence). Speed: the voltage
slider (positioning never goes below `HOMING_MIN_CMD`, 13.2 V). Constants: `HOMING_*` in
`build_config.h`. Homing is lost on reboot.

## Follow load

The release PASSIVE mode without disturbances, on the bench. Toggle **Follow load** on the
Actuators card (needs homed). From the four load cells: CoP `x = 200 mm × ((FR+BR) − (FL+BL)) / total`
(+ right), `y = 200 mm × ((FL+FR) − (BL+BR)) / total` (+ front); target tilt = gain × CoP toward the
load (gain on the page, default 0.02 °/mm = `PASSIVE_TILT_DEG_PER_MM`), capped at the homed max tilt;
level when the total is under `FOLLOW_MIN_TOTAL_KG` (4 kg). The release ADRC (`AdrcBalanceAlgo`,
setpoint override, `ADRC_*` tuning) holds that tilt on the release AHRS angle; the speed slider caps
its output. Physical sides: actuator 1 + = right side down, actuator 2 + = front down
(`FOLLOW_CH_SIGN`). Never past the homing limits. Off with the button, STOP, Esc, leaving the tab, or
if the page stops sending keep-alives (`ACT_JOG_DEADMAN_MS`). IMU or a load cell out: it holds still.

## Tasks and timing

Everything runs at one rate, 100 Hz (`BENCH_RATE_HZ`). Two tasks on core 1:

- `bench_i2c` (priority 19) owns the bus. One pass every 10 ms: the IMU (BNO08x, accel + gyro
  at 100 Hz), then all four load cells (320 SPS each, so a new conversion every pass). The IMU
  read stops once a new accel and gyro pair is in; it only drains the whole queue when it was
  called late.
- `bench_io` (priority 20) runs every 10 ms and never touches I2C. It takes the newest sensor
  values and steps the release AHRS with its period set to 10 ms (`AttitudeEstimator::setPeriod`).
  It then runs homing / jog / Follow, with the release ADRC on a 10 ms step, and writes the actuators.

A load cell that stops converting is re-initialised on its own, one cell at a time, while the IMU
keeps being read. The IMU is only restarted after 1 s without data. The page shows the rates, IMU
gaps and BNO08x self-resets under Follow load.

The release build is unchanged: 200 Hz control with the AHRS at its generated 5 ms.

## IMU tilt on the page

The IMU gives the tilt through a complementary filter. Short term it follows the gyro
(fast, blind to acceleration). Long term it is pulled to the gravity direction with time
constant `IMU_TILT_TAU_S` (0.5 s), so gyro drift never builds up.

This is a simple check filter. The release build uses the full AHRS (`pivot_ahrs`, 200 Hz)
on the same driver.

## Files

| File | |
|---|---|
| `src/bench/bench.h` | API between the parts |
| `src/bench/bench_io.cpp` | core 1, 100 Hz: load cells, IMU, actuators, graph buffer, JSON |
| `src/bench/bench_net.cpp` | core 0: Wi-Fi + BLE provisioning, starts the web server |
| `src/bench/bench_web.cpp` | `/`, `GET /api/b?s=<seq>`, `POST /api/jog`, `POST /api/cmd` |
| `web_src/bench.html` | the page (no external files, works offline) |
| `src/hal/*` | the same drivers as the release build |
