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
| **Actuators** | Speed slider (% of `ACT_VOLT_CAP`), hold **−/+** per physical actuator (keys 1/Q, 2/W, Esc = stop), live counts, mm and volts. **Home** (to the "−" end stops, then half a stroke out), **Set centre here**, **Clear fault**. |
| **Identify actuators** | **Test actuator N** drives "+" for 1 s, measures the encoder and IMU change, then drives back. After both tests it prints the six mapping lines for `build_config.h`. **Tilt by axis** jogs roll/pitch through the mapping in the firmware, to check it. |
| **IMU** | Roll, pitch, gravity vector, gyro rates, raw magnetometer, read rate. **Set level here** stores the level offsets. Axis check: front up → pitch +, right side down → roll +. |
| **Load cells** | All four cells: raw, filtered, tare, counts/kg, kg, conversions per second. Also a platform view with the centre of pressure, and total kg. **Tare** (empty platform). Known weight on the platform → **scale all**, or on one cell → **FL/FR/BL/BR**. **Save to board** writes tare, scale and IMU level to NVS, where the release build reads them. |
| **Graphs** | 10 s at 50 Hz: tilt, the four load cells plus total, actuator positions, actuator volts. |
| **I2C bus** | **Scan** lists devices on the bus and on every mux channel. Expected: `bus: 70`, `ch0: 2A`, `ch1: 2A 69`, `ch2: 2A`, `ch3: 2A`. **Re-initialise sensors** after re-plugging. |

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
6. **Home**, then confirm both actuators stop at about 0 counts.

## IMU tilt on the page

The ICM-20948 gives the tilt through a complementary filter. Short term it follows the gyro
(fast, blind to acceleration). Long term it is pulled to the gravity direction with time
constant `IMU_TILT_TAU_S` (0.5 s), so gyro drift never builds up.

This is a simple check filter. The release build uses the full AHRS (`pivot_ahrs`, 200 Hz)
on the same driver.

## Files

| File | |
|---|---|
| `src/bench/bench.h` | API between the parts |
| `src/bench/bench_io.cpp` | core 1, 200 Hz: load cells, IMU, actuators, graph buffer, JSON |
| `src/bench/bench_net.cpp` | core 0: Wi-Fi + BLE provisioning, starts the web server |
| `src/bench/bench_web.cpp` | `/`, `GET /api/b?s=<seq>`, `POST /api/jog`, `POST /api/cmd` |
| `web_src/bench.html` | the page (no external files, works offline) |
| `src/hal/*` | the same drivers as the release build |
