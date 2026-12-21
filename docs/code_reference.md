# PIVOT board firmware: code reference

This describes what the code does, taken from the source alone (`src/`, `include/`, `lib/control/`,
`tools/`, `platformio.ini`). Constants are quoted with their current values from
`include/build_config.h`.

---

## 1. Hardware and build targets

**Board:** ESP32-WROOM-32 (classic ESP32, no PSRAM), Arduino framework, one 3 MB app slot
(`huge_app.csv`, no OTA), LittleFS for the web page.

| Peripheral | Part | Connection |
|---|---|---|
| Load cells ×4 | NAU7802 24-bit ADC, 320 SPS, gain 128 | I²C 400 kHz via TCA9548A mux (0x70), channels FL=3, FR=1, BL=2, BR=0 |
| IMU | BNO08x (accel + calibrated gyro, mag optional) | I²C 0x4A on mux channel 4 |
| Actuators ×2 | Linear, self-locking, Hall quadrature encoders | DFRobot DFR0601 H-bridge (PWM 20 kHz / 10 bit + INA/INB), encoders on PCNT |
| E-stop | Switch in actuator power line | Not read by firmware (`pins::kEstop = -1`) |

Pins: `include/pins.h`. Drivers for ICM-20948, MMA8451 and IBT-2 are kept behind `IMU_TYPE` /
`ACT_DRIVER`.

**PlatformIO environments**

| env | What it builds |
|---|---|
| `release` (default) | Control core + game-server link + web page. `PIVOT_WEB_DEBUG_FORCED=1`, log level 3 |
| `web` | Alias of `release` |
| `debug` | Same with debug logging |
| `sim` | `release` with simulated IMU, load cells, actuators, E-stop (`src/sim`) |
| `bench` | Control core + web page + Wi-Fi/BLE provisioning, **no game server** |
| `native` | Host unit tests (Unity), pure-logic files only |

Pre-build script `tools/patch_asynctcp.py` patches AsyncTCP so an out-of-memory on accept refuses
the connection instead of aborting. Linker flag `--wrap=shtp_close` guards a NULL crash in the
BNO08x library on re-init.

---

## 2. Architecture

```
                core 1                                         core 0
┌──────────────────────────────────────┐        ┌────────────────────────────────────────┐
│ bench_i2c  (prio 19, 100 Hz)         │        │ net  (prio 10, 10 ms tick)             │
│  owns I²C: IMU read, 4 load cells,   │        │  Wi-Fi, BLE provisioning, SNTP         │
│  re-init, I²C scan → SensorFrame     │        │  GatewayClient (TCP/TLS)               │
├──────────────────────────────────────┤  ipc   │  UDP LIVE, ring buffer, clock sync     │
│ bench_io   (prio 20, 100 Hz)         │ ─────► │  publishes NetStatus for the page      │
│  AHRS → safety → op state → homing / │ samples├────────────────────────────────────────┤
│  jog / Follow / session / pattern →  │ events │ async_tcp (AsyncWebServer)             │
│  ADRC → actuators; 28 B sample/tick  │ ◄───── │  page + /api/*  → bench_io::json/jog/  │
└──────────────────────────────────────┘ cmds   │  command                               │
   esp_timer "act_wd" (20 ms): actuator watchdog └────────────────────────────────────────┘
```

**Boot (`src/main.cpp`)**
1. Load NVS config (`config_store::load`).
2. Power-cycle reset: on a power-on reset, increment the NVS boot counter; 3 quick power cycles
   (counter cleared after 10 s uptime) → forget Wi-Fi.
3. Release: random `boot_id` → `ipc::init()` → `bench_io::start()` → `net_task::start()`.
   Bench: `bench::start()` (bench_io + `bench_net` task).
4. `loop()` deletes itself; everything runs in pinned tasks.

**Shared state between tasks**
- `bench_io` ↔ web: `Shared g_s` under a mutex; the web task copies it and formats JSON outside
  the lock.
- Sensor task → control task: `SensorFrame g_frame` under a spinlock (copied each tick).
- Control ↔ network (`src/app/ipc.*`):
  - `sampleQueue` (200 × 28 B, allocated after BLE frees its memory), `eventQueue` (16),
    `commandQueue` (8). The control side never blocks; a full queue drops and flags.
  - Atomics: `g_stream_on`, `g_mode`, `g_difficulty` (server → control); `g_op_state`, `g_fault`,
    `g_last_seq`, `g_conn_state` (→ network/page).
  - `NetStatus` snapshot (network → page).

---

## 3. Control core (`src/bench/bench_io.cpp`)

Both the release and bench builds use this file. Everything runs at **100 Hz** (`BENCH_RATE_HZ`,
10 ms).

### 3.1 Sensor task `bench_i2c`
Each pass (10 ms grid, re-anchored if late):
1. Handles requests: I²C scan, full re-init (page). Otherwise automatic recovery while nothing moves
   (`g_allow_autoinit`): re-init the IMU if down (every 5 s), or one load cell at a time if down or
   stale > 1 s (every 2 s per cell).
2. `imu.read()`, then `LoadCells::poll()` for all four cells.
3. A dead IMU (no data for 1 s) is marked down for re-init.
4. Publishes `SensorFrame`: newest IMU sample + counter, load-cell reading + per-cell conversion
   counters, timing stats.

### 3.2 Control task `bench_io`, per tick
1. **Commands**: page queue (`handleCmd`), page "Clear fault", server commands (`serverCommand`).
2. **Load cells**: for each new conversion, two EMAs on raw counts: `lc_filt` (α 0.05, display/tare)
   and `lc_fast` (α 0.3, control).
3. **Attitude**: if the IMU sample is ≤ 50 ms old, step the AHRS. After an IMU gap > 1 s the AHRS is
   reset. The angle is valid (`got`) after 100 fed ticks (1 s). Roll/pitch = AHRS − saved level
   offsets (`imu_off`).
4. **Self-test**: IMU valid and all 4 cells fresh → `IDLE`; otherwise after 8 s →
   `FAULT(SELF_TEST_FAILED)`.
5. **Safety** (`SafetyMonitor::check`, §4.4): the first new fault is latched, posted as an EVENT,
   and stops any homing.
6. **Session source**: the server's STATE, or the page override (`SessCtl`: Server / Off / Passive
   / Active + level).
7. **Homing sequence** (§3.3), **jog deadman** (300 ms), Follow targets.
8. **Op state**: `FAULT` if latched, else `CALIBRATING` if homing, else `PASSIVE`/`ACTIVE` if
   streaming, else `IDLE`. Every change posts `STATE_CHANGED`.
9. **Disturbance** step (ACTIVE only, eases to zero otherwise).
10. **Session drive** needs homed + IMU (+ load cells for PASSIVE), and no page jog/pattern
    running.
11. **Pattern** (pre-programmed sequence) update; posts a `PATTERN` event on start/stop/change.
12. **ADRC** (Follow, session or pattern), with the hold zone (§3.4).
13. **Actuator write**: exactly one write per channel per tick. Priority: homing sequence > Follow
    / session / pattern > axis jog > raw channel jog > 0.
14. **Telemetry sample** → `ipc::postSample` (§5.2).
15. **Publish** to `Shared`; every second, timing stats. Every 2nd tick, a graph sample into a
    128-entry ring for the page.

### 3.3 Homing / calibration sequence
IMU-based, starting from a platform levelled by hand:

| Step | Action |
|---|---|
| Settle (1 s) | Load-cell tare = current `lc_filt`; encoders zeroed; limits cleared. IMU level is **not** changed (it comes from NVS) |
| Sweep ×4 | Drive one axis at `speed` until the IMU tilt reaches the target. The encoder count there becomes that side's limit. Fails on: IMU lost > 100 ms, actuator fault, tilting the wrong way, < 20 counts of travel, 15 s timeout |
| Centre | After sweeps 1 and 3: encoder position loop back to 0 |
| Final centre | Both axes to 0, then **homed**; per-channel encoder limits are pushed to the driver |

- **Custom** (page "Home", server `CALIBRATE`): actuator 1 + 4°, − 2°, actuator 2 − 4°, + 3.5°
  (`HOMING_CUSTOM_DEG`). These become per-side caps (`g_home.cap`).
- **Symmetric** (page "Home ± max tilt"): ±0.5…10° on both axes.
- Position loop `posCmdAt`: |u| between 0.55 (actuators need > 12 V) and `speed`, ±10 counts
  tolerance.
- Server `CALIBRATE` runs at 60 % speed. When it ends, the board sends `CALIBRATION_RESULT`; on
  success tare + scale are saved to NVS.

### 3.4 Motion modes

| Mode | Target tilt (physical: right-side-down, back-down) | Speed cap |
|---|---|---|
| **Follow load** (page jog `t=4`) | `gain × CoP` (gain 0…0.2 °/mm, default 0.02), clamped to homed max | page slider |
| **PASSIVE** | Same law on the measured CoP | `SESSION_UMAX_BY_LEVEL[difficulty]` (60…100 %) |
| **ACTIVE** | Same law on the **disturbed** loads: each cell = kg + offset × body weight | by difficulty |
| **Pattern** | Waypoints × homed cap × 0.8 (`SEQ_AMPLITUDE`) | page slider / server arg (default 60 %) |

- CoP: `x = 200·((FR+BR)−(FL+BL))/total`, `y = 200·((FL+FR)−(BL+BR))/total` (mm, `HALF_SPAN_MM`).
- "Someone on" uses hysteresis: on at ≥ 4 kg, off after < 2 kg for 300 ms. When off, the target is
  level.
- The physical target maps to axis setpoints with `ACT_ROLL_CHANNEL`, `ACT_*_DIR` and
  `FOLLOW_CH_SIGN`, then is clamped to the homed per-side cap.
- **ADRC hold zone**: when both axes are within 0.3° of the setpoint, output is 0 and the observer
  is re-seeded. It leaves the zone past 0.6°. This stops stick-slip hunting.
- The ADRC is reset to the measured angle when it is switched on, so there is no kick.

**Patterns** (`src/control/motion_pattern.h`, cosine ease, 3 s move + 1.5 s dwell):
1. left → right → centre → front → back → centre
2. circle (16 s per lap, radius eased in)
3. corners FL → FR → BR → BL

A pattern needs homed and no fault. It stops on fault or lost homing, and pauses while a jog runs
or the IMU is out.

**Disturbance** (`src/control/disturbance.*`, ACTIVE): one random cell at a time (never the same
twice in a row) gets a positive offset of 50–100 % of `kDifficultyMaxBw[level]` (8/16/24/32/40 %
body weight). It ramps in with smoothstep (1.0 s at level 1 … 0.5 s at level 5); ramp + hold lasts
3–8 s. It is sent as the vector `dist_x/y` (mm) in every sample.

### 3.5 Page commands (`bench_io::Cmd`)
`stop` (also sets session Off until changed), `home`, `home_custom`, `zero` (centre here, not
homed), `clear`, `tare`, `scale_cell` (cell, kg), `scale_total` (kg), `level` (IMU offsets → NVS),
`save` (tare + scale → NVS), `scan`, `reinit`, `stall` (stall detection on/off), `pattern`
(type, speed). Everything except `stop`/`scan` is refused while homing runs.

---

## 4. Control building blocks (`src/control/`)

### 4.1 AttitudeEstimator → `lib/control/pivot_ahrs_ert_rtw` (Simulink Kalman AHRS)
- Inputs: accel (m/s², gravity +z when level), gyro (rad/s), mag (µT), NED body frame. Outputs:
  roll, pitch, yaw, rates.
- The filter was generated for 5 ms. `setPeriod(0.01)` overwrites `pSensorPeriod`/`pKalmanPeriod`
  before and after every step. The generated code reads both on every step. The only leftover
  5 ms term (period² on the gyro noise in the measurement covariance) is negligible.
- With `IMU_USE_MAG 0` (default) the mag input is a synthetic field consistent with gravity, so
  roll/pitch cannot be pulled by magnetic disturbances (yaw drifts).

### 4.2 AdrcBalanceAlgo → `lib/control/pivot_adrc_ert_rtw` (Simulink ADRC)
- One generated singleton. Each axis keeps its own state and inputs and swaps them in around
  `pivot_adrc_step()`.
- Tuning per axis: `b0=20`, `Kp=wc=8`, `λ1=2·wo`, `λ2=wo²` (`wo=40`), `Umax=1`, `Ts=0.01`. The
  output is normalised to [−1, 1].
- The board always uses `sp_override` (setpoint from §3.4). Setpoints are clamped to
  ±`MAX_TILT_DEG` (3°). The built-in CoP laws (`follow_cop`, disruption-shift) are unused.

### 4.3 Actuator driver (`src/hal/actuators.cpp`, `HBridgeActuators`)
- `write(axis,u)` / `writeChannel(ch,u)` → volts = `u × 24 V` → PWM duty. |u| < 0.002 counts as off.
- Protections inside `drive()`:
  - output 0 on fault
  - **soft limits** once homed: homing-measured per-channel limits, else ±1300 counts; outward
    moves are refused, inward moves allowed
  - **reversal dead time** 50 ms
  - **stall**: > 6 V for 500 ms with no encoder count → `kActStall1/2` (switchable)
- **Watchdog** (esp_timer, 20 ms): no command for 100 ms → both outputs off.
- Encoders: PCNT ×4 quadrature, accumulating, 10 µs glitch filter; 30.96 µm/count, stroke 3228
  counts.
- Also has an end-stop homing routine (`home()`) and an `ActuatorOutput` slew limiter (§10).

### 4.4 SafetyMonitor (`src/control/safety_monitor.cpp`)
Returns the highest-priority fault present this tick:

| Prio | Fault | Condition |
|---|---|---|
| 1 | `ESTOP` | E-stop latched/active (not wired on this board) |
| 2 | `ACTUATOR_FAULT` | driver stall / homing fault |
| 3 | `IMU_TIMEOUT` | no valid AHRS angle for 1.5 s |
| 4 | `SENSOR_NAN` | NaN roll/pitch or load |
| 5 | `TILT_LIMIT` | \|roll\| or \|pitch\| > 6° (skipped while homing) |
| 6 | `LOAD_CELL_TIMEOUT` | not all 4 cells fresh for 500 ms (after they were up once) |
| 7 | `CELL_SATURATED` | \|raw\| ≥ 8.3 M counts |
| 8 | `LOAD_SANITY` | total outside −10…250 kg (PASSIVE/ACTIVE only) |
| 9 | `LOOP_OVERRUN` | 10 consecutive late ticks |

A fault is **latched** until page "Clear" or server `CLEAR_FAULT`. Clearing succeeds only if
nothing other than E-stop or an actuator fault is still present.

---

## 5. Sensors (`src/hal/`)

### 5.1 Load cells (`load_cells.*`, `nau7802.*`)
- `begin()` blocks (reset, LDO 3.3 V, gain 128, 320 SPS, AFE calibration). `beginCell(i)`
  re-initialises one cell.
- `poll()` never waits: per cell, select the mux channel, check data-ready, read 24 bits, apply
  `LOAD_CELL_SIGN` (BR is inverted).
- `kg = max(0, (raw − tare)/scale)`. `fresh` = every cell converted within 100 ms.
- Defaults: `DEFAULT_LC_TARE/SCALE` (measured 2026-12-15). NVS values are used only if they were
  saved with the current `LC_CAL_VERSION` (4).

### 5.2 IMU (`imu.*`, BNO08x driver)
- Its own SH-2 callback decodes every report (the library keeps only the last one per packet).
  Reports: accelerometer + calibrated gyroscope; uncalibrated mag only if `IMU_USE_MAG`.
- `read()` reads up to 8 SHTP packets and stops once a new accel **and** gyro have arrived (it
  drains everything if called > 15 ms late). It returns false if the data is > 40 ms old or
  |g|² < 4.
- Detects hub self-resets (`wasReset`) and re-enables the reports.
- Chip → body: `IMU_BODY_FROM_CHIP = {+1,−2,−3}`; accel is negated to the AHRS convention.

---

## 6. Network (`src/net/`, release only)

### 6.1 `net_task` (core 0, every 10 ms)
1. Clear the boot counter after 10 s; `wifi_mgr::tick`; handle a pending "forget Wi-Fi".
2. **BLE policy** (`blePolicyWantsOn`): BLE on if there are no credentials, Wi-Fi has failed for
   `wifi_fail_min` (3 min), or it is within `ble_boot_window_min` (5 min) of a provisioning boot.
   Never during CALIBRATING/PASSIVE/ACTIVE. BT memory is freed for good after a run, so
   "wanted again" means a **reboot into provisioning** (RTC magic `"PROV"`).
3. Once BLE is off: `allocBuffers()` allocates the sample queue and ring buffer (4 × 7 KB), creates
   `GatewayClient`, and starts the web server and mDNS.
4. SNTP at Wi-Fi up (for TLS certificate dates; waits up to 15 s).
5. Secure/plain switch from the page → reconnect.
6. `drainEvents` → EVENT frames (CMD_RESULTs also update the dedup table); `GatewayClient::tick`;
   `drainSamples`.
7. Connection state machine; UDP packets/s; `NetStatus` every 200 ms.

### 6.2 Provisioning (`ble_prov.*`, `wifi_mgr.*`)
- ESP-IDF network provisioning over BLE, security 1, PoP `"pivot-pop"`, name `PIVOT_xxxxxx`
  (MAC).
- Custom endpoint `pivot-config`: JSON `{device_id, device_token, server_host, udp_port, tcp_port}`
  → NVS. Replies `{"ok":true}` / `{"ok":false,"err":…}`.
- BLE stays up for 15 s after Wi-Fi succeeds so the app can read the result.
- Wi-Fi: STA, power save off, auto-reconnect plus a manual retry every 20 s. mDNS `pivot.local` +
  NetBIOS `pivot`, restarted on every connect.

### 6.3 Transport (`transport.cpp`)
- **Secure (default)**: `NetworkClientSecure`, ESP-IDF CA bundle, SNI/hostname
  `pivot.donatotvos.com` (whatever `server_host` resolves to). 10 s connect + handshake timeout.
  The TLS session is freed between connections.
- **Plain**: TCP with no-delay. The HELLO carries flag `BENCH`.

### 6.4 GatewayClient (`gateway_client.cpp`)
States: `Disconnected → AwaitNonce → AwaitState → Registered`.

| Event | Action |
|---|---|
| connect fail / disconnect | retry after backoff 500 ms, doubling up to 5 s; reset to 500 ms on registration |
| `NONCE` (16 B) | send `HELLO` = device_id, boot_id, fw, flags + HMAC-SHA256(token, nonce ‖ fields) |
| `STATE` (39 B) | stream_on, batch interval, sample rate (fixed 100 Hz, warns otherwise), mode, difficulty, 32 B live key (required in secure mode → UDP AES key). First STATE: registered, **resend everything unACKed**, first batch at once, resolve the UDP host |
| `ACK` (boot_id, seq) | drop ring samples ≤ seq |
| `PING` (t1) | first one sets the epoch clock; reply `PONG` (t1, t2 receive, t3 send) |
| `CMD` | dedup → command queue → control core; queue full → `CMD_RESULT busy` |
| `STATUS_REQ` | reply `STATUS` (op state, fault, uptime, RSSI, stream_on, unacked, last ack, free heap, fw) |
| timeouts | no NONCE/STATE within 10 s; nothing from the server for 15 s; bad or > 600 B frame; write fail |

Every `batch_interval_ms` (default 2000) the board sends all samples after `last_sent` in `BATCH`
frames of ≤ 500 samples, each HMAC-tagged.

### 6.5 UDP LIVE (`udp_live.cpp`)
5 samples per packet → 20 packets/s, only while registered + stream_on + Wi-Fi up. No retry.
- Secure: `header | counter u32 | AES-256-GCM(samples) | tag 16` (nonce = device_id ‖ boot_id ‖
  counter). 172 B.
- Plain: `header | samples | HMAC tag 8`. 160 B.

### 6.6 Clock (`clock_sync.cpp`)
`nowUs = esp_timer + offset`. The offset is set **once**, from the first PING (no later
correction). Until then samples carry `CLOCK_UNSYNCED`.

### 6.7 Command dedup (`src/app/command_handler.cpp`)
The last 64 `cmd_id`s are kept. A repeated id that is still pending is ignored; a repeated id that
is done is answered again from the table without running twice.

---

## 7. Wire protocol v2 (`src/protocol/wire_format.h`)

Little-endian, packed. TCP frame = `u32 length | u8 type | payload` (length = 1 + payload).

**Sample (28 B):** `t_us u64 | seq u32 | cop_x, cop_y i16 (0.1 mm) | roll, pitch i16 (0.01°, wire
convention: + right side down / + front down) | dist_x, dist_y i16 (0.1 mm) | op_state u8 |
difficulty u8 | flags u16`.
Flags: `SENSOR_FAULT`, `CELL_SATURATED`, `CLOCK_UNSYNCED`, `QUEUE_DROPPED`, `DISTURBANCE`,
`CALIBRATING`, `PATTERN`.

**Message header (12 B):** `version=2 | msg_type (1 LIVE, 2 BATCH) | count u16 | device_id u32 |
boot_id u32`.

| Frame | Dir | Payload |
|---|---|---|
| 1 NONCE | S→B | 16 B |
| 2 HELLO | B→S | device_id, boot_id, fw u16, flags u8 (bit0 Wi-Fi power save, bit1 bench) + 32 B HMAC |
| 3 STATE | S→B | stream_on u8, batch_ms u16, rate_hz u16, mode u8, difficulty u8, live_key[32] |
| 4 BATCH | B→S | header + N samples + 8 B HMAC tag |
| 5 ACK | S→B | boot_id u32, seq u32 |
| 6 PING / 7 PONG | S→B / B→S | t1 / t1, t2, t3 (u64 µs) |
| 8 CMD | S→B | cmd_id u32, cmd u8, args (≤ 4 kept) |
| 9 EVENT | B→S | t_us u64, seq_at u32, event u8, args |
| 10 STATUS_REQ / 11 STATUS | S→B / B→S | poll_id / 23 B status |

**Commands:** `2 CALIBRATE`, `7 CLEAR_FAULT`, `9 PATTERN (type, speed %)`.
**Events:** `1 STATE_CHANGED (from,to)`, `2 CMD_RESULT (cmd_id, ok, reason)`,
`3 CALIBRATION_RESULT (ok, reason, roll_off, pitch_off)`, `4 FAULT (code)`,
`5 PATTERN (type, speed)`.
**Reasons:** 0 ok, 1 invalid state, 2 bad args, 3 unknown, 4 busy, 5 not implemented, 6 failed.
**Op states:** 0 BOOT, 1 SELF_TEST, 2 IDLE, 3 CALIBRATING, 5 PASSIVE, 6 ACTIVE, 8 FAULT
(4, 7, 9, 10 are reserved).

---

## 8. Data path and outage behaviour

```
control 100 Hz ─► sampleQueue(200) ─► drainSamples ─┬─► SampleRing (1000 = 10 s, while stream_on)
                                                    └─► UDP LIVE (while registered)
SampleRing ──► BATCH every batch_ms ──► server ACK ──► ring.ack()
```
- **Wi-Fi/server lost**: recording continues into the ring. After reconnect + STATE, every unACKed
  sample is resent.
- **Ring full**: the oldest sample is overwritten and the next one is flagged `QUEUE_DROPPED`.
  The same flag is set when the control→network queue overflows.
- **Not kept**: EVENTs while offline (dropped), the ring on reboot (RAM only; the new `boot_id`
  restarts `seq`), anything while stream_on is off.

---

## 9. Storage (`src/storage/`)

NVS namespace `pivot`, schema 1. A schema mismatch resets everything except the credentials.

| Key | Content | Written by |
|---|---|---|
| `device_id`, `device_token`, `server_host`, `udp_port`, `tcp_port` | server credentials (token = HMAC key, never logged) | BLE `pivot-config` |
| `lc_tare`, `lc_scale`, `lc_cal_v` | load-cell calibration | page Save, server CALIBRATE |
| `imu_off_roll`, `imu_off_pitch` | IMU level | page "Set level here" only |
| `net_secure` | TLS (1) / plain (0) | page |
| `ble_boot_min`, `wifi_fail_min`, `web_debug` | settings | — |
| `boot_counter` | quick power-cycle counter | `main.cpp` |

Wi-Fi SSID/password are stored by ESP-IDF itself.

---

## 10. Web interface (`src/bench/bench_web.cpp`, `web_src/bench.html`)

AsyncWebServer on port 80. The page is `data/bench.html.gz` in LittleFS (built with
`tools/gzip_web.py`).

| Endpoint | Purpose |
|---|---|
| `GET /` | page (or a placeholder if LittleFS is empty) |
| `GET /api/b?s=<seq>` | JSON: status of every subsystem + up to 40 graph samples newer than `seq`. The page polls every 200 ms |
| `POST /api/jog` | `t` 0 act1, 1 act2, 2 roll, 3 pitch, 4 follow; `v` −1…1; `p` press id; `g` follow gain. Must repeat < 300 ms (the page sends every 100 ms) |
| `POST /api/cmd` | `c=<command>` (§3.5), `cell`, `kg`; `c=session m=server/off/passive/active l=1..5`; release only: `c=secure on=0/1` |

---

## 11. Tools and tests

**`tools/`:**
- `log_loadcells.py`: polls `/api/b` and writes raw counts to CSV.
- `loadcell_offsets.py`: fits tare and scale from that CSV plus the applied weights.
- `gzip_web.py`: builds `data/bench.html.gz`.
- `patch_asynctcp.py`: see §1.

**`test/` (native):**
- `test_codec`: byte-exact against the Python simulator, HMAC, frame parser.
- `test_ring_buffer`
- `test_disturbance`
- `test_state_machines`: connection state machine, BLE policy, CMD dedup, safety priority.

Not covered: gateway reconnect/resend, `net_task`, `udp_live`, AHRS/ADRC, HAL, `bench_io`.

---

## 12. Known gaps in the code

- **No slew-rate limit is applied.** `ActuatorOutput` (`ACTUATOR_MAX_SLEW_PER_S`) is never used;
  only the speed caps limit |u|.
- **End-stop homing is dead code.** `homing_req` is never set to true, so `IActuators::home()` and
  its `kActHomeTimeout/NoReverse/HomeEnc*` faults never run.
- **3° ADRC clamp vs 4° custom homing.** `AdrcBalanceAlgo` clamps setpoints to `MAX_TILT_DEG`
  (3°), but custom homing allows caps up to 4°, so targets beyond 3° are cut to 3°.
- **Stale rate comments and constants.** `CONTROL_RATE_HZ = 200`, `CONTROL_TICKS_PER_SAMPLE`,
  `AHRS_SETTLE_TICKS = 200`, the "MUST be stepped at 200 Hz" comment
  (`attitude_estimator.h`), and the `bench.h` "200 Hz" note all describe an old design. Everything
  runs at 100 Hz.
- **IMU report rate vs read rate.** The release build asks the BNO08x for 200 Hz reports
  (`IMU_BNO_REPORT_US = 5000`, 100 Hz only in bench), but reads it at 100 Hz.
- **The web API has no authentication.** Anyone on the LAN can jog the actuators, start sessions
  or patterns, or switch the server link to plain TCP.
- **Fixed BLE proof-of-possession.** `pivot-pop` is the same for every device (TODO in the code).
- **One-shot clock sync.** The clock is set only by the first PING; drift is never corrected.
