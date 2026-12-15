# Build, flash, debug, test

> **Out of date in parts:** this page describes the v1 release (200 Hz `control_task`, wire v1, old pages). The current release is described in [release_v2.md](release_v2.md) and [protocol.md](protocol.md).

## Environments (`platformio.ini`)

| Env | Purpose | Notable flags |
|---|---|---|
| `release` (default) | Real board: BNO08x IMU + DFR0601 drivers, web page with mode buttons, jog and bring-up tools | `PIVOT_WEB_DEBUG_FORCED=1`, `PIVOT_WEB_CONTROL=1`, `PIVOT_LOG_LEVEL=3` (info). Bring-up: [hardware_bringup.md](hardware_bringup.md) |
| `web` | Same as `release` (kept for old scripts) | |
| `sim` | Simulated peripherals | `env:web` + `PIVOT_SIM=1`, see [simulator.md](simulator.md). Never on a real board |
| `debug` | Development | `PIVOT_WEB_DEBUG_FORCED=1`, `PIVOT_LOG_LEVEL=4`, `build_type = debug` |
| `native` | Host unit tests | `PIVOT_NATIVE=1`; builds only the pure-logic sources |

Shared ESP32 settings: board `esp32dev`, Arduino-ESP32 v3 (IDF 5.5), `-std=gnu++17`, partitions
`huge_app.csv` (one 3 MB app slot, no OTA; 896 KB LittleFS), LittleFS, `HTTPCLIENT_NOSECURE`. Our own sources also get
`-Wall -Wextra -fno-exceptions -fno-rtti`. Libraries: ArduinoJson 7, ESP32Async ESPAsyncWebServer +
AsyncTCP, Adafruit ICM20X + BusIO + Unified Sensor (IMU).

```bash
pio run -e release -t upload          # build + flash
pio device monitor                    # 115200 baud, exception decoder on
pio run -e debug -t upload
python tools/gzip_web.py              # web_src/ → data/*.gz
pio run -e release -t uploadfs        # flash the web page to LittleFS (after gzip_web.py)
pio test -e native                    # host tests (need gcc/g++ on PATH)
```

Size at the time of writing: release (with the web page and the IMU library) uses 61 % of the 3 MB
app slot. Static RAM is 30 %. The 72 KB ring buffer and the Wi-Fi/BT stacks come out of the heap at runtime.

## Boot sequence

```mermaid
sequenceDiagram
    participant M as setup()
    participant CFG as config_store
    participant CT as control_task (core 1)
    participant NT as net_task (core 0)
    M->>CFG: load() (defaults, schema check)
    M->>CFG: bumpBootCounter() (≥ 3 → forget Wi-Fi in net_task)
    M->>M: boot_id = esp_random(), ipc::init() (static queues)
    M->>CT: control_task::start()
    M->>NT: net_task::start(boot_id, forget)
    NT->>NT: allocate ring (4 × 27 KB), construct GatewayClient
    M->>M: loop() deletes itself
    CT->>CT: self-test, AHRS settle (1 s) → IDLE / FAULT
    NT->>NT: wifi_mgr::begin, udp begin, web server if enabled
    NT->>NT: 10 ms loop: Wi-Fi, events, BLE policy, gateway, samples, conn SM, NVS, web
```

## Web debug page

It is enabled in `env:debug`, or when the NVS flag `web_debug` is set. Browse to `http://<board-ip>/`.

```mermaid
flowchart LR
    CT["control_task<br/>writeSnapshot @100 Hz"] --> SN[("DebugSnapshot<br/>portMUX")]
    SN --> NT["net_task → debug_server::tick<br/>20 Hz (5 Hz while streaming)"]
    NT -- "JSON over WebSocket /ws" --> BR["Browser: web_src/app.js<br/>canvas polar CoP view + status table"]
    FS[("LittleFS<br/>index.html.gz, app.js.gz")] -- "serveStatic /" --> BR
```

The page shows the four load cells, raw counts, roll and pitch, op and conn state, RSSI, ring fill,
last ACK, UDP packets/s, loop timing, overruns and drops. It also shows a polar CoP plot (40-point
trail, newest point larger), with sway area (95 % confidence ellipse over 10 s, in cm²) and sway
speed (path length / time, in mm/s) computed in the browser. CoP is the only calculation the board
does.

## Unit tests (`test/`)

| Suite | Covers |
|---|---|
| `test_codec` | LIVE message and HELLO frame **byte-identical** to the Python reference, struct = serialised bytes, round-half-even angles + clamp, 5-sample BATCH verify + tamper detection, streaming encoder = one-shot, frame parser (byte-by-byte, back-to-back, oversize, zero length) |
| `test_ring_buffer` | Peek across blocks, overflow/wrap, ACK with seq gaps, event delivery confirmed by a BATCH ACK and resent after disconnect |
| `test_disruption` | Offsets within ±max_pct, START/END pairing, slew limit, ±3° tilt clamp, pause ramps to 0, same seed gives the same output |
| `test_state_machines` | Op SM happy path, invalid-state rejects, FAULT/CLEAR_FAULT, OTA only from IDLE, conn SM, BLE policy, command dedupe/args/START_OTA, safety priorities |

Reference vectors were made with Python's `struct` and `hmac`, using `telemetry.py`'s formats
(token `demo-token-1`, device 1, boot `0xDEADBEEF`). On the host, the portable SHA-256/HMAC in
`src/crypto/hmac_sha256_portable.cpp` stands in for mbedTLS.

> Status: the tests compile with `-Wall -Wextra` under the Xtensa compiler, but haven't run yet.
> The development PC has no host gcc. Run `pio test -e native` on a machine (or CI) that has one.

## End-to-end test (spec 16)

1. Run the telemetry-example stack: `docker compose up`, `python -m realtime`, then Django
   `demo_setup`, which creates device 1 with token `demo-token-1`.
2. `LIVE_SAMPLES_PER_PACKET` is 1 (56 B packets), the only size the server's `udp.py` accepts.
3. Provision the board over BLE: `pivot-config` with device 1, the token and the host, then Wi-Fi.
4. Start a session in the web UI. Check that the live polar view updates, and that the stored record
   has no gaps after a Wi-Fi drop of under 20 s.

## Where to change things

| To change | Edit |
|---|---|
| Rates, buffer sizes, ports, timeouts, ADRC tuning, safety placeholders, calibration lengths | `include/build_config.h` |
| GPIOs | `include/pins.h` |
| Firmware version reported in HELLO | `include/version.h` |
| Real IMU driver | implement `IImu`, return it from `boardImu()` in `src/hal/imu.cpp` |
| Real actuator driver | implement `IActuators`, return it from `boardActuators()` in `src/hal/actuators.cpp` |
| Balance algorithm from mechatronics | implement `IBalanceAlgo` (`src/control/balance_algo/`), construct it in `control_task::start()` |
| TLS to the gateway | implement `ITransport` with `NetworkClientSecure`, return it in place of `tcpTransport()` |
| New disruption profile ("rodeo") | add a preset to `src/control/disruption_profile.h` |
| Debug page | `web_src/`, then `python tools/gzip_web.py` |
