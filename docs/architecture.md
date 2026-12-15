# Architecture

> **Out of date in parts:** this page describes the v1 release (200 Hz `control_task`, wire v1, old pages). The current release is described in [release_v2.md](release_v2.md) and [protocol.md](protocol.md).

## System context

```mermaid
flowchart TB
    User(("Speaker on<br/>the board"))
    subgraph PIVOT["PIVOT board"]
        LC["4 × Phidgets 3135 load cells<br/>FL FR BL BR"]
        ADC["4 × NAU7802 (24-bit ADC)"]
        MUX["TCA9548A I²C mux"]
        IMU["9-axis IMU<br/>(part TBD)"]
        ES["Physical E-stop"]
        ESP["ESP32-WROOM-32<br/>this firmware"]
        DRV["2x IBT-2 motor driver"]
        ACT["2 × linear actuators<br/>+ encoders"]
        LC --> ADC --> MUX -- I²C --> ESP
        IMU -- I²C --> ESP
        ES -- GPIO + ISR --> ESP
        ESP -- PWM/DIR --> DRV --> ACT
        ACT -- encoders --> ESP
    end
    User -- stands on --> LC
    ESP <-->|"Wi-Fi: TCP 9001 + UDP 9000"| RT["realtime service<br/>(asyncio gateway + UDP)"]
    RT --> DB[("TimescaleDB")]
    RT <--> DJ["Django web + API"]
    App["React Native app"] -. "BLE (provisioning only)" .-> ESP
    App <--> DJ
```

The board only measures, controls and moves data. The stability score, voice analysis and session
storage all live on the server. The only calculation on the board is the centre of pressure (CoP),
and that is for the debug page.

## Cores and tasks

```mermaid
flowchart LR
    subgraph Core1["Core 1 (control)"]
        CT["control_task<br/>prio 20 · 200 Hz<br/>vTaskDelayUntil"]
    end
    subgraph Core0["Core 0 (network)"]
        NT["net_task<br/>prio 10 · 10 ms tick"]
        OTA["ota task<br/>prio 5 · only during OTA"]
        WEB["AsyncWebServer / AsyncTCP<br/>(library tasks)"]
        SYS["Wi-Fi + Bluedroid stacks<br/>(system tasks)"]
    end
    CT -- "sampleQueue (32 × 36 B)" --> NT
    CT -- "eventQueue (16 × EventRecord)" --> NT
    OTA -- "eventQueue (OTA_PROGRESS)" --> NT
    NT -- "commandQueue (8 × Command)" --> CT
    OTA -- "commandQueue (kInternalOtaFailed)" --> CT
    CT -- "DebugSnapshot (portMUX)" --> WEB
    CT -. "requestSaveCalibration / Disruption" .-> NT
```

| Task | Core | Priority | Period | Owns |
|---|---|---|---|---|
| `control_task` | 1 | 20 | 5 ms (200 Hz) | `Wire` (I²C), op SM, load cells, IMU + AHRS, ADRC, safety monitor, disruption generator, calibration sequencer, actuator output |
| `net_task` | 0 | 10 | 10 ms | Wi-Fi, BLE provisioning, connectivity SM, gateway client, ring buffer, event buffer, UDP live, NVS writes, web push |
| `ota` | 0 | 5 | one-shot | HTTP download + flash write, created only for START_OTA |

Rules the code keeps:

- **The control task never blocks on the network.** It posts with timeout 0. If the sample queue is
  full, it drops the sample and sets `FLAG_QUEUE_DROPPED` on the next one.
- **No heap use in the control loop.** All big objects are static or placement-constructed at boot.
  The ring buffer is allocated once in `net_task::start()`, before Wi-Fi and BLE take the heap.
- **NVS writes happen on core 0 only.** Core 1 posts calibration and disruption results to a mailbox
  (`ipc::requestSave*`), and `net_task` writes them (`ipc::servicePersist`).
- **Shared state** uses atomics (`ipc::g_op_state`, `g_conn_state`, `g_last_seq`, `g_streaming`) and
  short `portMUX` critical sections (debug snapshot, clock offset).

## Data flow between the cores

```mermaid
flowchart LR
    subgraph C1["Core 1: control_task"]
        S["build Sample<br/>(36 B packed struct)"]
        E["emit EventRecord<br/>(STATE_CHANGED, CMD_RESULT,<br/>FAULT, DISTURBANCE_*, …)"]
        H["handleCommand → OpStateMachine"]
    end
    subgraph C0["Core 0: net_task"]
        Q1[["sampleQueue"]]
        Q2[["eventQueue"]]
        Q3[["commandQueue"]]
        R["SampleRing<br/>2000 samples / 20 s"]
        U["udp_live<br/>5 samples/packet"]
        EB["EventBuffer<br/>64 entries"]
        CH["CommandHandler<br/>parse + dedupe"]
        GW["GatewayClient"]
    end
    S --> Q1 --> R
    Q1 --> U --> UDP(("UDP 9000"))
    E --> Q2 --> EB --> GW
    R -- "BATCH every batch_interval_ms" --> GW
    GW <--> TCP(("TCP 9001"))
    GW -- "CMD frame" --> CH --> Q3 --> H
    H --> E
```

## Module layers

Arrows point from user to dependency. The pure-logic modules (marked ★) have no Arduino or FreeRTOS
dependency and are built in the `native` test env.

```mermaid
flowchart TB
    main["main.cpp"]
    subgraph tasks["Tasks"]
        ctl["control/control_task"]
        net["net/net_task"]
    end
    subgraph app["app/"]
        op["op_state_machine ★"]
        conn["conn_state_machine ★<br/>+ BLE policy"]
        cmd["command_handler ★"]
        ipc["ipc (queues, atomics,<br/>snapshot, persist mailbox)"]
        evb["event_builder ★"]
    end
    subgraph control["control/"]
        att["attitude_estimator"]
        bal["balance_algo/<br/>IBalanceAlgo → AdrcBalanceAlgo"]
        dis["disruption_gen ★"]
        saf["safety_monitor ★"]
        cop["cop.h ★"]
    end
    cal["calibration/calibration ★"]
    subgraph netm["net/"]
        gw["gateway_client"]
        udp["udp_live"]
        wifi["wifi_mgr"]
        ble["ble_prov"]
        ota["ota"]
        clk["clock_sync"]
        tr["transport (ITransport)"]
    end
    subgraph telem["telemetry/ + protocol/ + crypto/"]
        ring["ring_buffer ★"]
        ebuf["event_buffer ★"]
        codec["packet_codec ★"]
        fp["frame_parser ★"]
        wf["wire_format.h ★"]
        hmac["hmac_sha256<br/>(mbedTLS / portable ★)"]
    end
    subgraph hal["hal/"]
        lc["load_cells → nau7802"]
        imu["imu (IImu)"]
        act["actuators (IActuators)"]
        es["estop"]
    end
    store["storage/config_store<br/>(NVS / Preferences)"]
    web["web/debug_server"]
    gen[("lib/control<br/>pivot_ahrs · pivot_adrc<br/>(generated, unmodified)")]

    main --> ctl & net & store & ipc
    ctl --> op & saf & dis & cal & att & bal & lc & imu & act & es & ipc & evb & clk
    net --> conn & cmd & gw & udp & wifi & ble & ota & ring & ebuf & web & ipc & store
    gw --> tr & fp & codec & ring & ebuf & cmd & clk
    udp --> codec
    codec --> hmac & wf
    att --> gen
    bal --> gen & cop
    ota --> hmac
```

## Source map

| Path | Responsibility |
|---|---|
| `src/main.cpp` | Loads config, handles the power-cycle reset counter, creates the queues, starts both tasks |
| `include/build_config.h` | Every compile-time tunable: rates, buffer sizes, ports, thresholds, task layout |
| `include/pins.h` | GPIO map (all TODO placeholders) |
| `include/version.h` | `FW_VERSION`, sent in HELLO |
| `src/app/` | State machines, command parsing/dedupe, event payload builders, inter-core plumbing |
| `src/control/` | Control task, AHRS wrapper, balance algorithm interface + ADRC adapter, disruption generator, safety monitor, CoP |
| `src/calibration/` | Calibration sequencer (tare, IMU level, homing hook, 360° sweep, checks) |
| `src/hal/` | Load cells (NAU7802 via TCA9548A), BNO08x IMU, IBT-2 actuators (PWM, PCNT encoders, homing, limits) + speed-limited output stage, E-stop |
| `src/net/` | Net task, Wi-Fi, BLE provisioning, gateway TCP client, UDP live sender, OTA, board clock, transport interface |
| `src/protocol/` | Wire structs and constants, streaming frame parser |
| `src/telemetry/` | Sample helpers, packet codec (header + samples + HMAC tag), ring buffer, event buffer |
| `src/crypto/` | HMAC-SHA256 / SHA-256: mbedTLS on the ESP32, a portable version for host tests |
| `src/storage/` | NVS schema, defaults and store |
| `src/web/` | Async web server + WebSocket push for the debug page |
| `src/util/` | Logging macro (`LOGE/W/I/D`), deterministic RNG (xorshift32) |
| `lib/control/` | Embedded Coder output (AHRS + ADRC). `library.json` builds only the two `.c` files |
| `web_src/` → `data/` | Debug page sources, gzipped into `data/` for LittleFS by `tools/gzip_web.py` |
| `test/` | Unity host tests for the pure-logic modules |
