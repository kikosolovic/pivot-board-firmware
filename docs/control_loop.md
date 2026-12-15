# Control loop (`src/control/control_task.cpp`)

> **Out of date in parts:** this page describes the v1 release (200 Hz `control_task`, wire v1, old pages). The current release is described in [release_v2.md](release_v2.md) and [protocol.md](protocol.md).

## Rates

The control task runs at **200 Hz**. That is the rate the generated AHRS (`pivot_ahrs`, with
`pSensorPeriod = 0.005 s`) has to be stepped at. Everything the spec ties to "100 Hz" runs on every
`CONTROL_TICKS_PER_SAMPLE` = 2nd tick, so telemetry is 100 Hz. `FIRMWARE_NOTES.md` #1 explains this
CONFLICT. A `static_assert` in `build_config.h` and `attitude_estimator.cpp` stops anyone changing
the rate without regenerating the AHRS.

```mermaid
flowchart LR
    subgraph T0["tick n (even) · t = 0 ms"]
        direction TB
        a1["IMU + AHRS"] --> a2["commands → op SM"] --> a3["safety"] --> a4["balance + actuators"] --> a5["sampleTick:<br/>load cells, disruption,<br/>calibration, sample, snapshot"]
    end
    subgraph T1["tick n+1 (odd) · t = 5 ms"]
        direction TB
        b1["IMU + AHRS"] --> b2["commands → op SM"] --> b3["safety"] --> b4["balance + actuators"]
    end
    T0 --> T1 --> N["tick n+2 · t = 10 ms<br/>(next sample)"]
```

## Boot and self-test

```mermaid
sequenceDiagram
    participant M as main.cpp (setup)
    participant CT as control_task::start
    participant T as control task (core 1)
    M->>CT: start()
    CT->>CT: Wire.begin, estop::begin, AHRS init
    CT->>CT: construct ADRC, ActuatorOutput, CalActuation (placement new)
    CT->>CT: apply NVS calibration + disruption profile
    CT->>T: xTaskCreateStaticPinnedToCore(core 1)
    T->>T: op BOOT → SELF_TEST
    T->>T: LoadCells::begin() (blocking NAU7802 init ×4)
    T->>T: IMU begin, actuators begin
    loop 200 ticks (~1 s): AHRS settles, actuators off
        T->>T: controlTick (commands answered BUSY)
    end
    alt 4 cells up, IMU ok, E-stop released
        T->>T: SELF_TEST → IDLE
    else
        T->>T: FAULT event (SELF_TEST_FAILED / ESTOP), SELF_TEST → FAULT
    end
```

## One control tick

```mermaid
flowchart TD
    W["xTaskDelayUntil(5 ms)"] --> L{"late?"}
    L -- yes --> RA["re-anchor last_wake<br/>overrun = true, ++overruns"]
    L -- no --> IMU
    RA --> IMU["IImu::read → AttitudeEstimator::step<br/>roll/pitch deg − NVS level offsets"]
    IMU --> ST{"AHRS settled?<br/>(200 ticks)"}
    ST -- "just now" --> SF["selfTestFinish()"]
    ST --> CMD
    SF --> CMD["drain commandQueue<br/>→ handleCommand → OpStateMachine<br/>emit CMD_RESULT (+ STATE_CHANGED)"]
    CMD --> SAFE["SafetyMonitor::check<br/>(E-stop, IMU, NaN, tilt, loads, overruns)"]
    SAFE --> F{"fault and state<br/>not FAULT/BOOT/SELF_TEST?"}
    F -- yes --> EF["enterFault: FAULT event,<br/>stopNow(), op → FAULT"]
    F -- no --> EN
    EF --> EN{"enabled =<br/>settled ∧ actuatorsAllowed ∧ no fault"}
    EN -- yes --> BAL["IBalanceAlgo::step<br/>(loads + disruption offsets)"]
    EN -- no --> SEED["balance.reset(measured angle)<br/>u = 0"]
    BAL --> OUT["ActuatorOutput::apply<br/>slew limit, clamp ±1"]
    SEED --> OUT
    OUT --> EVEN{"tick even?"}
    EVEN -- yes --> SMP["sampleTick()"]
    EVEN -- no --> W
    SMP --> W
```

## Sample tick (100 Hz)

```mermaid
flowchart TD
    A["LoadCells::poll<br/>mux → each NAU7802, read if data-ready"] --> B{"op state?"}
    B -- "ACTIVE / PAUSED" --> BW["BodyWeight: average total load<br/>for 2 s (ACTIVE only)"]
    BW --> SEED{"body weight ready and<br/>seed not sent?"}
    SEED -- yes --> SS["emit SESSION_SEED(seed, kg)"]
    SEED -- no --> DG
    SS --> DG["DisruptionGenerator::tick<br/>paused if PAUSED, no body weight,<br/>total below presence threshold, or fault"]
    DG --> DE["emit DISTURBANCE_START / END"]
    B -- other --> Z["offsets = 0"]
    DE --> COP
    Z --> COP["computeCop(loads)"]
    COP --> CAL{"CALIBRATING?"}
    CAL -- yes --> CS["CalibrationSequencer::tick<br/>done → CALIBRATION_RESULT,<br/>apply + persist, op → READY / IDLE"]
    CAL -- no --> SM
    CS --> SM["build Sample<br/>t_us, seq++, lc kg (measured, no offsets),<br/>roll/pitch 0.01°, actuator, mode, flags"]
    SM --> Q{"postSample<br/>(timeout 0)"}
    Q -- full --> DR["drop, ++drops,<br/>set QUEUE_DROPPED on next"]
    Q -- ok --> SN
    DR --> SN["writeSnapshot (web debug)"]
```

Sample fields set here:

| Field | Source |
|---|---|
| `lc[4]` | Measured loads in kg, `(raw − tare) / scale`. Disruption offsets are **not** included |
| `roll`, `pitch` | AHRS angle minus the calibration level offset, `round-half-even(deg × 100)` |
| `mode` | ACTIVE → 1, CALIBRATING → 2, PAUSED → the mode it paused from, everything else → 0 |
| `actuator` | `0xFF` stub · 3 fault · 0 disabled · 2 moving · 1 holding |
| `flags` | bit0 sensor fault · bit1 cell saturated · bit2 clock unsynced · bit3 queue dropped · bit4 disturbance active |

## Balance pipeline

```mermaid
flowchart LR
    LC["loads kg<br/>FL FR BL BR"] --> ADD(("+"))
    OFF["disruption offsets<br/>% BW × body weight"] --> ADD
    ADD --> DIST["disturbed loads"]
    LC --> RAW["raw loads"]
    DIST --> COP1["CoP disturbed"]
    RAW --> COP2["CoP raw"]
    COP1 --> SUB(("−"))
    COP2 --> SUB
    SUB --> K["× BALANCE_TILT_DEG_PER_MM<br/>clamp ±3°"]
    CALSP["calibration sweep<br/>setpoint override"] -.-> SP
    K --> SP["setpoint roll / pitch"]
    SP --> ADRCR["ADRC roll axis"]
    SP --> ADRCP["ADRC pitch axis"]
    AHRS["measured roll / pitch"] --> ADRCR & ADRCP
    ADRCR --> UO["u / Umax → [-1, 1]"]
    ADRCP --> UO
    UO --> AO["ActuatorOutput<br/>enable gate · slew ACTUATOR_MAX_SLEW_PER_S"]
    AO --> HW["IActuators::write"]
```

- **The setpoint mapping is a placeholder** (OPEN, decision 5). With no disruption the setpoint is 0,
  so the platform holds level.
- **The generated ADRC is a singleton.** Its observer state lives in the global `pivot_adrc_DW`, so
  `AdrcBalanceAlgo` keeps a private `{state, inputs}` copy per axis and swaps it in and out around
  each `pivot_adrc_step()`, the same way `lib/control/main_loop_example.c` does.
- **The observers are re-seeded whenever outputs are disabled.** `reset(measured)` sets `x1` to the
  current angle and `x2` to 0, so there is no kick when actuation starts.
- **Speed limit:** `ActuatorOutput` limits the command slew rate. This is the report's "movement must
  be electronically speed-limited". Disabling is never rate-limited, and `stopNow()` zeroes at once.

## Safety monitor

Checked on every control tick, in priority order. The first match is the fault code:

```mermaid
flowchart LR
    A{"E-stop"} -->|pressed| F1["ESTOP (1)"]
    A --> B{"IMU fresh<br/>≤ 50 ms"}
    B -->|no| F9["IMU_TIMEOUT (9)"]
    B --> C{"roll/pitch NaN"}
    C -->|yes| F3["SENSOR_NAN (3)"]
    C --> D{"|tilt| > 6°"}
    D -->|yes| F5["TILT_LIMIT (5)"]
    D --> E{"check loads?"}
    E -->|yes| G{"all cells fresh<br/>≤ 100 ms"}
    G -->|no| F2["LOAD_CELL_TIMEOUT (2)"]
    G --> H{"NaN / saturated /<br/>total outside −10…250 kg"}
    H -->|yes| F4["SENSOR_NAN / CELL_SATURATED (4) /<br/>LOAD_SANITY (6)"]
    H --> I
    E -->|no| I{"≥ 10 overruns<br/>in a row"}
    I -->|yes| F7["LOOP_OVERRUN (7)"]
    I --> OK["no fault"]
```

The thresholds are **DEFERRED placeholders** in `build_config.h` (`SAFETY_*`). Load checks are
skipped before the self-test passes and in MAINTENANCE. Any fault zeroes the actuators, emits a FAULT
event and moves the op SM to FAULT. Leaving FAULT takes `CLEAR_FAULT`, which first drops the E-stop
latch and is refused while any condition is still present.

## Disruption generator (`src/control/disruption_gen.*`)

Pure logic with a `tick(dt_ms, rng, paused)` API. Offsets are in **% of body weight**, one per cell.

```mermaid
stateDiagram-v2
    [*] --> REST : reset()<br/>timer = rand(rest_min, rest_max)
    REST --> HOLD : timer expired<br/>targets = rand(±max_pct) each cell<br/>scaled to keep tilt ≤ 3°<br/>timer = rand(min_ms, max_ms)<br/>emit START(id, targets, duration)
    HOLD --> RAMP_OUT : timer expired, or paused<br/>targets = 0
    RAMP_OUT --> REST : all offsets reached 0<br/>emit END(id)<br/>timer = rand(rest)
    note right of HOLD
        Outputs always move toward the
        targets at most max_pct × dt / ramp_ms
        per tick, so there are no steps
    end note
```

- **Tilt clamp:** `expectedTilt()` converts offsets to the CoP shift `L·Δ/100` per axis, times
  `BALANCE_TILT_DEG_PER_MM`. If either axis is over 3°, all four targets are scaled down.
- **Pause:** when paused, the targets go to 0 and a running disturbance ramps out. No new disturbance
  starts until the pause ends.
- **Replay:** the RNG is `XorShift32`, seeded from `esp_random()` when ACTIVE is entered. The seed is
  sent in `SESSION_SEED`, so the same seed reproduces the same offsets.
- **Profiles:** `DisruptionProfile {max_pct, min_ms, max_ms, rest_min_ms, rest_max_ms, ramp_ms}`. The
  default is `disruption_presets::kGentle`. CMD `SET_DISRUPTION` replaces it, and it is saved to NVS.
