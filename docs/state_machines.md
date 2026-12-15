# State machines

> **Out of date in parts:** this page describes the v1 release (200 Hz `control_task`, wire v1, old pages). The current release is described in [release_v2.md](release_v2.md) and [protocol.md](protocol.md).

There are two separate machines (decision 3). Both are pure logic and covered by
`test/test_state_machines`.

| Machine | File | Runs on | Driven by |
|---|---|---|---|
| Operation | `src/app/op_state_machine.*` | core 1 (control_task) | CMD frames, internal events |
| Connectivity | `src/app/conn_state_machine.*` | core 0 (net_task) | derived each tick from Wi-Fi / BLE / gateway status |

## Operation state machine

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> SELF_TEST : kBootDone
    SELF_TEST --> IDLE : kSelfTestPass
    SELF_TEST --> FAULT : kSelfTestFail

    IDLE --> CALIBRATING : START_CALIBRATION
    READY --> CALIBRATING : START_CALIBRATION
    CALIBRATING --> READY : kCalibrationPass
    CALIBRATING --> IDLE : kCalibrationFail / STOP (abort)

    READY --> PASSIVE : SET_MODE(0)
    READY --> ACTIVE : SET_MODE(1)
    PASSIVE --> PAUSED : PAUSE
    ACTIVE --> PAUSED : PAUSE
    PAUSED --> PASSIVE : RESUME (paused from PASSIVE)
    PAUSED --> ACTIVE : RESUME (paused from ACTIVE)
    PASSIVE --> READY : STOP
    ACTIVE --> READY : STOP
    PAUSED --> READY : STOP

    IDLE --> MAINTENANCE : ENTER_MAINTENANCE (11)
    MAINTENANCE --> IDLE : EXIT_MAINTENANCE (12)
    IDLE --> OTA_UPDATING : START_OTA
    OTA_UPDATING --> IDLE : kOtaFailed
    OTA_UPDATING --> [*] : image verified, reboot

    FAULT --> IDLE : CLEAR_FAULT (no fault present)
    note left of FAULT
        any state → FAULT on kFault
        (E-stop, sensor fault, safety)
    end note
```

### Command acceptance

Any command not listed for the current state is answered `CMD_RESULT(ok=0, reason=INVALID_STATE)` and
changes nothing.

| Command | Valid in | Effect |
|---|---|---|
| `SET_MODE(mode)` | READY | → PASSIVE (0) or ACTIVE (1). Any other mode gets `BAD_ARGS` |
| `START_CALIBRATION` | IDLE, READY | → CALIBRATING, starts the sequencer |
| `STOP` | PASSIVE, ACTIVE, PAUSED / CALIBRATING | → READY / → IDLE (aborts calibration) |
| `PAUSE` / `RESUME` | PASSIVE, ACTIVE / PAUSED | Remembers where it paused from and returns there |
| `SET_DISRUPTION(profile)` | everything except FAULT and OTA_UPDATING | Validates, applies, saves to NVS. No transition |
| `CLEAR_FAULT` | FAULT | → IDLE. Refused with `FAILED` while a fault condition is still present |
| `FORGET_WIFI` | IDLE, FAULT, MAINTENANCE | No transition. net_task erases the Wi-Fi credentials |
| `START_OTA(url, sha256)` | IDLE | → OTA_UPDATING. net_task starts the download |
| `ENTER/EXIT_MAINTENANCE` | IDLE / MAINTENANCE | Proposed codes 11 and 12 |
| `SET_CONFIG` | – | `NOT_IMPLEMENTED` |

### Where actuators may move

`OpStateMachine::actuatorsAllowed()` is true only in **CALIBRATING**, **ACTIVE** and **PASSIVE**
(the control task calls `setPassiveActuation(PASSIVE_FOLLOW_COP)` at boot, default on). In PASSIVE
the platform follows the person's own CoP (`PASSIVE_TILT_DEG_PER_MM`, level when nobody is on); in
ACTIVE it follows the CoP shift of the disruption offsets. Both tilt toward the CoP. In every other state the
output stage forces zero. Entering any state other than CALIBRATING, ACTIVE or PASSIVE also calls
`stopNow()`.

### Entry actions (`control_task.cpp: onEnter`)

```mermaid
flowchart LR
    X["every transition"] --> SC["emit STATE_CHANGED(from, to)<br/>publish g_op_state"]
    X --> L{"leaving CALIBRATING<br/>not to READY?"}
    L -- yes --> AB["abort sequencer,<br/>emit CALIBRATION_RESULT(aborted)"]
    X --> T{"to"}
    T -- CALIBRATING --> C1["CalibrationSequencer::start"]
    T -- "ACTIVE (not from PAUSED)" --> A1["new seed, reseed RNG,<br/>reset generator and body weight"]
    T -- FAULT --> F1["stopNow()"]
    T -- PAUSED --> P1["keep generator (ramps to 0)"]
    T -- other --> O1["reset generator"]
```

## Command round trip

```mermaid
sequenceDiagram
    participant S as Server
    participant GW as GatewayClient (core 0)
    participant CH as CommandHandler
    participant OP as control_task / OpSM (core 1)
    S->>GW: CMD(cmd_id, cmd, args)
    GW->>CH: onFrame()
    alt new cmd_id, args valid
        CH-->>GW: kNew + Command
        GW->>OP: commandQueue
        OP->>OP: handleCommand → OpResult
        OP-->>GW: eventQueue: CMD_RESULT(id, ok, reason)
        OP-->>GW: eventQueue: STATE_CHANGED (if any)
        GW->>CH: recordResult(id, ok, reason)
        GW->>S: EVENT CMD_RESULT, EVENT STATE_CHANGED
    else duplicate, already answered
        CH-->>GW: kDuplicateDone (stored ok/reason)
        GW->>S: EVENT CMD_RESULT again (not executed twice)
    else duplicate, still pending
        CH-->>GW: kDuplicatePending → ignored
    else malformed args
        CH-->>GW: kBadArgs
        GW->>S: EVENT CMD_RESULT(ok=0, BAD_ARGS)
    end
```

Commands run when they arrive, and whichever source's command arrives first wins. The phone reaches
the board only through the server; BLE never carries commands (CONFLICT 17). The dedupe table holds
the last `CMD_DEDUP_ENTRIES` = 16 ids.

## Connectivity state machine

The state is re-derived from the inputs on every net tick, so it can't get out of step with reality:

```mermaid
stateDiagram-v2
    [*] --> UNPROVISIONED
    UNPROVISIONED --> PROVISIONING : BLE active
    PROVISIONING --> UNPROVISIONED : BLE stopped
    UNPROVISIONED --> WIFI_CONNECTING : credentials present
    PROVISIONING --> WIFI_CONNECTING : credentials saved
    WIFI_CONNECTING --> REGISTERING : Wi-Fi up
    REGISTERING --> ONLINE : STATE received after HELLO
    ONLINE --> OFFLINE : Wi-Fi or gateway lost
    OFFLINE --> ONLINE : re-registered
    note right of OFFLINE
        Sampling continues into the ring buffer.
        After HELLO, everything after the last
        ACK is resent.
    end note
```

| Inputs (`ConnInputs`) | Meaning |
|---|---|
| `has_credentials` | Wi-Fi config stored by esp_wifi **and** `device_id`, token and host in NVS |
| `ble_active` | Provisioning service running |
| `wifi_up` | `WL_CONNECTED` |
| `registered` | Gateway accepted HELLO (STATE frame received) |

Once the board has been ONLINE, any loss shows as OFFLINE rather than WIFI_CONNECTING.
`forgetCredentials()` clears that memory.

## BLE policy (`blePolicyWantsOn`)

```mermaid
flowchart TD
    A{"op state ∈ CALIBRATING, READY,<br/>PASSIVE, ACTIVE, PAUSED,<br/>OTA_UPDATING?"} -- yes --> OFF["BLE OFF<br/>(stopped at once)"]
    A -- no --> B{"credentials missing?"}
    B -- yes --> ON["BLE ON"]
    B -- no --> C{"Wi-Fi failing ≥<br/>wifi_fail_min (3) min?"}
    C -- yes --> ON
    C -- no --> D{"provisioning boot AND uptime<br/>under ble_boot_window_min (5)?"}
    D -- yes --> ON
    D -- no --> OFF
```

net_task applies the result each tick: `ble_prov::start()` when wanted and off, `ble_prov::stop()`
when unwanted and on. Stopping uses `stop_provisioning` + `deinit` with the **FREE_BTDM** handler,
so all BT memory goes back to the heap for the outage buffer, and a board that never needed BLE
releases it before allocating the buffer. BLE cannot reopen after that, so when it is wanted again
(Wi-Fi failing N min, credentials forgotten) net_task sets an RTC flag and reboots: that
**provisioning boot** opens BLE at once, before the buffer exists. If no new credentials arrive
within `ble_boot_window_min`, the board reboots normally and retries its stored Wi-Fi. A
provisioning boot never reboots into provisioning again, so a failing BLE start cannot loop.

Only power-on resets (power or the EN button) count toward the three-quick-power-cycles reset;
software reboots and crashes do not.

## Calibration sequencer (`src/calibration/calibration.*`)

Stepped on every sample tick while the op SM is CALIBRATING.

```mermaid
stateDiagram-v2
    [*] --> TARE : start()
    TARE --> HOMING : 200 fresh samples<br/>tare = mean raw counts per cell
    HOMING --> IMU_LEVEL : IActuators::home() true, then 0.5 s settle<br/>(stub: at once, flag HOMING_SKIPPED)
    IMU_LEVEL --> SWEEP : 200 samples<br/>level offset = mean roll/pitch
    IMU_LEVEL --> DONE : NaN → fail(SENSOR_FAULT)
    SWEEP --> CHECKS : actuators are stubs<br/>flag SWEEP_SKIPPED
    SWEEP --> RETURN_LEVEL : 20 s, one full turn at ±3°<br/>36 bins of tilt error + CoP
    RETURN_LEVEL --> CHECKS : within 0.2° of level, or 5 s
    CHECKS --> DONE : saturation → SATURATED<br/>cell span under 2 counts → CELL_DEAD<br/>|level| > 5° → IMU_NOT_LEVEL<br/>else OK
    DONE --> [*]
    note right of SWEEP
        During the sweep the sequencer commands
        the tilt through CalActuation, which
        overrides the ADRC setpoint
    end note
```

On pass, the control task applies the tare and level offsets, asks net_task to save them to NVS, and
goes to READY. On fail it goes to IDLE. Either way it emits
`CALIBRATION_RESULT(ok, reason, flags)`. OPEN: whether a person stands on the board during the sweep.
