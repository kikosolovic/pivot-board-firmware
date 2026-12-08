# Hardware and HAL

## Topology

```mermaid
flowchart LR
    subgraph ESP["ESP32-WROOM-32"]
        I2C["I²C bus<br/>SDA 21 · SCL 22 (TODO)<br/>400 kHz"]
        GPIO["GPIO"]
        PCNT["PCNT (encoders, TODO)"]
        PWM["PWM/DIR (TODO)"]
    end
    I2C --> MUX["TCA9548A @ 0x70"]
    MUX -- "ch 0" --> A0["NAU7802 @ 0x2A<br/>FL cell"]
    MUX -- "ch 1" --> A1["NAU7802 @ 0x2A<br/>FR cell"]
    MUX -- "ch 2" --> A2["NAU7802 @ 0x2A<br/>BL cell"]
    MUX -- "ch 3" --> A3["NAU7802 @ 0x2A<br/>BR cell"]
    I2C --> IMU["9-axis IMU<br/>(part TBD)"]
    GPIO --> ES["E-stop, NC to GND<br/>INPUT_PULLUP, ISR on CHANGE"]
    PWM --> DRV["2x IBT-2 (BTS7960)"]
    DRV --> AR["roll actuator"]
    DRV --> AP["pitch actuator"]
    AR -- "A/B" --> PCNT
    AP -- "A/B" --> PCNT
```

The four NAU7802s share address 0x2A, so they sit behind the mux. Cell order is **FL, FR, BL, BR**
everywhere: arrays, wire format, CoP. The mux channel per cell is `LOAD_CELL_MUX_CHANNEL` in
`build_config.h`.

## Pins (`include/pins.h`)

**Every number is a placeholder.** The schematic has no net labels. A value of `-1` means "not
connected": that driver stays inert, and the E-stop logs a warning that it is **inactive**.

| Constant | Placeholder | Use |
|---|---|---|
| `kI2cSda` / `kI2cScl` | 21 / 22 | I²C (mux, ADCs, IMU) |
| `kEstop` | -1 | E-stop input; `kEstopActiveHigh = true` (open circuit = pressed) |
| `kAct1Rpwm/Lpwm/En` | 25 / 26 / 27 | actuator 1, IBT-2 #1 |
| `kAct1EncA/B` | 18 / 19 | actuator 1 Hall encoder |
| `kAct2Rpwm/Lpwm/En` | 32 / 33 / 14 | actuator 2, IBT-2 #2 |
| `kAct2EncA/B` | 34 / 35 | actuator 2 Hall encoder (external pull-ups) |

Which actuator is roll and which pitch is set after a test: see [hardware_bringup.md](hardware_bringup.md),
which also has the wiring diagram, the IMU axis check, tuning and magnetometer calibration.
| `kImuInt` | -1 | IMU data-ready (optional) |

## Load cells (`hal/load_cells.*`, `hal/nau7802.*`)

```mermaid
sequenceDiagram
    participant LC as LoadCells::poll (100 Hz)
    participant M as TCA9548A
    participant N as NAU7802[i]
    loop i = FL, FR, BL, BR
        LC->>M: select channel (bit ch)
        LC->>N: read PU_CTRL
        alt CR bit set (conversion ready)
            LC->>N: read ADCO_B2..B0 (24 bit)
            LC->>LC: sign-extend, raw[i], last_ms[i] = now
        else not ready
            LC->>LC: keep previous raw[i]
        end
    end
    LC->>LC: kg[i] = (raw − tare) / scale<br/>fresh = all cells updated within 100 ms<br/>saturated = |raw| ≥ 8 300 000
```

- **Init (`Nau7802::begin`, blocking, self-test only):** reset → power up (PUD, wait for PUR) →
  LDO 3.3 V → gain 128 → **320 SPS** (the NAU7802 has no 100 SPS setting) → clock chopper off →
  PGA cap enabled → AFE offset calibration (CALS) → start conversions.
- **Never waits in the loop:** each poll checks data-ready and reads only if a conversion is waiting.
  At 320 SPS there is always a fresh one every 10 ms.
- **Tare** comes from calibration. **Scale** (counts/kg) is a placeholder until mechatronics signs off
  on the units.

## IMU (`hal/imu.*`)

```mermaid
classDiagram
    class IImu {
        <<interface>>
        +begin() bool
        +read(ImuReading*) bool
        +name() const char*
        +isStub() bool
    }
    class StubImu {
        +read() returns a level, still board
        accel 0,0,9.81 · gyro 0 · mag 17,0,46 µT
    }
    class ImuReading {
        float accel[3]  m/s²
        float gyro[3]   rad/s
        float mag[3]    µT
    }
    IImu <|-- StubImu
    IImu ..> ImuReading
```

`pivot_ahrs` expects MATLAB `ahrsfilter` conventions in the NED body frame (x forward, y right,
z down), **including a magnetometer**. A concrete driver must remap or negate the axes itself, never
in the control code. `boardImu()` returns the build's driver: the stub, until the part is chosen.

## Actuators (`hal/actuators.*`)

```mermaid
classDiagram
    class IActuators {
        <<interface>>
        +begin() bool
        +write(Axis, float cmd)  [-1, 1]
        +encoderCounts(Axis) int32
        +home() bool   DEFERRED hook
        +available() bool
    }
    class StubActuators {
        available() = false
        home() = true at once
        remembers last command
    }
    class ActuatorOutput {
        +apply(enabled, u_roll, u_pitch, dt)
        +stopNow()
        +moving() bool
        -slew limit ACTUATOR_MAX_SLEW_PER_S
    }
    IActuators <|-- StubActuators
    ActuatorOutput --> IActuators : drives
```

While `available()` is false, the calibration sweep is skipped and samples report
`actuator = 0xFF`. The actuators are self-locking, so a command of 0 holds position.

## E-stop (`hal/estop.*`)

```mermaid
flowchart LR
    P["pin edge (CHANGE)"] --> ISR["IRAM ISR:<br/>if level active → latched = true"]
    ISR --> A["estop::active() =<br/>latched ∨ level active"]
    A --> S["SafetyMonitor: highest priority<br/>→ FAULT, actuators to 0"]
    CF["CMD CLEAR_FAULT"] --> CL["clearLatch():<br/>latched = current level"]
```

A short press stays latched until `CLEAR_FAULT`. A held button, or a cut cable, keeps the board in
FAULT.

## Generated control code (`lib/control`)

| Model | Entry points | Used by | Notes |
|---|---|---|---|
| `pivot_ahrs` | `pivot_ahrs_initialize/step`, `pivot_ahrs_U/Y/DW` | `AttitudeEstimator` | Kalman AHRS, **fixed 200 Hz**. Reset by zeroing `pivot_ahrs_DW` |
| `pivot_adrc` | `pivot_adrc_initialize/step`, `pivot_adrc_U/Y/DW` | `AdrcBalanceAlgo` | 1st-order ADRC (ESO + P law + saturation), singleton, state swapped per axis |

Both are used unmodified. `lib/control/library.json` builds only the two `.c` files, and the headers
are included as `pivot_*_ert_rtw/pivot_*.h` inside `extern "C"`.
