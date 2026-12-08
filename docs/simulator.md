# Peripheral simulator (`env:sim`)

`pio run -e sim -t upload` (then `-t uploadfs`) builds `env:web` with `PIVOT_SIM=1`. The IMU, load
cells, actuators and E-stop are replaced by one platform model (`src/sim/sim_world.*`) behind the
existing HAL seams, so everything above the HAL runs unchanged: the 200 Hz control task, the
generated AHRS and ADRC, calibration, the disruption generator, the safety monitor and telemetry.

**Never flash `env:sim` on a real board.** Its actuator driver reports `available()`, and telemetry
does not mark samples as simulated.

```mermaid
flowchart LR
    subgraph Real["unchanged firmware"]
        AHRS["pivot_ahrs"] --> CT["control task<br/>safety, calibration"]
        CT --> ADRC["pivot_adrc"]
        ADRC --> OUT["ActuatorOutput<br/>slew + clamp"]
    end
    subgraph Sim["src/sim (PIVOT_SIM)"]
        W["platform model<br/>roll, pitch, rates<br/>person CoP"]
    end
    OUT -- "SimActuators::write(u)" --> W
    W -- "SimImu::read" --> AHRS
    W -- "LoadCells::poll (raw counts)" --> CT
    W -- "estop::active" --> CT
    WEB["web page / POST /api/sim"] -- "person, mass, lean, sway,<br/>E-stop, actuator speed" --> W
```

## Model

| Part | Behaviour | Constant (`sim_world.cpp`) |
|---|---|---|
| Actuators | tilt rate = `u` × actuator speed, first-order lag, end stops at ±5° | `act_rate_dps` (web, default 10 °/s), `kMotorTauS` 50 ms, `kTravelDeg` |
| Encoders | 1000 counts per degree of tilt | `kCountsPerDeg` |
| IMU | gravity and earth field (17, 0, 46 µT) rotated into the NED body frame, Euler rates to body rates, fixed gyro bias, Gaussian noise | `kGyroBias`, `k*Noise` |
| Load cells | person of given mass, CoP = lean + sway + 8 mm per degree downhill; bilinear split onto FL FR BL BR (inverts `computeCop`); raw = per-cell offset + kg × default scale + noise | `kCopPerDegMm`, `kCellOffset`, `kCellNoiseCounts` |
| E-stop | web button; latched on poll like the real ISR latch | |

The person does not push on the platform (the actuators are self-locking), so load changes only move
the CoP. Calibration tares the per-cell offsets: run **Calibrate with nobody on the board**.

## Web page

`env:sim` adds a **Simulator** panel (person, weight, lean, sway, actuator speed, E-stop, true
tilt / command / CoP) and, in every web build, **Attitude filter (AHRS)** and **Balance controller
(ADRC)** panels:

- AHRS: roll, pitch, yaw before the level offsets, bias-corrected body rates; chart overlays the true
  tilt in `env:sim`.
- ADRC per axis: setpoint `r`, measured `y`, ESO estimate `x1`, total disturbance `x2`, command `u`.
  Shown while the actuators are enabled (Calibrating, Passive, Active). In Passive the setpoint
  follows the person's CoP (`PASSIVE_TILT_DEG_PER_MM`); in Active, the disruption shift.

## First findings (2026-11-28)

- AHRS vs true tilt: within 0.07° through calibration sweeps and active mode.
- ADRC with the current tuning (`ADRC_B0` 20, `ADRC_WC` 8, `ADRC_WO` 40) oscillates on this plant:
  roll |r − y| RMS 2.0°, swinging −3.1…+2.6° with r = 0 at 10 °/s actuators; 0.5° RMS at 60 °/s.
  The sweep overshoots the 3° tilt limit to about 4.6°. `b0` = 20 rad/s per unit command is far from
  a linear actuator's tilt rate, and the ESO is fed the controller's own `u`, not the slew-limited
  `u` that `ActuatorOutput` applies. Both are tuning questions for mechatronics; the simulator's
  actuator speed is a placeholder too.
- **`ADRC_B0` is the cause (confirmed).** With `ADRC_B0` set to the simulated actuator's real gain
  (10 °/s = 0.1745 rad/s per unit command), roll |r − y| drops to 0.01° RMS (max 0.07°). With an
  actuator 3× faster than `b0` assumes (30 °/s), the loop goes unstable and trips the tilt limit.
  Rule: `ADRC_B0` = the real actuator's full-speed tilt rate in rad/s, erring on the high side.
  Left at 20 (mechatronics' value) until the real actuator speed is known.
- Calibration now returns the platform to level after the sweep (`CAL_RETURN_TOL_DEG`, 5 s timeout);
  with `ADRC_B0` = 20 it times out still tilted.
- **Tilted platform saved as "level" (fixed).** IMU_LEVEL ran before HOMING, so a platform left
  tilted by the last run had its tilt stored as the mounting offset (−3.3°, −5.0° seen). The next
  sweep circled that false level into the end stops and tripped the 6° tilt fault. Now: HOMING
  (in `env:sim` the model drives to encoder zero) → 0.5 s settle → IMU_LEVEL; calibration runs
  with the level offsets zeroed (restored on fail/abort); actuators hold still outside the sweep
  and return. Checked: from 2.2° tilt, homing reaches 0.00° and the sweep covers all directions
  without a fault.
