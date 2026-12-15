# PIVOT board firmware: documentation

ESP32 firmware for the PIVOT actuated balance board. It reads four load cells and an IMU, runs the
balancing algorithm, adds disturbances in active mode, and streams telemetry to the server.

The diagrams are [Mermaid](https://mermaid.js.org/). They render on GitHub, and in VS Code with the
"Markdown Preview Mermaid Support" extension.

| Document | Covers |
|---|---|
| [architecture.md](architecture.md) | System context, cores and tasks, data flow between cores, module layers, source map |
| [control_loop.md](control_loop.md) | The 200 / 100 Hz control task: tick timeline, balance pipeline, safety, actuator output, disruption generator |
| [state_machines.md](state_machines.md) | Operation SM, connectivity SM, BLE policy, calibration sequencer |
| [release_v2.md](release_v2.md) | **Current release**: the bench control core + game server link (wire v2) + the page |
| [protocol.md](protocol.md) | Wire format v2 (networking simulator): TLS / plain, UDP LIVE (AES-GCM / HMAC), STATE, BATCH/ACK, PING/PONG, CMD/EVENT, STATUS |
| [telemetry_buffering.md](telemetry_buffering.md) | Sample path, ring buffer, outage and resend, event delivery |
| [provisioning_config_ota.md](provisioning_config_ota.md) | BLE provisioning, the `pivot-config` endpoint, NVS schema, reset methods, OTA |
| [hardware.md](hardware.md) | Wiring topology, pins, NAU7802 driver, IMU and actuator interfaces |
| [hardware_bringup.md](hardware_bringup.md) | **Real board**: wiring diagram, IMU axis check, actuator jog + axis mapping, homing/calibration, tuning, magnetometer |
| [bench_build.md](bench_build.md) | **Bench test build** (`env:bench`): drivers + one page at pivot.local (jog, identification, IMU, 4 load cells, graphs) |
| [simulator.md](simulator.md) | `env:sim`: simulated IMU, load cells, actuators, E-stop; AHRS/ADRC panels on the web page |
| [build_and_test.md](build_and_test.md) | PlatformIO envs, flashing, web debug page, host unit tests, tunables |

Related files:

- [`include/PIVOT_FIRMWARE_SPEC.md`](../include/PIVOT_FIRMWARE_SPEC.md): the spec this code implements
- [`FIRMWARE_NOTES.md`](../FIRMWARE_NOTES.md): where the code departs from the spec, and the open items

## One-minute tour

```mermaid
flowchart LR
    subgraph Board["ESP32 (this firmware)"]
        direction TB
        C1["Core 1<br/>control_task<br/>200 Hz control, 100 Hz samples"]
        C0["Core 0<br/>net_task<br/>Wi-Fi, BLE, TCP, UDP, OTA, web"]
        C1 -- "samples + events" --> C0
        C0 -- "commands" --> C1
    end
    Sensors["4 load cells<br/>IMU<br/>E-stop"] --> C1
    C1 --> Act["2 linear actuators"]
    C0 <-->|"TCP 9001<br/>HELLO, BATCH/ACK, PING/PONG, CMD/EVENT"| Server["realtime gateway<br/>(Django + TimescaleDB)"]
    C0 -- "UDP 9000<br/>live packets" --> Server
    Phone["Mobile app"] -. "BLE provisioning only" .-> C0
    Phone -- "commands" --> Server
```
