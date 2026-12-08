# PIVOT board firmware

ESP32 firmware for **PIVOT** (Postural Improvement and Vocal Optimization Trainer), an actuated
balance board used while practising public speaking (SDU Expert in Teams, with AllGoodSpeakers).

- Reads 4 load cells (NAU7802 via a TCA9548A mux) and an IMU, and runs the generated AHRS + ADRC
  from `lib/control`
- Adds random, ramped, ±3°-clamped disturbances in active mode
- Streams 100 Hz telemetry to the realtime server: UDP for the live view, TCP BATCH/ACK with a 30 s
  outage buffer for the stored record
- BLE provisioning, server-triggered OTA, web debug page

```bash
pio run -e release -t upload
pio device monitor
```

**New here? Start with [USAGE.md](USAGE.md)**: get the app, flash the board, connect it to
Wi-Fi, open the page, and reset it for a new network.

## Documentation

| | |
|---|---|
| [USAGE.md](USAGE.md) | How to run it: app, flashing, Wi-Fi setup, web page, reset, troubleshooting |
| [docs/](docs/README.md) | Architecture, control loop, state machines, protocol, buffering, provisioning/OTA, hardware, build & test, all with diagrams |
| [include/PIVOT_FIRMWARE_SPEC.md](include/PIVOT_FIRMWARE_SPEC.md) | The spec |
| [Mobile/](Mobile/README.md) | Android app (React Native / Expo) that provisions a board over BLE: server settings + Wi-Fi |
| [FIRMWARE_NOTES.md](FIRMWARE_NOTES.md) | Where the code departs from the spec, and the open items to resolve before release |
