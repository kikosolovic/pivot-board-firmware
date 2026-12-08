# PIVOT firmware: build notes

The spec is `include/PIVOT_FIRMWARE_SPEC.md`, and the live decision table overrides it. This file lists
where the code departs from the spec, why, and what is still open.

## Build

```
pio run -e release              # production
pio run -e debug                # web debug forced on
python tools/gzip_web.py        # web_src/ -> data/*.gz, then:
pio run -e debug -t uploadfs
pio test -e native              # host tests: needs gcc/g++ on PATH (not installed on this PC)
```

## Departures from the spec (decide or confirm)

| # | Topic | What the code does | Why |
|---|---|---|---|
| 1 | **Control rate (CONFLICT)** | Control runs at **200 Hz** (IMU, AHRS, ADRC, actuators, safety). Load cells, samples, disruption and calibration run at **100 Hz** (every 2nd tick), so the wire stays at 100 Hz | `lib/control/pivot_ahrs` was generated with `pSensorPeriod = 0.005 s` and must be stepped at 200 Hz. Either regenerate it at 0.01 s and set `CONTROL_RATE_HZ = 100`, or accept 200 Hz. A `static_assert` blocks any other value |
| 2 | Balance algorithm (OPEN) | `IBalanceAlgo` wraps the delivered per-axis ADRC. The ADRC takes a tilt setpoint, not loads. Placeholder mapping: setpoint = `BALANCE_TILT_DEG_PER_MM` × (CoP of disturbed loads − CoP of raw loads), clamped to ±3°. With no disruption the platform holds level | Mechatronics owns the real mapping |
| 3 | IMU | `IImu` gives accel + gyro + **magnetometer**, because the AHRS needs a magnetometer. A `StubImu` reports a level board until the part is chosen | Pick a 9-axis part |
| 4 | Provisioning API | Uses `network_prov_mgr_*` instead of `wifi_prov_mgr_*` | Arduino-ESP32 v3 / IDF 5.5 ships the successor component. It has the same API and protocol, and Arduino's own WiFiProv links it |
| 5 | Ring buffer "static" | 3000 × 36 B, allocated **once at boot** from the heap in 4 blocks, never freed | A 108 KB static array overflows `.bss` (dram0) on the classic ESP32 |
| 6 | EVENT delivery | No `EVENT_ACK`. An event counts as delivered once a BATCH written after it is ACKed. Unconfirmed events are resent after reconnect, so duplicates are possible and `(t_us, event)` identifies one | The spec allowed "TCP + resend after reconnect" |
| 7 | Proposed extras | Sample flags bit2 `CLOCK_UNSYNCED`, bit3 `QUEUE_DROPPED`, bit4 `DISTURBANCE`. CMD 11/12 enter/exit MAINTENANCE. EVENT 8 `SESSION_SEED(seed u32, body_kg f32)`. CMD_RESULT reason codes are in `wire_format.h` | All need server agreement |
| 8 | `HTTPCLIENT_NOSECURE` | HTTPClient is built without TLS (the OTA image is verified by SHA-256) | Flash: the build was at 100.1 % of the 1.9 MB `min_spiffs` app slot |
| 9 | FORGET_WIFI | Erases Wi-Fi credentials only. `device_id`, token and server host are kept | They are per-device and come back through the same BLE session anyway |

## Must do before release

- `LIVE_SAMPLES_PER_PACKET` defaults to **1** (spec says 5): `realtime/udp.py` drops every UDP packet
  that isn't exactly 56 B. Raise it once the server accepts N samples per packet.
- `include/pins.h`: every GPIO is a TODO placeholder. The E-stop pin is `-1`, so **the E-stop input is
  inactive** until it's set.
- BLE proof of possession is the constant `pivot-pop`. Make it per device (label or QR code).
- Flash use is release 95.8 % and debug 98.2 % of the app slot. To get headroom: drop the web server
  from release, or use a custom partition table without the coredump slot.
- Heap: Bluedroid, Wi-Fi and the 108 KB ring all share about 320 KB. Check that BLE starts while the
  ring is allocated (watch the logs on first boot with hardware).
- No hardware test has been done yet. Unit tests compile with `-Wall -Wextra` but haven't run yet,
  because there's no host compiler. Run `pio test -e native` on a machine that has gcc.

## Still OPEN / DEFERRED (stubbed, not invented)

Actuator drivers and encoders (`StubActuators`), homing (`home()` hook), the calibration sweep (the
sequencer is written but skipped while the actuators are stubs), safety thresholds (placeholders in
`build_config.h`), whether a person stands on the board during the sweep, CMD/EVENT layout, mode code 2,
upload only at session end (not built), TLS (behind `ITransport`), LEDs, the simulator env, and
`SET_CONFIG` (it answers "not implemented"). The web debug NVS flag has no command to set it yet.
