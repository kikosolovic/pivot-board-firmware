# Wire protocol

The binary wire format v1 is mirrored **byte for byte** from
`telemetry-example-expertinteams/protocol/telemetry.py`. Everything is little-endian and packed.
Code: `src/protocol/wire_format.h`, `src/telemetry/packet_codec.*`, `src/protocol/frame_parser.*`.
`test/test_codec` checks the firmware's bytes against reference bytes produced by Python.

## Message = header + samples + tag

```mermaid
flowchart LR
    H["Header<br/>12 B"] --> S1["Sample 0<br/>36 B"] --> S2["…"] --> SN["Sample count−1<br/>36 B"] --> T["Tag<br/>8 B"]
    H -. "HMAC-SHA256(token, ·)" .-> T
    S1 -.-> T
    SN -.-> T
```

**Header**, 12 B, struct `"<BBHII"`:

| Offset | 0 | 1 | 2–3 | 4–7 | 8–11 |
|---|---|---|---|---|---|
| Field | `version` = 1 | `msg_type` (1 LIVE, 2 BATCH) | `count` u16 | `device_id` u32 | `boot_id` u32 (random per boot) |

**Sample**, 36 B, struct `"<QI4f2hBBH"`:

| Offset | 0–7 | 8–11 | 12–27 | 28–29 | 30–31 | 32 | 33 | 34–35 |
|---|---|---|---|---|---|---|---|---|
| Field | `t_us` u64 (µs since epoch) | `seq` u32 | `lc[4]` f32 kg: FL FR BL BR | `roll` i16 0.01° | `pitch` i16 0.01° | `actuator` u8 | `mode` u8 | `flags` u16 |

| Part | Size | Notes |
|---|---|---|
| Header | 12 B | above |
| Samples | 36 B × `count` | stored already packed in the ring buffer, so a batch is a plain copy |
| Tag | 8 B | first 8 bytes of `HMAC-SHA256(device_token, header ‖ samples)`. The key is the token's UTF-8 bytes |

| Packet | Size | Transport |
|---|---|---|
| LIVE, `LIVE_SAMPLES_PER_PACKET` = 5 | 12 + 180 + 8 = **200 B**, every 50 ms | UDP 9000 |
| LIVE, 1 sample (what the server accepts today) | **56 B** | UDP 9000 |
| BATCH, N ≤ `MAX_BATCH_SAMPLES` (500) | 12 + 36·N + 8 | TCP frame type 4 |

Angles use `round(deg × 100)` with round-half-to-even, like Python's `round`, clamped to int16. NaN
becomes 0 (`angleToWire`).

### Sample enums

| `mode` | | `actuator` | | `flags` bit | |
|---|---|---|---|---|---|
| 0 | passive | 0 | disabled | 0 | SENSOR_FAULT |
| 1 | active | 1 | holding | 1 | CELL_SATURATED |
| 2 | calibrating *(OPEN)* | 2 | moving | 2 | CLOCK_UNSYNCED *(proposed)* |
| | | 3 | fault | 3 | QUEUE_DROPPED *(proposed)* |
| | | 0xFF | stub, drivers missing *(proposed)* | 4 | DISTURBANCE *(proposed)* |

## TCP gateway framing (port 9001)

Every frame is `u32 length | u8 frame_type | payload`, where `length = 1 + len(payload)`.

| # | Dir | Frame | Payload |
|---|---|---|---|
| 1 | S→B | NONCE | 16 random bytes, sent right after connect |
| 2 | B→S | HELLO | `device_id u32, boot_id u32, fw u16, flags u8` + `HMAC-SHA256(token, nonce ‖ those 11 B)` (32 B), 43 B in all |
| 3 | S→B | STATE | `stream_on u8, batch_interval_ms u16, sample_rate_hz u16` |
| 4 | B→S | BATCH | one MSG_BATCH message |
| 5 | S→B | ACK | `boot_id u32, seq u32`: everything ≤ seq is stored |
| 6 | S→B | PING | `t1 u64` (server µs) |
| 7 | B→S | PONG | `t1 u64, t2 u64, t3 u64` |
| 8 | S→B | CMD | *proposal*: `cmd_id u32, cmd u8, args…` |
| 9 | B→S | EVENT | *proposal*: `t_us u64, seq_at u32, event u8, args…` |

`FrameParser` is incremental. Bytes can arrive in any split, and it stops after each complete frame.
A length of 0, or a frame bigger than the 600 B receive buffer, is an error, and the connection is
dropped.

### Connection lifecycle

```mermaid
sequenceDiagram
    autonumber
    participant B as Board (GatewayClient)
    participant S as Server (realtime/gateway.py)
    B->>S: TCP connect (3 s timeout)
    S->>B: NONCE (16 B)
    B->>S: HELLO(device_id, boot_id, fw, flags) + HMAC(token, nonce‖fields)
    Note over S: verifies HMAC. Unknown device or bad tag gets a silent close.<br/>A new boot_id resets the server's live seq and clock offset
    S->>B: STATE(stream_on, batch_interval_ms, rate)
    Note over B: registered. last_sent = last_acked (resend)<br/>first BATCH goes out at once
    par ping burst
        S->>B: PING ×5, 100 ms apart, then every 2 s
        B->>S: PONG(t1, t2, t3)
    and telemetry
        loop every batch_interval_ms while stream_on
            B->>S: BATCH(samples after last_sent, ≤ 500 per frame)
            S->>B: ACK(boot_id, last seq of batch), after the DB commit
        end
    and live
        loop every 5 samples (50 ms) while stream_on
            B-->>S: UDP LIVE (200 B)
        end
    end
```

### Reconnect

```mermaid
flowchart TD
    D["Disconnected"] --> W{"Wi-Fi up and<br/>credentials present?"}
    W -- no --> D
    W -- yes --> T{"now ≥ retry_at?"}
    T -- no --> D
    T -- yes --> C["connect()"]
    C -- fail --> B["retry_at = now + backoff<br/>backoff ×2, cap 10 s"] --> D
    C -- ok --> N["await NONCE → send HELLO → await STATE"]
    N -- "no STATE within 10 s" --> B
    N -- STATE --> R["Registered<br/>backoff reset to 250 ms"]
    R -- "no frame for 15 s / peer closed /<br/>write failed / bad frame" --> B
```

The server's `IDLE_TIMEOUT` is 15 s. Its PINGs every 2 s keep the connection alive, so the board
doesn't need a keep-alive of its own.

## Clock (`src/net/clock_sync.*`)

```mermaid
sequenceDiagram
    participant S as Server
    participant B as Board
    Note over B: before the first PING: epoch_offset = 0,<br/>samples carry FLAG_CLOCK_UNSYNCED
    S->>B: PING(t1)
    Note over B: mono_rx = esp_timer_get_time() when the bytes are read<br/>first PING only: epoch_offset = t1 − mono_rx
    Note over B: t2 = mono_rx + offset, t3 = now() just before writing
    B->>S: PONG(t1, t2, t3)
    Note over S: tracks the offset from the lowest-RTT exchanges<br/>(the board never adjusts the epoch again)
```

`board_now_us() = esp_timer_get_time() + epoch_offset_us`. It is read from core 1 for every sample,
under a `portMUX` lock, because a 64-bit read isn't atomic on Xtensa.

## CMD / EVENT (proposal: agree with the server owner)

### CMD codes

| Code | Name | Args |
|---|---|---|
| 1 | SET_MODE | `mode u8` (0 passive, 1 active) |
| 2 | START_CALIBRATION | – |
| 3 | STOP | – |
| 4 | PAUSE | – |
| 5 | RESUME | – |
| 6 | SET_DISRUPTION | `max_pct_x100 u16, min_ms u16, max_ms u16, rest_min_ms u16, rest_max_ms u16, ramp_ms u16` |
| 7 | CLEAR_FAULT | – |
| 8 | FORGET_WIFI | – |
| 9 | START_OTA | `url_len u16, url[url_len], sha256[32]` (url ≤ 256) |
| 10 | SET_CONFIG | *not implemented* |
| 11 | ENTER_MAINTENANCE | – *(proposed)* |
| 12 | EXIT_MAINTENANCE | – *(proposed)* |

### EVENT codes

| Code | Name | Args after the 13 B header |
|---|---|---|
| 1 | STATE_CHANGED | `from u8, to u8` (`OpState` values) |
| 2 | CMD_RESULT | `cmd_id u32, ok u8, reason u8` |
| 3 | CALIBRATION_RESULT | `ok u8, reason u8, flags u8` |
| 4 | FAULT | `code u16` (`FaultCode`) |
| 5 | DISTURBANCE_START | `id u32, offsets 4 × i16 (0.01 %BW), duration_ms u16` |
| 6 | DISTURBANCE_END | `id u32` |
| 7 | OTA_PROGRESS | `pct u8` |
| 8 | SESSION_SEED | `seed u32, body_weight_kg f32` *(proposed)* |

`OpState` values: 0 BOOT, 1 SELF_TEST, 2 IDLE, 3 CALIBRATING, 4 READY, 5 PASSIVE, 6 ACTIVE,
7 PAUSED, 8 FAULT, 9 MAINTENANCE, 10 OTA_UPDATING.

`CMD_RESULT` reasons: 0 OK, 1 INVALID_STATE, 2 BAD_ARGS, 3 UNKNOWN_CMD, 4 BUSY, 5 NOT_IMPLEMENTED,
6 FAILED.

`FaultCode`: 1 ESTOP, 2 LOAD_CELL_TIMEOUT, 3 SENSOR_NAN, 4 CELL_SATURATED, 5 TILT_LIMIT,
6 LOAD_SANITY, 7 LOOP_OVERRUN, 8 SELF_TEST_FAILED, 9 IMU_TIMEOUT, 10 ACTUATOR_FAULT.

Calibration `reason`: 0 OK, 1 CELL_DEAD, 2 SATURATED, 3 IMU_NOT_LEVEL, 4 ABORTED, 5 SENSOR_FAULT.
Calibration `flags`: bit0 SWEEP_SKIPPED, bit1 HOMING_SKIPPED.

## UDP live (port 9000)

The server (`realtime/udp.py`) checks, in order: size, header, `msg_type == LIVE`, known device, tag,
`boot_id` matches HELLO, `seq > last_live_seq`, and a running session.

> **Server change needed:** `udp.py` currently drops anything that isn't exactly 56 B (1 sample).
> Until it accepts `count` 1..N, build with `-DLIVE_SAMPLES_PER_PACKET=1`.

The board resolves the server host once each time it registers, and sends live packets only while
registered **and** `stream_on`.
