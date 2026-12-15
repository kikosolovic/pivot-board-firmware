# Telemetry path and buffering

> **Out of date in parts:** this page describes the v1 release (200 Hz `control_task`, wire v1, old pages). The current release is described in [release_v2.md](release_v2.md) and [protocol.md](protocol.md).

## The path of one sample

```mermaid
flowchart LR
    A["control_task<br/>build Sample (struct)"] -->|"postSample, timeout 0"| Q[["sampleQueue<br/>32 deep"]]
    A -. "queue full" .-> X["dropped<br/>QUEUE_DROPPED on next sample"]
    Q -->|"net_task drains every 10 ms"| P["codec::packSample<br/>→ 36 wire bytes"]
    P --> R["SampleRing::push<br/>(oldest overwritten when full)"]
    P --> U["udp_live::add<br/>send when 5 collected"]
    U -->|"registered ∧ stream_on"| UDP(("UDP LIVE"))
    R -->|"every batch_interval_ms<br/>(default 2000)"| B["GatewayClient::sendBatches<br/>samples after last_sent"]
    B --> TCP(("TCP BATCH"))
    TCP --> ACK["ACK(boot, seq)"] -->|"ring.ack(seq)"| R
```

Every sample goes both into the ring **and** into the current UDP packet. UDP gives the live view
(lossy, under 250 ms). The ring and BATCH/ACK give the stored record (reliable, no gaps unless the
ring overflows).

## Ring buffer (`src/telemetry/ring_buffer.*`)

- **Capacity:** 2000 samples × 36 B ≈ 72 KB = 20 s at 100 Hz (`RING_BUFFER_SAMPLES`). The spec's
  3000 (30 s, 108 KB) does not fit: on the classic ESP32 without PSRAM about 155 KB of internal
  heap is free with Wi-Fi up and all BT memory released, and 3000 would leave ~47 KB for TCP, OTA
  and the debug server.
- **Storage:** 4 heap blocks of 500 samples, allocated once, the first time BLE provisioning is
  off (at boot on a provisioned board, after provisioning on a new one). BLE and the buffer never
  share the heap; BT memory is released first. Nothing is freed or reallocated afterwards. Until
  then there is no buffer or gateway client and samples are dropped.
- **Order:** samples are stored packed, in seq order (gaps allowed). `peekAfter` binary-searches the
  first seq above `last_sent` and returns up to `kMaxSpans` contiguous spans, so a BATCH is written
  straight from the ring with no copy.

```mermaid
flowchart LR
    subgraph Ring["logical ring: oldest → newest"]
        direction LR
        A1["seq ≤ last_acked<br/>(freed on ACK)"]:::acked
        A2["last_acked #lt; seq ≤ last_sent<br/>sent, waiting for ACK"]:::sent
        A3["seq > last_sent<br/>not sent yet"]:::new
        A1 --- A2 --- A3
    end
    classDef acked fill:#d0d0d0,color:#333
    classDef sent fill:#ffe08a,color:#333
    classDef new fill:#9fd3ff,color:#333
```

| Event | Effect |
|---|---|
| New sample | `push`. If full, drop the oldest (`overflows++`). The server sees the seq gap and records it in `Session.gaps` |
| BATCH timer | Send everything with `seq > last_sent`, in frames of at most 500. `last_sent` = last seq sent |
| ACK(boot, seq) | If `boot == boot_id` and seq is newer: `last_acked = seq`, `ring.ack(seq)` frees ≤ seq |
| Reconnect (STATE received) | `last_sent = last_acked`, so everything unacknowledged goes out again |
| `stream_on = 0` | Sampling continues into the ring. No UDP, no BATCH |

## Outage and recovery

```mermaid
sequenceDiagram
    participant C as control_task
    participant R as SampleRing
    participant G as GatewayClient
    participant S as Server
    G->>S: BATCH seq 0..199
    S->>G: ACK 199
    G->>R: ack(199)
    Note over G,S: Wi-Fi drops
    G-xS: (disconnect: idle timeout / write error)
    loop up to 20 s
        C->>R: push seq 200 … 2999 (ring keeps filling)
    end
    Note over G,S: Wi-Fi back, backoff 250 ms → 10 s
    G->>S: connect, NONCE, HELLO (same boot_id)
    S->>G: STATE
    Note over G: last_sent = last_acked = 199
    G->>S: BATCH seq 200..699
    G->>S: BATCH seq 700..1199 …
    S->>G: ACK 699, ACK 1199 …
```

If the outage lasts more than 20 s, the oldest samples are overwritten. The server then stores a gap
instead of stalling.

## Events (`src/telemetry/event_buffer.*`)

Events (state changes, command results, faults, disturbances) come from core 1 through `eventQueue`
and are held in a 64-entry `EventBuffer` until they count as delivered. There is no EVENT_ACK frame.
An event counts as delivered once **a BATCH written after it on the same TCP connection is ACKed**.
The server reads frames in order, so by then it has read the event.

```mermaid
stateDiagram-v2
    [*] --> Unsent : push()
    Unsent --> Sent : written as EVENT frame (flushEvents)
    Sent --> Confirmable : a BATCH ending at seq S is written afterwards<br/>(onBatchSent stores S)
    Confirmable --> [*] : ACK ≥ S (onAck)
    Sent --> Unsent : disconnect (onDisconnect)
    Confirmable --> Unsent : disconnect
    Unsent --> [*] : buffer full, oldest dropped
```

Duplicates are possible after a reconnect. The server can dedupe on `(t_us, event)`.

net_task also reads each `CMD_RESULT` as it passes through:

- It records the result in `CommandHandler`, so a repeated `cmd_id` gets the same answer.
- If it is a successful `FORGET_WIFI`, it erases the Wi-Fi credentials.
- If it is a successful `START_OTA`, it starts the OTA task with the URL and SHA-256 it kept.
