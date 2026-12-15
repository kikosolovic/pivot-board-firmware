# Provisioning, configuration and OTA

> **Out of date in parts:** this page describes the v1 release (200 Hz `control_task`, wire v1, old pages). The current release is described in [release_v2.md](release_v2.md) and [protocol.md](protocol.md).

## BLE provisioning (`src/net/ble_prov.*`)

This uses Espressif's provisioning manager over BLE with security 1 (proof of possession). Arduino-ESP32
v3 (IDF 5.5) ships `network_prov_mgr_*`, the successor to `wifi_prov_mgr_*` with the same API and
protocol, so that is what is called.

- **Service name:** `PIVOT_XXYYZZ`, the last 3 bytes of the STA MAC.
- **PoP:** `BLE_PROV_POP` (currently a constant, `pivot-pop`; make it per device before release).
- **Custom endpoint:** `pivot-config`.

```mermaid
sequenceDiagram
    participant App as Mobile app (ESP provisioning lib)
    participant P as network_prov_mgr (board)
    participant E as pivot-config handler
    participant N as NVS
    participant W as esp_wifi
    Note over P: started by net_task when the BLE policy says ON
    App->>P: BLE connect, security 1 handshake (PoP)
    App->>E: pivot-config: {"device_id":1,"device_token":"…",<br/>"server_host":"10.0.0.2","udp_port":9000,"tcp_port":9001}
    E->>N: config_store::saveCredentials()
    E-->>App: {"ok":true}  /  {"ok":false,"err":"json|fields|empty"}
    App->>P: Wi-Fi scan / send SSID + password (network_config)
    P->>W: set config, connect
    P-->>App: Wi-Fi status (connecting / connected / failed)
    Note over P: on success the manager ends by itself (NETWORK_PROV_END)
    P->>P: net_task: ble_prov::tick() → stop + deinit (BT memory kept)
```

> Order matters. The app must write `pivot-config` **before** sending the Wi-Fi credentials,
> because the service stops once Wi-Fi provisioning succeeds.

`btInUse()` is overridden to return `true`. Without that, `initArduino()` releases the BT controller
memory at boot and BLE could never start.

## When BLE is on

See the [BLE policy flowchart](state_machines.md#ble-policy-blepolicywantson). In short: no
credentials, Wi-Fi failing for 3 min, or the first 5 min after boot while IDLE. Never in
CALIBRATING, READY, PASSIVE, ACTIVE, PAUSED or OTA_UPDATING.

## Reset to unconfigured (no buttons on the board)

```mermaid
flowchart LR
    A["CMD FORGET_WIFI<br/>(IDLE, FAULT, MAINTENANCE)"] --> F["net_task: gateway disconnect,<br/>wifi_mgr::forget() (erase AP config)"]
    B["3 power cycles,<br/>each within 10 s of boot"] --> BC["NVS boot_counter ≥ 3<br/>(cleared after 10 s uptime)"] --> F
    C["Wi-Fi failing ≥ 3 min"] --> BLE["BLE reopens by itself<br/>(credentials kept)"]
    F --> BLE2["no credentials → BLE ON → app re-provisions"]
```

Only the Wi-Fi credentials are erased. `device_id`, the token and the server host stay in NVS.
(OPEN, decision 14: these three methods are proposed, not confirmed.)

## NVS config (`src/storage/config_schema.h`, namespace `pivot`)

| Key | Type | Default | Written by |
|---|---|---|---|
| `schema_ver` | u16 | 1 | load / migration |
| `device_id` | u32 | 0 | BLE `pivot-config` |
| `device_token` | string ≤ 64 | "" | BLE `pivot-config`. HMAC key; **never logged, never sent** |
| `server_host` | string ≤ 64 | "" | BLE `pivot-config` |
| `udp_port` / `tcp_port` | u16 | 9000 / 9001 | BLE `pivot-config` |
| `lc_tare` | 4 × f32 blob | 0 | calibration |
| `lc_scale` | 4 × f32 blob | 20000 counts/kg (placeholder) | *(no writer yet)* |
| `imu_off_roll` / `imu_off_pitch` | f32 | 0 | calibration |
| `sweep_cal` | `SweepCal` blob | invalid | calibration sweep |
| `disrupt_prof` | `DisruptionProfile` blob | `kGentle` | CMD SET_DISRUPTION |
| `ble_boot_min` | u16 | 5 | *(no writer yet)* |
| `wifi_fail_min` | u16 | 3 | *(no writer yet)* |
| `web_debug` | bool | `PIVOT_WEB_DEBUG_FORCED` | `config_store::saveWebDebug` (no command yet) |
| `boot_counter` | u32 | 0 | main / net_task |
| *(Wi-Fi SSID/password)* | – | – | stored by esp_wifi, not in this namespace |

```mermaid
flowchart TD
    L["config_store::load()"] --> D["fill defaults"] --> C["read credentials<br/>(always)"]
    C --> V{"schema_ver == 1?"}
    V -- yes --> R["read the rest"]
    V -- no --> M["remove non-credential keys,<br/>write schema_ver = 1<br/>(credentials are never wiped)"]
```

Thread model: `load()` runs once in `setup()`. After that, `get()` returns a mutex-protected copy.
Calibration and disruption saves requested by core 1 go through `ipc::requestSave*` and are written
by net_task, so the control loop never waits on flash.

## OTA (`src/net/ota.*`)

> **Removed for now** (`PIVOT_OTA=0`, `PIVOT_WEB_OTA=0`). The partition table is `huge_app.csv`:
> one 3 MB app slot, so there is nothing to update into. A server `START_OTA` is accepted by the op
> SM, `ota::start()` returns false and the board goes back to IDLE (`OTA_UPDATING → IDLE`). The code
> below and the `/ota` upload page (`src/web/ota_page.cpp`) are kept. To reconnect: set
> `board_build.partitions = min_spiffs.csv`, then `-DPIVOT_OTA=1` and/or `-DPIVOT_WEB_OTA=1`, and
> flash once over USB (a partition table cannot change through OTA).

```mermaid
sequenceDiagram
    participant S as Server
    participant N as net_task
    participant C as control_task (op SM)
    participant O as ota task (core 0)
    participant H as HTTP server
    S->>N: CMD START_OTA(url, sha256)
    N->>N: CommandHandler keeps url + sha256
    N->>C: Command START_OTA
    alt op state == IDLE
        C->>C: IDLE → OTA_UPDATING
        C-->>N: CMD_RESULT ok, STATE_CHANGED
        N->>O: ota::start(url, sha)
        O->>H: HTTP GET
        loop chunks of 1 KB
            H-->>O: data
            O->>O: SHA-256 update + Update.write
            O-->>S: OTA_PROGRESS every 10 % (via eventQueue)
            O->>O: abort if op state left OTA_UPDATING
        end
        alt SHA-256 matches
            O->>O: Update.end(true), OTA_PROGRESS 100
            O->>O: wait 1.5 s, ESP.restart()
            Note over O: new image boots as PENDING_VERIFY
            N->>N: first successful gateway registration → markAppValid()
        else mismatch / HTTP error / stall
            O->>O: Update.abort()
            O->>C: kInternalOtaFailed → OTA_UPDATING → IDLE
        end
    else other state
        C-->>N: CMD_RESULT(ok=0, INVALID_STATE)
    end
```

- **Partition table (when OTA is on):** `min_spiffs.csv`, 2 × 1.9 MB app slots and about 128 KB LittleFS.
- **Rollback:** `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` is set in this Arduino core build. If the new
  image never registers with the gateway, the next reset rolls back to the old one.
- **No TLS:** HTTPClient is built with `HTTPCLIENT_NOSECURE` to save flash. Integrity comes from the
  SHA-256 in the CMD frame, which is itself delivered over the HMAC-authenticated gateway session.
