// Connectivity state machine and BLE policy (spec 6, 9). Pure logic, owned by
// net_task on core 0.
//
//   UNPROVISIONED -> PROVISIONING(BLE) -> WIFI_CONNECTING -> REGISTERING -> ONLINE
//   ONLINE <-> OFFLINE (sampling continues into the ring buffer)
#pragma once

#include <stdint.h>

#include "app/events.h"

struct ConnInputs {
    bool has_credentials;   // Wi-Fi + device id/token/server host present
    bool ble_active;        // provisioning service running
    bool wifi_up;
    bool registered;        // gateway HELLO accepted (STATE received)
};

class ConnStateMachine {
public:
    // Re-derives the state from the inputs. Returns true when it changed.
    bool update(const ConnInputs& in);
    ConnState state() const { return state_; }
    ConnState previous() const { return prev_; }
    void forgetCredentials() { ever_online_ = false; }

private:
    ConnState state_ = ConnState::kUnprovisioned;
    ConnState prev_ = ConnState::kUnprovisioned;
    bool ever_online_ = false;
};

struct BlePolicyInputs {
    bool has_credentials;
    uint32_t wifi_fail_ms;      // how long Wi-Fi has failed in a row (0 when up)
    uint32_t uptime_ms;
    OpState op_state;
    uint16_t ble_boot_window_min;  // M, default 5: length of a provisioning boot's window
    uint16_t wifi_fail_min;        // N, default 3
    bool prov_boot;                // this boot was a reboot into provisioning
};

// BLE is ON when: no credentials, or Wi-Fi failed N min in a row, or within
// M min of a provisioning boot. NEVER in CALIBRATING, READY, PASSIVE, ACTIVE,
// PAUSED (or OTA_UPDATING). BT memory is freed after each provisioning run,
// so net_task turns "wanted again" into a reboot into provisioning.
bool blePolicyWantsOn(const BlePolicyInputs& in);
