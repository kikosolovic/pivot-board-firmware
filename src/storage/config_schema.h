// NVS config schema (spec 12), namespace "pivot". Unencrypted.
#pragma once

#include <stdint.h>
#include <string.h>

#include "build_config.h"
#include "calibration/calibration.h"
#include "control/disruption_profile.h"

constexpr uint16_t CONFIG_SCHEMA_VERSION = 1U;
constexpr const char* NVS_NAMESPACE = "pivot";
constexpr size_t DEVICE_TOKEN_MAX = 64U;
constexpr size_t SERVER_HOST_MAX = 64U;

struct PivotConfig {
    uint16_t schema_ver;

    // Credentials (from BLE provisioning). Never wiped by a schema migration.
    uint32_t device_id;
    char device_token[DEVICE_TOKEN_MAX + 1U];  // HMAC key; never logged, never sent
    char server_host[SERVER_HOST_MAX + 1U];
    uint16_t udp_port;
    uint16_t tcp_port;

    // Calibration
    float lc_tare[4];       // raw counts at zero load, FL FR BL BR
    float lc_scale[4];      // counts per kg
    float imu_off_roll;     // deg
    float imu_off_pitch;    // deg
    SweepCal sweep_cal;

    DisruptionProfile disrupt_profile;

    uint16_t ble_boot_window_min;
    uint16_t wifi_fail_min;
    bool web_debug;

    bool hasServerCredentials() const {
        return (device_id != 0U) && (device_token[0] != '\0') && (server_host[0] != '\0');
    }
};

inline void configDefaultsNonCredential(PivotConfig* c) {
    c->schema_ver = CONFIG_SCHEMA_VERSION;
    for (int i = 0; i < 4; ++i) {
        c->lc_tare[i] = 0.0F;
        c->lc_scale[i] = DEFAULT_LC_SCALE_COUNTS_PER_KG;
    }
    c->imu_off_roll = 0.0F;
    c->imu_off_pitch = 0.0F;
    memset(&c->sweep_cal, 0, sizeof(c->sweep_cal));
    c->disrupt_profile = disruption_presets::kGentle;
    c->ble_boot_window_min = 5U;
    c->wifi_fail_min = 3U;
    c->web_debug = (PIVOT_WEB_DEBUG_FORCED != 0);
}

inline void configDefaults(PivotConfig* c) {
    memset(c, 0, sizeof(*c));
    configDefaultsNonCredential(c);
    c->udp_port = DEFAULT_UDP_PORT;
    c->tcp_port = DEFAULT_TCP_PORT;
}
