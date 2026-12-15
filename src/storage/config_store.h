// NVS (Preferences) read/write with schema version and defaults.
//
// Thread model: load() once in setup() before tasks start. After that each
// section has one writer (sensor calibration: core 1; credentials and network
// settings: core 0). Writes are serialized by a mutex.
#pragma once

#include "storage/config_schema.h"

namespace config_store {

// Loads config; on schema mismatch resets non-credential fields to defaults.
void load(PivotConfig* out);

// Snapshot of the current in-RAM config (copy, mutex protected).
PivotConfig get();

void saveCredentials(uint32_t device_id, const char* token, const char* host, uint16_t udp_port,
                     uint16_t tcp_port);
void clearCredentials();
// Secure (TLS + AES-GCM LIVE) or plain (TCP + HMAC LIVE) server connection.
void saveNetSecure(bool on);
// Bench build: load cell tare + scale and IMU level offsets, measured on the bench page.
// Load-cell tare and scale (page Save, Home, CALIBRATE). Does not touch the IMU level.
void saveLoadCal(const float lc_tare[4], const float lc_scale[4]);
// IMU level offsets: written only by the page's "Set level here". Read at boot; when
// they were never saved, the level is 0 / 0.
void saveImuLevel(float imu_off_roll, float imu_off_pitch);
void saveWebDebug(bool on);

// Power-cycle reset (spec 9): increments the NVS boot counter and returns the
// new value. clearBootCounter() is called after POWER_CYCLE_WINDOW_MS uptime.
uint32_t bumpBootCounter();
void clearBootCounter();

}  // namespace config_store
