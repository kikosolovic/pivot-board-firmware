// Wi-Fi station management. Credentials are stored by esp_wifi (written by the
// provisioning manager). Power save is OFF (WiFi.setSleep(false)).
// Once connected the board answers mDNS as MDNS_HOSTNAME.local (pivot.local).
#pragma once

#include <stdint.h>

namespace wifi_mgr {

void begin();
void tick(uint32_t now_ms);
bool hasCredentials();
bool up();
// How long Wi-Fi has been failing in a row (0 when connected or no credentials).
uint32_t failDurationMs(uint32_t now_ms);
int8_t rssi();
// Erases stored Wi-Fi credentials (FORGET_WIFI, power-cycle reset).
void forget();
bool powerSaveOn();
// Advertise an HTTP service on this port over mDNS (call before or after Wi-Fi is up).
void advertiseHttp(uint16_t port);

}  // namespace wifi_mgr
