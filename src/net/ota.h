// REMOVED for now (PIVOT_OTA=0, single app slot): start() returns false, so a
// START_OTA ends back in IDLE, and markAppValid() does nothing. See build_config.h
// to reconnect it.
//
// Server-triggered OTA (spec 15): CMD START_OTA(url, sha256), only in IDLE.
// HTTP pull, SHA-256 verified before the new image is committed, OTA_PROGRESS
// events, reboot. The new image is marked valid only after it has registered
// with the gateway; otherwise the bootloader rolls back
// (CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE is set in this Arduino core build).
#pragma once

#include <stdint.h>

namespace ota {

// Starts the download task (core 0). The op SM must already be OTA_UPDATING.
bool start(const char* url, const uint8_t sha256[32]);
bool running();
// Exclusive claim on the Update writer, shared with the web upload page
// (src/web/ota_page.cpp). start() claims it itself.
bool tryClaim();
void release();
// Call once the gateway accepted HELLO: cancels a pending rollback.
void markAppValid();

}  // namespace ota
