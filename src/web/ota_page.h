// Firmware upload page at /ota (env:web only, PIVOT_WEB_OTA=1).
//   GET  /ota       upload page (embedded in flash, no LittleFS needed)
//   GET  /ota/info  JSON: version, running/next slot, op state, upload allowed
//   POST /ota       multipart firmware.bin -> inactive OTA slot -> reboot
// Uploads are accepted only in IDLE, MAINTENANCE or FAULT (no session, motors
// off) and abort if the board leaves those states mid-upload. The Update writer
// is shared with the server-triggered OTA through ota::tryClaim().
// The new image boots PENDING_VERIFY like any OTA image: it is marked valid when
// it registers with the gateway (ota::markAppValid), otherwise a reset rolls back.
#pragma once

#include <stdint.h>

class AsyncWebServer;

namespace ota_page {

// Registers the routes. Call before any catch-all handler (serveStatic "/").
void registerRoutes(AsyncWebServer& server);
// Called from the net task: reboots shortly after a successful upload.
void tick(uint32_t now_ms);

}  // namespace ota_page
