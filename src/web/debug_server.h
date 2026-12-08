// Web debug page (spec 14): ESPAsyncWebServer + WebSocket on core 0.
// Enabled by env:debug (PIVOT_WEB_DEBUG_FORCED) or the NVS flag web_debug.
// Assets are gzipped in LittleFS (data/). Push ~20 Hz, 5 Hz while streaming.
#pragma once

#include <stdint.h>

namespace debug_server {

struct NetStatus {
    const char* op_state;
    const char* conn_state;
    int8_t rssi;
    uint32_t ring_fill;
    uint32_t ring_cap;
    int64_t last_ack;
    uint32_t udp_pps;
    bool ble_active;
    bool streaming;
};

// Commands sent from the page (PIVOT_WEB_CONTROL) carry cmd_ids in this range so
// their CMD_RESULT events go back to the page instead of to the server.
constexpr uint32_t kWebCmdIdBase = 0xFFFF0000U;
inline bool isWebCmd(uint32_t cmd_id) { return (cmd_id & 0xFFFF0000U) == kWebCmdIdBase; }

void begin();
// Net task: CMD_RESULT for a web command (isWebCmd), shown on the page.
void onCmdResult(uint32_t cmd_id, bool ok, uint8_t reason);
bool running();
// Called by net_task at its own pace; rate-limits itself.
void tick(uint32_t now_ms, const NetStatus& st);

}  // namespace debug_server
