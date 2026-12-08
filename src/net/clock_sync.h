// Board clock (spec 7.4). The epoch comes from the FIRST server PING after boot:
//   epoch_offset_us = t1 - esp_timer_get_time()
// and is never adjusted again (the server tracks the offset with PING/PONG).
// Before that, the offset is 0 and samples carry FLAG_CLOCK_UNSYNCED.
#pragma once

#include <stdint.h>

namespace clock_sync {

uint64_t monoUs();          // esp_timer_get_time()
uint64_t nowUs();           // monoUs() + epoch offset
bool synced();
// Called by net_task on every PING; only the first one sets the epoch.
void onPing(uint64_t t1_server_us, uint64_t mono_at_receive_us);

}  // namespace clock_sync
