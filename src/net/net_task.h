// Network task (release build), core 0, 10 ms tick:
//   connectivity SM + BLE provisioning policy, SNTP (TLS certificate dates),
//   gateway client (wire v2, TLS or plain), sample queue -> ring buffer (while the
//   server has stream_on) + UDP LIVE, event queue -> EVENT frames, and the web page
//   (started once BLE has released its memory).
#pragma once

#include <stdint.h>

namespace net_task {

// forget_wifi: erase Wi-Fi credentials once Wi-Fi is up (power-cycle reset).
void start(uint32_t boot_id, bool forget_wifi);

}  // namespace net_task
