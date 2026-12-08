// Network task, core 0, medium priority, 10 ms tick:
//   connectivity SM + BLE policy, gateway client, sample queue -> ring buffer +
//   UDP live packets, event queue -> event buffer, OTA trigger, NVS writes,
//   web debug push.
#pragma once

#include <stdint.h>

namespace net_task {

// forget_wifi: erase Wi-Fi credentials once Wi-Fi is up (power-cycle reset).
void start(uint32_t boot_id, bool forget_wifi);

}  // namespace net_task
