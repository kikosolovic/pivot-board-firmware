// PIVOT board firmware entry point: init config, create tasks, start.
// Spec: include/PIVOT_FIRMWARE_SPEC.md
#include <Arduino.h>
#include <esp_random.h>
#include <esp_system.h>

#include "build_config.h"
#if PIVOT_BENCH
#include "bench/bench.h"
#else
#include "app/ipc.h"
#include "control/control_task.h"
#include "net/net_task.h"
#endif
#include "storage/config_store.h"
#include "util/log.h"
#include "version.h"

void setup() {
    Serial.begin(115200);
    LOGI("main", "PIVOT firmware %s (fw %u)", FW_VERSION_STRING, FW_VERSION);

    PivotConfig cfg;
    config_store::load(&cfg);

    // Reset to unconfigured: three quick power cycles (counter cleared after
    // POWER_CYCLE_WINDOW_MS of uptime by net_task). Only power-on resets count
    // (the EN button reports one too): software reboots (into provisioning,
    // OTA) and crash loops must not wipe Wi-Fi.
    // Not in the bench build: there every flash / serial-monitor open resets the board
    // (the USB chip's reset reads as power-on), and 3 of those would wipe Wi-Fi.
    const bool power_on = (PIVOT_BENCH == 0) && (esp_reset_reason() == ESP_RST_POWERON);
    const uint32_t boots = power_on ? config_store::bumpBootCounter() : 0U;
    const bool forget_wifi = boots >= POWER_CYCLE_RESET_COUNT;
    if (forget_wifi) {
        LOGW("main", "%u quick power cycles: forgetting Wi-Fi", static_cast<unsigned>(boots));
        config_store::clearBootCounter();
    }

#if PIVOT_BENCH
    bench::start(forget_wifi);   // bench test build: drivers + web page only
#else
    const uint32_t boot_id = esp_random();
    ipc::init();
    control_task::start();
    net_task::start(boot_id, forget_wifi);
#endif
}

void loop() {
    // All work happens in the pinned tasks.
    vTaskDelete(nullptr);
}
