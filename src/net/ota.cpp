#include "net/ota.h"

#include <atomic>

#include "build_config.h"

#if PIVOT_OTA
#include <Arduino.h>
#include <HTTPClient.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <string.h>

#include "app/event_builder.h"
#include "app/ipc.h"
#include "build_config.h"
#include "crypto/hmac_sha256.h"
#include "net/clock_sync.h"
#include "util/log.h"
#endif

namespace ota {
namespace {

// Held by whichever OTA path owns Update: the server pull (start()) or the
// web upload (tryClaim(), PIVOT_WEB_OTA). Only one image can be written at a time.
std::atomic<bool> g_running{false};

#if PIVOT_OTA

constexpr const char* TAG = "ota";
constexpr uint32_t kHttpTimeoutMs = 15000U;
constexpr uint32_t kChunk = 1024U;

StaticTask_t g_tcb;
StackType_t g_stack[OTA_TASK_STACK];
TaskHandle_t g_task = nullptr;
char g_url[OTA_URL_MAX + 1U];
uint8_t g_sha[32];

void progress(uint8_t pct) {
    (void)ipc::postEvent(evt::otaProgress(clock_sync::nowUs(), ipc::g_last_seq.load(), pct));
}

bool stillWanted() { return ipc::g_op_state.load() == static_cast<uint8_t>(OpState::kOtaUpdating); }

bool run() {
    HTTPClient http;
    http.setTimeout(kHttpTimeoutMs);
    if (!http.begin(g_url)) { LOGE(TAG, "bad url"); return false; }
    const int code = http.GET();
    if (code != HTTP_CODE_OK) {
        LOGE(TAG, "HTTP %d", code);
        http.end();
        return false;
    }
    const int total = http.getSize();
    if ((total <= 0) || !Update.begin(static_cast<size_t>(total))) {
        LOGE(TAG, "Update.begin failed (size %d)", total);
        http.end();
        return false;
    }
    NetworkClient* stream = http.getStreamPtr();
    Sha256 sha;
    sha.begin();
    static uint8_t buf[kChunk];
    int done = 0;
    uint8_t last_pct = 0U;
    uint32_t last_data_ms = millis();
    progress(0U);
    while (done < total) {
        if (!stillWanted()) { LOGW(TAG, "aborted (state changed)"); Update.abort(); http.end(); return false; }
        const size_t avail = stream->available();
        if (avail == 0U) {
            if ((millis() - last_data_ms) > kHttpTimeoutMs) { LOGE(TAG, "stalled"); Update.abort(); http.end(); return false; }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        const int n = stream->readBytes(buf, (avail < kChunk) ? avail : kChunk);
        if (n <= 0) { continue; }
        last_data_ms = millis();
        sha.update(buf, static_cast<size_t>(n));
        if (Update.write(buf, static_cast<size_t>(n)) != static_cast<size_t>(n)) {
            LOGE(TAG, "flash write failed");
            Update.abort();
            http.end();
            return false;
        }
        done += n;
        const uint8_t pct = static_cast<uint8_t>((static_cast<int64_t>(done) * 100) / total);
        if (pct >= static_cast<uint8_t>(last_pct + 10U)) { last_pct = pct; progress(pct); }
    }
    http.end();
    uint8_t digest[32];
    sha.finish(digest);
    if (!constTimeEqual(digest, g_sha, sizeof(digest))) {
        LOGE(TAG, "SHA-256 mismatch: image rejected");
        Update.abort();
        return false;
    }
    if (!Update.end(true)) {
        LOGE(TAG, "Update.end failed: %s", Update.errorString());
        return false;
    }
    progress(100U);
    return true;
}

void taskMain(void*) {
    LOGI(TAG, "starting download");
    const bool ok = run();
    if (ok) {
        LOGI(TAG, "image verified, rebooting");
        vTaskDelay(pdMS_TO_TICKS(1500));  // let net_task flush the last events
        ESP.restart();
    }
    Command c{};
    c.cmd = ipc::kInternalOtaFailed;
    (void)ipc::postCommand(c);
    g_task = nullptr;
    release();
    vTaskDelete(nullptr);
}
#endif  // PIVOT_OTA

}  // namespace

#if PIVOT_OTA
bool start(const char* url, const uint8_t sha256[32]) {
    if (!tryClaim()) { return false; }
    strncpy(g_url, url, OTA_URL_MAX);
    g_url[OTA_URL_MAX] = '\0';
    memcpy(g_sha, sha256, sizeof(g_sha));
    g_task = xTaskCreateStaticPinnedToCore(taskMain, "ota", OTA_TASK_STACK, nullptr, OTA_TASK_PRIO, g_stack, &g_tcb,
                                           CORE_NET);
    if (g_task == nullptr) { release(); }
    return g_task != nullptr;
}
#else
// OTA removed (single app slot): the op SM already went to OTA_UPDATING, so the
// caller reports the failure and the board returns to IDLE.
bool start(const char*, const uint8_t*) { return false; }
#endif

bool running() { return g_running.load(); }

bool tryClaim() {
    bool expected = false;
    return g_running.compare_exchange_strong(expected, true);
}

void release() { g_running.store(false); }

void markAppValid() {
#if PIVOT_OTA
    const esp_partition_t* running_part = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    if ((esp_ota_get_state_partition(running_part, &st) == ESP_OK) && (st == ESP_OTA_IMG_PENDING_VERIFY)) {
        (void)esp_ota_mark_app_valid_cancel_rollback();
        LOGI(TAG, "new image marked valid");
    }
#endif
}

}  // namespace ota
