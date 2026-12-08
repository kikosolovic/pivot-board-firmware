#include "net/net_task.h"

#include <Arduino.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <new>

#include "app/command_handler.h"
#include "app/conn_state_machine.h"
#include "app/ipc.h"
#include "build_config.h"
#include "net/ble_prov.h"
#include "net/gateway_client.h"
#include "net/ota.h"
#include "net/transport.h"
#include "net/udp_live.h"
#include "net/wifi_mgr.h"
#include "storage/config_store.h"
#include "telemetry/event_buffer.h"
#include "telemetry/packet_codec.h"
#include "telemetry/ring_buffer.h"
#include "util/log.h"
#include "web/debug_server.h"

namespace net_task {
namespace {

constexpr const char* TAG = "net";

StaticTask_t g_tcb;
StackType_t g_stack[NET_TASK_STACK];

// Outage buffer (RING_BUFFER_SAMPLES), allocated once in allocBuffers() the
// first time BLE provisioning is off: BLE and the buffer never share the heap
// (BT memory is freed for good when provisioning stops). Never freed. The
// gateway client is placement-constructed with it; until then both are null
// and samples are dropped (nothing to send them to while provisioning).
constexpr size_t kRingBlockSamples = RING_BUFFER_SAMPLES / RING_BUFFER_BLOCKS;
uint8_t* g_ring_blocks[RING_BUFFER_BLOCKS] = {};
alignas(SampleRing) uint8_t g_ring_mem[sizeof(SampleRing)];
alignas(GatewayClient) uint8_t g_gw_mem[sizeof(GatewayClient)];
SampleRing* g_ring_ptr = nullptr;
GatewayClient* g_gw_ptr = nullptr;
EventBuffer g_events;
CommandHandler g_cmds;
ConnStateMachine g_conn;

// Survives esp_restart() (not power loss): asks the next boot to open BLE.
constexpr uint32_t kProvBootMagic = 0x50524F56U;  // "PROV"
RTC_NOINIT_ATTR uint32_t g_prov_boot_request;

uint32_t g_boot_id = 0U;
bool g_prov_boot = false;          // this boot is a reboot into provisioning
bool g_had_creds_at_boot = false;  // read before provisioning clears the STA config
bool g_boot_counter_cleared = false;
bool g_was_registered = false;
bool g_forget_pending = false;
uint32_t g_udp_last_count = 0U;
uint32_t g_udp_pps = 0U;
uint32_t g_udp_window_ms = 0U;
uint32_t g_ble_retry_at_ms = 0U;

bool registered() { return (g_gw_ptr != nullptr) && g_gw_ptr->registered(); }

void handleCoreEvent(const EventRecord& e) {
    const bool is_result = (e.len >= (wire::kEventHeaderLen + 6U)) && (e.data[12] == wire::kEvtCmdResult);
    if (is_result && debug_server::isWebCmd(codec::getU32(&e.data[13]))) {
        // Command from the debug page: the server never sent it, so keep it off the uplink.
        debug_server::onCmdResult(codec::getU32(&e.data[13]), e.data[17] != 0U, e.data[18]);
        return;
    }
    (void)g_events.push(e);
    if (is_result) {
        const uint32_t id = codec::getU32(&e.data[13]);
        const bool ok = e.data[17] != 0U;
        g_cmds.recordResult(id, ok, e.data[18]);
        const int code = g_cmds.cmdOf(id);
        if (ok && (code == wire::kCmdForgetWifi)) { g_forget_pending = true; }
        if (g_cmds.otaPending(id)) {
            if (ok) {
                const OtaRequest& r = g_cmds.ota();
                if (!ota::start(r.url, r.sha256)) {
                    Command c{};
                    c.cmd = ipc::kInternalOtaFailed;
                    (void)ipc::postCommand(c);
                }
            }
            g_cmds.clearOta();
        }
    }
}

void drainEvents() {
    EventRecord e{};
    while (xQueueReceive(ipc::eventQueue(), &e, 0) == pdTRUE) { handleCoreEvent(e); }
}

void drainSamples() {
    Sample s{};
    if (g_ring_ptr == nullptr) {   // provisioning: no server yet, drop
        while (xQueueReceive(ipc::sampleQueue(), &s, 0) == pdTRUE) {}
        return;
    }
    const bool send_udp = g_gw_ptr->registered() && g_gw_ptr->streamOn();
    uint8_t packed[SampleRing::kSampleBytes];
    while (xQueueReceive(ipc::sampleQueue(), &s, 0) == pdTRUE) {
        codec::packSample(s, packed);
        (void)g_ring_ptr->push(packed);       // overflow overwrites oldest; server records the gap
        udp_live::add(packed, g_boot_id, send_udp);
    }
}

[[noreturn]] void rebootIntoProvisioning(const char* why) {
    LOGW(TAG, "rebooting into BLE provisioning (%s)", why);
    g_prov_boot_request = kProvBootMagic;
    if (g_gw_ptr != nullptr) { g_gw_ptr->disconnect("provisioning"); }
    delay(100);
    esp_restart();
}

// Returns whether BLE is wanted this tick.
bool updateBle(uint32_t now_ms, bool has_creds) {
    const PivotConfig cfg = config_store::get();
    // A provisioning boot clears the STA config, so has_creds reads false
    // there: judge it by the credentials the board booted with.
    const bool booted_provisioned = g_prov_boot && g_had_creds_at_boot && !ble_prov::provisioned();
    const uint32_t window_ms = static_cast<uint32_t>(cfg.ble_boot_window_min) * 60000U;
    if (booted_provisioned && (now_ms >= window_ms)) {
        LOGW(TAG, "provisioning window over without new credentials: normal reboot");
        if (ble_prov::active()) { ble_prov::stop(); }
        delay(100);
        esp_restart();
    }
    BlePolicyInputs bi{};
    bi.has_credentials = has_creds || booted_provisioned;
    bi.wifi_fail_ms = wifi_mgr::failDurationMs(now_ms);
    bi.uptime_ms = now_ms;
    bi.op_state = static_cast<OpState>(ipc::g_op_state.load());
    bi.ble_boot_window_min = cfg.ble_boot_window_min;
    bi.wifi_fail_min = cfg.wifi_fail_min;
    bi.prov_boot = g_prov_boot;
    const bool want = blePolicyWantsOn(bi);

    if (want && !ble_prov::active()) {
        if (!ble_prov::canStart() || (g_ring_ptr != nullptr)) {
            // BT memory is gone or the buffer holds the heap: only a reboot frees it.
            // In a provisioning boot, do not loop: the window reboot handles it.
            if (!g_prov_boot) { rebootIntoProvisioning(has_creds ? "Wi-Fi failing" : "no credentials"); }
        } else if (static_cast<int32_t>(now_ms - g_ble_retry_at_ms) >= 0) {
            if (!ble_prov::start()) {
                g_ble_retry_at_ms = now_ms + BLE_START_RETRY_MS;
                LOGW(TAG, "BLE provisioning start failed (free heap %u B)",
                     static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
            }
        }
    }
    if (!want && ble_prov::active() && !ble_prov::lingering()) { ble_prov::stop(); }
    ble_prov::tick();
    return want;
}

void logHeap(const char* when) {
    LOGI(TAG, "free internal heap %s: %u B (largest block %u B)", when,
         static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
         static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)));
}

void allocBuffers() {
    ble_prov::releaseMemory();   // no-op when provisioning already freed it
    for (uint32_t i = 0U; i < RING_BUFFER_BLOCKS; ++i) {
        g_ring_blocks[i] = static_cast<uint8_t*>(
            heap_caps_malloc(kRingBlockSamples * SampleRing::kSampleBytes, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
        if (g_ring_blocks[i] == nullptr) { LOGE(TAG, "ring block %u allocation failed", static_cast<unsigned>(i)); }
    }
    g_ring_ptr = new (g_ring_mem) SampleRing(g_ring_blocks, RING_BUFFER_BLOCKS, kRingBlockSamples);
    g_gw_ptr = new (g_gw_mem) GatewayClient(tcpTransport(), *g_ring_ptr, g_events, g_cmds);
    g_gw_ptr->setBootId(g_boot_id);
    LOGI(TAG, "ring buffer: %u samples (%u s)", static_cast<unsigned>(g_ring_ptr->capacity()),
         static_cast<unsigned>(g_ring_ptr->capacity() / SAMPLE_RATE_HZ));
    logHeap("after ring buffer");
    // The web server's async TCP task needs heap BLE cannot spare: start it here too.
    if (config_store::get().web_debug) {
        debug_server::begin();
        wifi_mgr::advertiseHttp(80U);
        logHeap("after web server");
    }
}

void taskMain(void*) {
    LOGI(TAG, "net task on core %d", xPortGetCoreID());
    logHeap("before Wi-Fi");
    wifi_mgr::begin();
    g_had_creds_at_boot = wifi_mgr::hasCredentials() && config_store::get().hasServerCredentials();
    logHeap("after Wi-Fi");
    udp_live::begin();

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(NET_TICK_MS));
        const uint32_t now = millis();

        if (!g_boot_counter_cleared && (now > POWER_CYCLE_WINDOW_MS)) {
            config_store::clearBootCounter();
            g_boot_counter_cleared = true;
        }

        wifi_mgr::tick(now);
        drainEvents();

        if (g_forget_pending) {
            g_forget_pending = false;
            if (g_gw_ptr != nullptr) { g_gw_ptr->disconnect("forget wifi"); }
            wifi_mgr::forget();
            g_conn.forgetCredentials();
        }

        const bool has_creds = wifi_mgr::hasCredentials() && config_store::get().hasServerCredentials();
        const bool want_ble = updateBle(now, has_creds);
        if ((g_ring_ptr == nullptr) && !want_ble && !ble_prov::active()) { allocBuffers(); }  // after any linger

        const bool wifi_up = wifi_mgr::up();
        if (g_gw_ptr != nullptr) { g_gw_ptr->tick(now, wifi_up && has_creds); }
        if (registered() && !g_was_registered) {
            udp_live::resolve();
            ota::markAppValid();
        }
        g_was_registered = registered();
        if (!registered()) { ipc::g_streaming.store(false); }

        drainSamples();

        if (g_conn.update(ConnInputs{has_creds, ble_prov::active(), wifi_up, registered()})) {
            LOGI(TAG, "conn %s -> %s", connStateName(g_conn.previous()), connStateName(g_conn.state()));
            ipc::g_conn_state.store(static_cast<uint8_t>(g_conn.state()));
        }

        ipc::servicePersist();

        if ((now - g_udp_window_ms) >= 1000U) {
            const uint32_t c = udp_live::packetsSent();
            g_udp_pps = c - g_udp_last_count;
            g_udp_last_count = c;
            g_udp_window_ms = now;
        }

        if (debug_server::running()) {
            debug_server::NetStatus st{};
            st.op_state = opStateName(static_cast<OpState>(ipc::g_op_state.load()));
            st.conn_state = connStateName(g_conn.state());
            st.rssi = wifi_mgr::rssi();
            st.ring_fill = (g_ring_ptr != nullptr) ? static_cast<uint32_t>(g_ring_ptr->size()) : 0U;
            st.ring_cap = (g_ring_ptr != nullptr) ? static_cast<uint32_t>(g_ring_ptr->capacity()) : 0U;
            st.last_ack = (g_gw_ptr != nullptr) ? g_gw_ptr->lastAckedSeq() : 0;
            st.udp_pps = g_udp_pps;
            st.ble_active = ble_prov::active();
            st.streaming = registered() && g_gw_ptr->streamOn();
            debug_server::tick(now, st);
        }
    }
}

}  // namespace

void start(uint32_t boot_id, bool forget_wifi) {
    g_boot_id = boot_id;
    g_forget_pending = forget_wifi;
    g_prov_boot = (esp_reset_reason() == ESP_RST_SW) && (g_prov_boot_request == kProvBootMagic);
    g_prov_boot_request = 0U;
    if (g_prov_boot) { LOGI(TAG, "provisioning boot: BLE opens at once"); }
    (void)xTaskCreateStaticPinnedToCore(taskMain, "net", NET_TASK_STACK, nullptr, NET_TASK_PRIO, g_stack, &g_tcb,
                                        CORE_NET);
}

}  // namespace net_task
