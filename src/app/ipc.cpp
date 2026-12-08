#include "app/ipc.h"

#include <Arduino.h>

#include "build_config.h"
#include "storage/config_store.h"

namespace ipc {
namespace {
StaticQueue_t g_sample_q_buf;
uint8_t g_sample_q_storage[SAMPLE_QUEUE_DEPTH * sizeof(Sample)];
QueueHandle_t g_sample_q = nullptr;

StaticQueue_t g_cmd_q_buf;
uint8_t g_cmd_q_storage[COMMAND_QUEUE_DEPTH * sizeof(Command)];
QueueHandle_t g_cmd_q = nullptr;

StaticQueue_t g_evt_q_buf;
uint8_t g_evt_q_storage[EVENT_QUEUE_DEPTH * sizeof(EventRecord)];
QueueHandle_t g_evt_q = nullptr;

portMUX_TYPE g_snap_mux = portMUX_INITIALIZER_UNLOCKED;
DebugSnapshot g_snap = {};

std::atomic<int16_t> g_jog_permille[2] = {{0}, {0}};
std::atomic<uint32_t> g_jog_ms[2] = {{0U}, {0U}};
std::atomic<bool> g_zero_req{false};
}  // namespace

void setJog(uint8_t ch, float cmd) {
    if (ch > 1U) { return; }
    if (cmd > 1.0F) { cmd = 1.0F; }
    if (cmd < -1.0F) { cmd = -1.0F; }
    g_jog_permille[ch].store(static_cast<int16_t>(cmd * 1000.0F));
    g_jog_ms[ch].store(millis());
}

bool readJog(uint32_t now_ms, float out[2]) {
    bool any = false;
    for (int ch = 0; ch < 2; ++ch) {
        const bool live = (now_ms - g_jog_ms[ch].load()) <= ACT_JOG_DEADMAN_MS;
        const int16_t p = live ? g_jog_permille[ch].load() : static_cast<int16_t>(0);
        out[ch] = static_cast<float>(p) / 1000.0F;
        any = any || (p != 0);
    }
    return any;
}

void requestZeroActuators() { g_zero_req.store(true); }
bool takeZeroRequest() { return g_zero_req.exchange(false); }

std::atomic<uint8_t> g_op_state{static_cast<uint8_t>(OpState::kBoot)};
std::atomic<uint8_t> g_conn_state{static_cast<uint8_t>(ConnState::kUnprovisioned)};
std::atomic<uint32_t> g_last_seq{0U};
std::atomic<bool> g_streaming{false};

void init() {
    g_sample_q = xQueueCreateStatic(SAMPLE_QUEUE_DEPTH, sizeof(Sample), g_sample_q_storage, &g_sample_q_buf);
    g_cmd_q = xQueueCreateStatic(COMMAND_QUEUE_DEPTH, sizeof(Command), g_cmd_q_storage, &g_cmd_q_buf);
    g_evt_q = xQueueCreateStatic(EVENT_QUEUE_DEPTH, sizeof(EventRecord), g_evt_q_storage, &g_evt_q_buf);
}

QueueHandle_t sampleQueue() { return g_sample_q; }
QueueHandle_t commandQueue() { return g_cmd_q; }
QueueHandle_t eventQueue() { return g_evt_q; }

bool postSample(const Sample& s) { return xQueueSendToBack(g_sample_q, &s, 0) == pdTRUE; }
bool postEvent(const EventRecord& e) { return xQueueSendToBack(g_evt_q, &e, 0) == pdTRUE; }
bool postCommand(const Command& c) { return xQueueSendToBack(g_cmd_q, &c, pdMS_TO_TICKS(5)) == pdTRUE; }

void writeSnapshot(const DebugSnapshot& s) {
    portENTER_CRITICAL(&g_snap_mux);
    g_snap = s;
    portEXIT_CRITICAL(&g_snap_mux);
}

DebugSnapshot readSnapshot() {
    portENTER_CRITICAL(&g_snap_mux);
    const DebugSnapshot s = g_snap;
    portEXIT_CRITICAL(&g_snap_mux);
    return s;
}

namespace {
portMUX_TYPE g_persist_mux = portMUX_INITIALIZER_UNLOCKED;
bool g_save_cal = false;
bool g_save_disrupt = false;
CalResult g_cal = {};
DisruptionProfile g_disrupt = {};
}  // namespace

void requestSaveCalibration(const CalResult& cal) {
    portENTER_CRITICAL(&g_persist_mux);
    g_cal = cal;
    g_save_cal = true;
    portEXIT_CRITICAL(&g_persist_mux);
}

void requestSaveDisruption(const DisruptionProfile& p) {
    portENTER_CRITICAL(&g_persist_mux);
    g_disrupt = p;
    g_save_disrupt = true;
    portEXIT_CRITICAL(&g_persist_mux);
}

void servicePersist() {
    bool save_cal = false;
    bool save_disrupt = false;
    CalResult cal{};
    DisruptionProfile d{};
    portENTER_CRITICAL(&g_persist_mux);
    save_cal = g_save_cal;
    save_disrupt = g_save_disrupt;
    if (save_cal) { cal = g_cal; }
    if (save_disrupt) { d = g_disrupt; }
    g_save_cal = false;
    g_save_disrupt = false;
    portEXIT_CRITICAL(&g_persist_mux);
    if (save_cal) { config_store::saveCalibration(cal); }
    if (save_disrupt) { config_store::saveDisruption(d); }
}

}  // namespace ipc
