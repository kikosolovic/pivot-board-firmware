#include "web/debug_server.h"

#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <stdio.h>

#include "app/events.h"
#include "app/ipc.h"
#include "build_config.h"
#include "protocol/wire_format.h"
#include "util/log.h"
#include "web/ota_page.h"
#if PIVOT_SIM
#include "sim/sim_world.h"
#endif

namespace debug_server {
namespace {
constexpr const char* TAG = "web";
AsyncWebServer* g_server = nullptr;
AsyncWebSocket* g_ws = nullptr;
uint32_t g_last_push_ms = 0U;
char g_json[3072];

// Last web command result, written and read by the net task only.
uint32_t g_res_id = 0U;
bool g_res_ok = false;
uint8_t g_res_reason = 0U;

#if PIVOT_WEB_CONTROL
// POST /api/cmd  c=<name>. Goes through the same op state machine as server
// commands, so every transition rule (and the actuator gating) still applies.
// Answers {"id":N}; the outcome arrives in the WebSocket push as "cmd".
struct WebCmd {
    const char* name;
    uint8_t code;
    uint8_t mode;
};
constexpr WebCmd kWebCmds[] = {
    {"calibrate", wire::kCmdStartCalibration, 0U},
    {"passive", wire::kCmdSetMode, wire::kModePassive},
    {"active", wire::kCmdSetMode, wire::kModeActive},
    {"pause", wire::kCmdPause, 0U},
    {"resume", wire::kCmdResume, 0U},
    {"stop", wire::kCmdStop, 0U},
    {"clear_fault", wire::kCmdClearFault, 0U},
    {"maint_on", wire::kCmdEnterMaintenance, 0U},
    {"maint_off", wire::kCmdExitMaintenance, 0U},
};
uint16_t g_web_seq = 0U;   // async_tcp task only

void onCmd(AsyncWebServerRequest* r) {
    if (!r->hasParam("c", true)) {
        r->send(400, "text/plain", "missing c");
        return;
    }
    const String name = r->getParam("c", true)->value();
    for (const WebCmd& w : kWebCmds) {
        if (name != w.name) { continue; }
        Command c{};
        g_web_seq = static_cast<uint16_t>(g_web_seq + 1U);
        if (g_web_seq == 0U) { g_web_seq = 1U; }
        c.cmd_id = kWebCmdIdBase | g_web_seq;
        c.cmd = w.code;
        c.mode = w.mode;
        if (!ipc::postCommand(c)) {
            r->send(503, "text/plain", "command queue full");
            return;
        }
        LOGI(TAG, "web command %s (id %lu)", w.name, static_cast<unsigned long>(c.cmd_id));
        char json[32];
        snprintf(json, sizeof(json), "{\"id\":%lu}", static_cast<unsigned long>(c.cmd_id));
        r->send(200, "application/json", json);
        return;
    }
    r->send(400, "text/plain", "unknown command");
}

// POST /api/jog  ch=1|2 v=-1..1 (fraction of ACT_VOLT_CAP, + = RPWM). Hold-to-move:
// the page repeats it every ~100 ms; the board stops ACT_JOG_DEADMAN_MS after the
// last one. Only acts in IDLE, READY, FAULT and MAINTENANCE (control task decides).
void onJog(AsyncWebServerRequest* r) {
    if (!r->hasParam("ch", true) || !r->hasParam("v", true)) {
        r->send(400, "text/plain", "need ch and v");
        return;
    }
    const long ch = r->getParam("ch", true)->value().toInt();
    if ((ch != 1) && (ch != 2)) {
        r->send(400, "text/plain", "ch must be 1 or 2");
        return;
    }
    ipc::setJog(static_cast<uint8_t>(ch - 1), r->getParam("v", true)->value().toFloat());
    r->send(200, "text/plain", "ok");
}

// POST /api/zero: take the current actuator positions as the centre (counts = 0).
void onZero(AsyncWebServerRequest* r) {
    ipc::requestZeroActuators();
    r->send(200, "text/plain", "ok");
}
#endif

#if PIVOT_SIM
// POST /api/sim  any of person=0|1 mass=kg x=mm y=mm sway=0|1 estop=0|1.
// Missing fields keep their value. Answers the resulting parameters.
void onSim(AsyncWebServerRequest* r) {
    sim::Params p = sim::params();
    auto num = [r](const char* k, float* v) {
        if (r->hasParam(k, true)) { *v = r->getParam(k, true)->value().toFloat(); }
    };
    auto flag = [r](const char* k, bool* v) {
        if (r->hasParam(k, true)) { *v = r->getParam(k, true)->value() == "1"; }
    };
    flag("person", &p.person);
    num("mass", &p.mass_kg);
    num("x", &p.lean_x_mm);
    num("y", &p.lean_y_mm);
    flag("sway", &p.sway);
    flag("estop", &p.estop);
    num("rate", &p.act_rate_dps);
    if (r->hasParam("feet", true)) { p.feet = static_cast<uint8_t>(r->getParam("feet", true)->value().toInt()); }
    sim::setParams(p);
    p = sim::params();
    char json[160];
    snprintf(json, sizeof(json),
             "{\"person\":%d,\"mass\":%.1f,\"x\":%.0f,\"y\":%.0f,\"sway\":%d,\"estop\":%d,\"rate\":%.1f,\"feet\":%u}",
             p.person ? 1 : 0, p.mass_kg, p.lean_x_mm, p.lean_y_mm, p.sway ? 1 : 0, p.estop ? 1 : 0, p.act_rate_dps,
             static_cast<unsigned>(p.feet));
    r->send(200, "application/json", json);
}
#endif
}  // namespace

void onCmdResult(uint32_t cmd_id, bool ok, uint8_t reason) {
    g_res_id = cmd_id;
    g_res_ok = ok;
    g_res_reason = reason;
}

void begin() {
    if (g_server != nullptr) { return; }
    if (!LittleFS.begin(false)) {
        LOGW(TAG, "LittleFS mount failed: run `pio run -e debug -t uploadfs`");
    }
    // Created once at boot (setup phase), never freed.
    g_server = new AsyncWebServer(80);
    g_ws = new AsyncWebSocket("/ws");
    g_server->addHandler(g_ws);
#if PIVOT_WEB_CONTROL
    g_server->on("/api/cmd", HTTP_POST, onCmd);
    g_server->on("/api/jog", HTTP_POST, onJog);
    g_server->on("/api/zero", HTTP_POST, onZero);
#endif
#if PIVOT_SIM
    g_server->on("/api/sim", HTTP_POST, onSim);
    // Step-on-the-scales page (web_src/sim.html, gzipped in LittleFS).
    g_server->on("/sim", HTTP_GET, [](AsyncWebServerRequest* r) { r->send(LittleFS, "/sim.html", "text/html"); });
#endif
    ota_page::registerRoutes(*g_server);   // before the static catch-all; no-op unless PIVOT_WEB_OTA
    g_server->serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
    g_server->onNotFound([](AsyncWebServerRequest* r) { r->send(404, "text/plain", "not found"); });
    g_server->begin();
    LOGI(TAG, "debug server on :80");
}

bool running() { return g_server != nullptr; }

void tick(uint32_t now_ms, const NetStatus& st) {
    ota_page::tick(now_ms);
    if (g_ws == nullptr) { return; }
    const uint32_t hz = st.streaming ? WEB_PUSH_HZ_STREAMING : WEB_PUSH_HZ_IDLE;
    if ((now_ms - g_last_push_ms) < (1000U / hz)) { return; }
    g_last_push_ms = now_ms;
    g_ws->cleanupClients();
    if (g_ws->count() == 0U) { return; }

    const ipc::DebugSnapshot s = ipc::readSnapshot();
    const int n = snprintf(
        g_json, sizeof(g_json),
        "{\"seq\":%lu,\"lc\":[%.3f,%.3f,%.3f,%.3f],\"raw\":[%ld,%ld,%ld,%ld],"
        "\"roll\":%.2f,\"pitch\":%.2f,\"cop\":{\"x\":%.1f,\"y\":%.1f,\"v\":%d},"
        "\"off\":[%.2f,%.2f,%.2f,%.2f],\"u\":[%.3f,%.3f],\"sp\":[%.2f,%.2f],"
        "\"op\":\"%s\",\"conn\":\"%s\",\"rssi\":%d,\"ring\":[%lu,%lu],\"ack\":%lld,"
        "\"pps\":%lu,\"ble\":%d,\"stream\":%d,\"flags\":%u,\"fault\":%u,"
        "\"loop\":{\"last\":%lu,\"max\":%lu,\"over\":%lu,\"drops\":%lu},"
        "\"ctl\":%d,\"ota\":%d,\"cmd\":[%lu,%d,%u],",
        static_cast<unsigned long>(s.sample.seq), s.sample.lc[0], s.sample.lc[1], s.sample.lc[2], s.sample.lc[3],
        static_cast<long>(s.raw[0]), static_cast<long>(s.raw[1]), static_cast<long>(s.raw[2]), static_cast<long>(s.raw[3]),
        s.sample.roll / 100.0, s.sample.pitch / 100.0, s.cop_x_mm, s.cop_y_mm, s.cop_valid ? 1 : 0,
        s.offsets_pct[0], s.offsets_pct[1], s.offsets_pct[2], s.offsets_pct[3], s.u_roll, s.u_pitch,
        s.sp_roll_deg, s.sp_pitch_deg, st.op_state, st.conn_state, st.rssi,
        static_cast<unsigned long>(st.ring_fill), static_cast<unsigned long>(st.ring_cap),
        static_cast<long long>(st.last_ack), static_cast<unsigned long>(st.udp_pps), st.ble_active ? 1 : 0,
        st.streaming ? 1 : 0, s.sample.flags, s.fault, static_cast<unsigned long>(s.loop_us_last),
        static_cast<unsigned long>(s.loop_us_max), static_cast<unsigned long>(s.overruns),
        static_cast<unsigned long>(s.sample_drops), PIVOT_WEB_CONTROL, PIVOT_WEB_OTA,
        static_cast<unsigned long>(g_res_id), g_res_ok ? 1 : 0, static_cast<unsigned>(g_res_reason));
    if ((n <= 0) || (static_cast<size_t>(n) >= sizeof(g_json))) { return; }
    size_t len = static_cast<size_t>(n);

    // AHRS + ADRC (roll / pitch pairs, degrees).
    const int m = snprintf(
        g_json + len, sizeof(g_json) - len,
        "\"ahrs\":{\"e\":[%.2f,%.2f,%.2f],\"w\":[%.2f,%.2f,%.2f]},"
        "\"adrc\":{\"en\":%d,\"r\":[%.3f,%.3f],\"y\":[%.3f,%.3f],\"x1\":[%.3f,%.3f],"
        "\"x2\":[%.2f,%.2f],\"u\":[%.3f,%.3f]},"
        "\"dist\":{\"st\":%u,\"bw\":%.1f,\"max\":%.1f},",
        s.ahrs_euler_deg[0], s.ahrs_euler_deg[1], s.ahrs_euler_deg[2], s.ahrs_rate_dps[0], s.ahrs_rate_dps[1],
        s.ahrs_rate_dps[2], s.bal_enabled ? 1 : 0, s.sp_roll_deg, s.sp_pitch_deg, s.bal_meas_deg[0], s.bal_meas_deg[1],
        s.bal_est_deg[0], s.bal_est_deg[1], s.bal_dist_dps[0], s.bal_dist_dps[1], s.u_roll, s.u_pitch,
        static_cast<unsigned>(s.dist_state), s.body_kg, s.dist_max_pct);
    if ((m <= 0) || ((len + static_cast<size_t>(m)) >= sizeof(g_json))) { return; }
    len += static_cast<size_t>(m);

    // Actuators by physical channel + the compiled-in mapping, IMU as fed to the AHRS.
    char mr[64] = "null";
    if (s.imu_mag_raw_ok) {
        snprintf(mr, sizeof(mr), "[%.2f,%.2f,%.2f]", s.imu_mag_raw[0], s.imu_mag_raw[1], s.imu_mag_raw[2]);
    }
    const int q = snprintf(
        g_json + len, sizeof(g_json) - len,
        "\"act\":{\"c\":[%ld,%ld],\"v\":[%.2f,%.2f],\"h\":%d,\"hm\":%d,\"f\":%u,\"jog\":%d,"
        "\"cfg\":{\"rc\":%u,\"rd\":%d,\"pd\":%d,\"es\":[%d,%d],\"cpd\":[%.1f,%.1f],\"cap\":%.1f,"
        "\"lim\":%ld,\"mmpc\":%.5f,\"real\":%d}},"
        "\"imu\":{\"a\":[%.3f,%.3f,%.3f],\"g\":[%.4f,%.4f,%.4f],\"m\":[%.2f,%.2f,%.2f],\"mr\":%s,"
        "\"um\":%d,\"mount\":[%d,%d,%d]},",
        static_cast<long>(s.act_counts[0]), static_cast<long>(s.act_counts[1]), s.act_volts[0], s.act_volts[1],
        s.act_homed ? 1 : 0, s.act_homing ? 1 : 0, static_cast<unsigned>(s.act_fault), s.jog_active ? 1 : 0,
        static_cast<unsigned>(ACT_ROLL_CHANNEL), ACT_ROLL_DIR, ACT_PITCH_DIR, ACT_ENC_SIGN[0], ACT_ENC_SIGN[1],
        ACT_ROLL_COUNTS_PER_DEG, ACT_PITCH_COUNTS_PER_DEG, ACT_VOLT_CAP, static_cast<long>(ACT_SOFT_LIMIT_COUNTS),
        ACT_MM_PER_COUNT, PIVOT_SIM ? 0 : 1, s.imu_accel[0], s.imu_accel[1], s.imu_accel[2], s.imu_gyro[0],
        s.imu_gyro[1], s.imu_gyro[2], s.imu_mag[0], s.imu_mag[1], s.imu_mag[2], mr, IMU_USE_MAG,
        IMU_BODY_FROM_CHIP[0], IMU_BODY_FROM_CHIP[1], IMU_BODY_FROM_CHIP[2]);
    if ((q <= 0) || ((len + static_cast<size_t>(q)) >= sizeof(g_json))) { return; }
    len += static_cast<size_t>(q);

#if PIVOT_SIM
    const sim::Truth t = sim::truth();
    const sim::Params p = sim::params();
    const int k = snprintf(
        g_json + len, sizeof(g_json) - len,
        "\"sim\":{\"tilt\":[%.3f,%.3f],\"rate\":[%.2f,%.2f],\"act\":[%.3f,%.3f],\"cop\":[%.1f,%.1f],"
        "\"person\":%d,\"mass\":%.1f,\"lean\":[%.0f,%.0f],\"sway\":%d,\"estop\":%d,\"aspd\":%.1f,"
        "\"feet\":%u,\"loads\":[%.2f,%.2f,%.2f,%.2f]}}",
        t.roll_deg, t.pitch_deg, t.roll_rate_dps, t.pitch_rate_dps, t.act_cmd[0], t.act_cmd[1], t.cop_x_mm,
        t.cop_y_mm, p.person ? 1 : 0, p.mass_kg, p.lean_x_mm, p.lean_y_mm, p.sway ? 1 : 0, p.estop ? 1 : 0,
        p.act_rate_dps, static_cast<unsigned>(p.feet), t.loads_kg[0], t.loads_kg[1], t.loads_kg[2], t.loads_kg[3]);
#else
    const int k = snprintf(g_json + len, sizeof(g_json) - len, "\"sim\":null}");
#endif
    if ((k <= 0) || ((len + static_cast<size_t>(k)) >= sizeof(g_json))) { return; }
    len += static_cast<size_t>(k);
    g_ws->textAll(g_json, len);
}

}  // namespace debug_server
