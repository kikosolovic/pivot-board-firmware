// Bench web server: one page (web_src/bench.html -> LittleFS /bench.html.gz) and
//   GET  /api/b?s=<seq>          status + graph samples newer than seq
//   POST /api/jog   t=0..4 v=-1..1 [g=deg/mm]   hold-to-move (repeat < ACT_JOG_DEADMAN_MS); t=4 follow load
//   POST /api/cmd   c=<name> [cell=0..3] [kg=..]
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <stdlib.h>
#include <string.h>

#include "bench/bench.h"
#include "build_config.h"
#include "util/log.h"

namespace bench_web {
namespace {

constexpr const char* TAG = "bench_web";
constexpr size_t kJsonCap = 12288U;
AsyncWebServer* g_server = nullptr;
char* g_json = nullptr;   // async_tcp task only

struct NamedCmd {
    const char* name;
    bench_io::Cmd cmd;
};
constexpr NamedCmd kCmds[] = {
    {"stop", bench_io::kCmdStop},           {"home", bench_io::kCmdHome},
    {"zero", bench_io::kCmdZero},           {"clear", bench_io::kCmdClearFault},
    {"tare", bench_io::kCmdTare},           {"scale_cell", bench_io::kCmdScaleCell},
    {"scale_total", bench_io::kCmdScaleTotal}, {"level", bench_io::kCmdLevel},
    {"save", bench_io::kCmdSave},           {"scan", bench_io::kCmdScanI2c},
    {"reinit", bench_io::kCmdReinit},       {"stall", bench_io::kCmdStallCheck},
};

const char kNoPage[] =
    "<!doctype html><meta charset=utf-8><title>PIVOT bench</title>"
    "<h2>PIVOT bench firmware is running</h2><p>The page is not on the board yet: run "
    "<code>python tools/gzip_web.py</code> then <code>pio run -e bench -t uploadfs</code>.</p>"
    "<p>Raw data: <a href=/api/b>/api/b</a></p>";

void onData(AsyncWebServerRequest* r) {
    uint32_t since = 0U;
    if (r->hasParam("s")) { since = static_cast<uint32_t>(strtoul(r->getParam("s")->value().c_str(), nullptr, 10)); }
    const size_t n = bench_io::json(g_json, kJsonCap, since);
    if (n == 0U) {
        r->send(500, "text/plain", "status too large");
        return;
    }
    AsyncWebServerResponse* res = r->beginResponse(200, "application/json", String(g_json));
    res->addHeader("Cache-Control", "no-store");
    r->send(res);
}

void onJog(AsyncWebServerRequest* r) {
    // g alone: only set the follow-load gain (does not touch a running jog / follow).
    if (r->hasParam("g", true)) { bench_io::setFollowGain(r->getParam("g", true)->value().toFloat()); }
    if (r->hasParam("g", true) && !r->hasParam("t", true)) {
        r->send(200, "text/plain", "ok");
        return;
    }
    if (!r->hasParam("t", true) || !r->hasParam("v", true)) {
        r->send(400, "text/plain", "need t and v");
        return;
    }
    const long t = r->getParam("t", true)->value().toInt();
    if ((t < 0) || (t > 4)) {
        r->send(400, "text/plain", "t must be 0..4");
        return;
    }
    const uint32_t press =
        r->hasParam("p", true) ? static_cast<uint32_t>(strtoul(r->getParam("p", true)->value().c_str(), nullptr, 10)) : 0U;
    bench_io::jog(static_cast<bench_io::JogTarget>(t), r->getParam("v", true)->value().toFloat(), press);
    r->send(200, "text/plain", "ok");
}

void onCmd(AsyncWebServerRequest* r) {
    if (!r->hasParam("c", true)) {
        r->send(400, "text/plain", "missing c");
        return;
    }
    const String name = r->getParam("c", true)->value();
    const int cell = r->hasParam("cell", true) ? static_cast<int>(r->getParam("cell", true)->value().toInt()) : 0;
    const float kg = r->hasParam("kg", true) ? r->getParam("kg", true)->value().toFloat() : 0.0F;
    for (const NamedCmd& c : kCmds) {
        if (name == c.name) {
            const bool ok = bench_io::command(c.cmd, cell, kg);
            r->send(ok ? 200 : 503, "text/plain", ok ? "ok" : "busy");
            return;
        }
    }
    r->send(400, "text/plain", "unknown command");
}

}  // namespace

void begin() {
    if (g_server != nullptr) { return; }
    const bool fs = LittleFS.begin(false);
    if (!fs) { LOGW(TAG, "LittleFS mount failed: run `pio run -e bench -t uploadfs`"); }
    g_json = static_cast<char*>(malloc(kJsonCap));
    g_server = new AsyncWebServer(80);
    g_server->on("/", HTTP_GET, [](AsyncWebServerRequest* r) {
        if (LittleFS.exists("/bench.html.gz") || LittleFS.exists("/bench.html")) {
            r->send(LittleFS, "/bench.html", "text/html");
        } else {
            r->send(200, "text/html", kNoPage);
        }
    });
    g_server->on("/api/b", HTTP_GET, onData);
    g_server->on("/api/jog", HTTP_POST, onJog);
    g_server->on("/api/cmd", HTTP_POST, onCmd);
    // Everything else lands on the one page.
    g_server->onNotFound([](AsyncWebServerRequest* r) { r->redirect("/"); });
    g_server->begin();
    LOGI(TAG, "bench page on :80 (page %s)", fs ? "from LittleFS" : "MISSING");
}

}  // namespace bench_web
