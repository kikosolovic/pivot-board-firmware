#include "web/ota_page.h"

#include "build_config.h"

#if PIVOT_WEB_OTA

#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <stdio.h>
#include <string.h>

#include <atomic>

#include "app/events.h"
#include "app/ipc.h"
#include "net/ota.h"
#include "util/log.h"
#include "version.h"

namespace ota_page {
namespace {

constexpr const char* TAG = "webota";
constexpr uint32_t kRebootDelayMs = 1000U;   // lets the HTTP response reach the browser

// Upload state. Touched by the async_tcp task (upload, done, disconnect
// callbacks); the net task only reads g_reboot_at_ms.
AsyncWebServerRequest* g_owner = nullptr;   // request that holds the upload
bool g_claimed = false;                     // we hold ota::tryClaim()
bool g_failed = false;
size_t g_written = 0U;
char g_err[96] = "";
std::atomic<uint32_t> g_reboot_at_ms{0U};   // 0: no reboot scheduled

bool stateAllowsUpload() {
    const OpState s = static_cast<OpState>(ipc::g_op_state.load());
    return (s == OpState::kIdle) || (s == OpState::kMaintenance) || (s == OpState::kFault);
}

void fail(const char* why) {
    if (g_failed) { return; }
    g_failed = true;
    snprintf(g_err, sizeof(g_err), "%s", why);
    LOGW(TAG, "upload rejected: %s", why);
    if (Update.isRunning()) { Update.abort(); }
    if (g_claimed) {
        ota::release();
        g_claimed = false;
    }
}

void resetOwner() {
    g_owner = nullptr;
    g_failed = false;
    g_written = 0U;
    g_err[0] = '\0';
}

void onUpload(AsyncWebServerRequest* req, const String& filename, size_t index, uint8_t* data, size_t len,
              bool final) {
    if (index == 0U) {
        if (g_owner != nullptr) { return; }   // another upload holds it: done handler answers 409
        resetOwner();
        g_owner = req;
        req->onDisconnect([req]() {
            if (g_owner != req) { return; }
            if (!g_failed) { fail("connection lost"); }
            resetOwner();
        });
        LOGI(TAG, "upload start: %s", filename.c_str());
        if (!stateAllowsUpload()) {
            fail("board is busy: uploads need IDLE, MAINTENANCE or FAULT");
        } else if (!ota::tryClaim()) {
            fail("another OTA update is in progress");
        } else {
            g_claimed = true;
            if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) { fail(Update.errorString()); }
        }
    }
    if ((req != g_owner) || g_failed) { return; }

    if (!stateAllowsUpload()) {
        fail("board left IDLE during the upload");
        return;
    }
    if ((len > 0U) && (Update.write(data, len) != len)) {
        fail(Update.errorString());   // e.g. "Magic byte is wrong" for a non-firmware file
        return;
    }
    g_written += len;
    if (final) {
        if (!Update.end(true)) {
            fail(Update.errorString());
            return;
        }
        LOGI(TAG, "upload OK: %u bytes, rebooting", static_cast<unsigned>(g_written));
    }
}

void onUploadDone(AsyncWebServerRequest* req) {
    if (g_owner == nullptr) {
        req->send(400, "text/plain", "No firmware file in the request.");
        return;
    }
    if (req != g_owner) {
        req->send(409, "text/plain", "Another upload is in progress.");
        return;
    }
    if (g_failed || !Update.isFinished()) {
        if (!g_failed) { fail("upload incomplete"); }
        char msg[128];
        snprintf(msg, sizeof(msg), "Update failed: %s", g_err);
        req->send(409, "text/plain", msg);
        resetOwner();
        return;
    }
    char msg[96];
    snprintf(msg, sizeof(msg), "Written %u bytes. Rebooting into the new firmware.", static_cast<unsigned>(g_written));
    req->send(200, "text/plain", msg);
    resetOwner();   // keep the ota claim: nothing else may write before the reboot
    uint32_t at = millis() + kRebootDelayMs;
    if (at == 0U) { at = 1U; }
    g_reboot_at_ms.store(at);
}

void onInfo(AsyncWebServerRequest* req) {
    const esp_partition_t* run = esp_ota_get_running_partition();
    const esp_partition_t* next = esp_ota_get_next_update_partition(nullptr);
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    const bool pending = (run != nullptr) && (esp_ota_get_state_partition(run, &st) == ESP_OK) &&
                         (st == ESP_OTA_IMG_PENDING_VERIFY);
    char json[256];
    snprintf(json, sizeof(json),
             "{\"fw\":\"%s\",\"build\":%u,\"running\":\"%s\",\"next\":\"%s\",\"max\":%lu,"
             "\"pending\":%s,\"op\":\"%s\",\"allowed\":%s,\"busy\":%s}",
             FW_VERSION_STRING, static_cast<unsigned>(FW_VERSION), (run != nullptr) ? run->label : "?",
             (next != nullptr) ? next->label : "?", static_cast<unsigned long>((next != nullptr) ? next->size : 0U),
             pending ? "true" : "false", opStateName(static_cast<OpState>(ipc::g_op_state.load())),
             stateAllowsUpload() ? "true" : "false", ota::running() ? "true" : "false");
    AsyncWebServerResponse* r = req->beginResponse(200, "application/json", json);
    r->addHeader("Cache-Control", "no-store");
    req->send(r);
}

const char kPage[] = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>PIVOT firmware update</title>
<style>
:root{--bg:#f4f6f8;--card:#fff;--fg:#1b2026;--mu:#5b6672;--ln:#cdd4db;--ac:#2f6fd6;--ok:#187a5a;--bad:#c0392b}
@media(prefers-color-scheme:dark){:root{--bg:#12161b;--card:#1a2027;--fg:#e3e8ee;--mu:#97a3af;--ln:#343e49;--ac:#7aa8f5;--ok:#5cc9a3;--bad:#f07a6c;color-scheme:dark}}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif;padding:32px 16px}
main{max-width:520px;margin:0 auto;display:grid;gap:16px}
h1{font-size:22px;margin:0}
.card{background:var(--card);border:1px solid var(--ln);border-radius:10px;padding:18px;display:grid;gap:14px}
dl{display:grid;grid-template-columns:max-content 1fr;gap:4px 16px;margin:0;font-size:14px}
dt{color:var(--mu)}dd{margin:0;font-family:ui-monospace,Consolas,monospace}
input[type=file]{font:inherit;max-width:100%}
button{font:inherit;font-weight:600;padding:9px 18px;border-radius:7px;border:0;background:var(--ac);color:#fff;cursor:pointer}
button:disabled{opacity:.45;cursor:default}
button:focus-visible,input:focus-visible{outline:2px solid var(--ac);outline-offset:2px}
progress{width:100%;height:10px;accent-color:var(--ac)}
#msg{min-height:1.5em;font-size:14px}.ok{color:var(--ok)}.bad{color:var(--bad)}
.note{font-size:13px;color:var(--mu);margin:0}
a{color:var(--ac)}
</style></head><body><main>
<h1>PIVOT firmware update</h1>
<div class="card"><dl>
<dt>Firmware</dt><dd id="fw">…</dd>
<dt>Running slot</dt><dd id="run">…</dd>
<dt>Board state</dt><dd id="op">…</dd>
</dl></div>
<form class="card" id="f">
<label for="file">Firmware image (<code>.pio/build/web/firmware.bin</code>)</label>
<input type="file" id="file" accept=".bin,application/octet-stream" required>
<progress id="bar" max="100" value="0" hidden></progress>
<div id="msg"></div>
<div><button id="go" type="submit" disabled>Upload and reboot</button></div>
</form>
<p class="note">The image is written to the inactive slot and booted once. It becomes permanent when the board registers with the server; until then a reset rolls back to the previous firmware.</p>
<p class="note"><a href="/">Back to the debug page</a></p>
</main><script>
const $=id=>document.getElementById(id);let info=null,busy=false;
function say(t,c){$('msg').textContent=t;$('msg').className=c||''}
function canGo(){$('go').disabled=busy||!info||!info.allowed||info.busy||!$('file').files.length}
async function load(){
  try{const r=await fetch('/ota/info',{cache:'no-store'});info=await r.json();
    $('fw').textContent=info.fw+' (build '+info.build+')';
    $('run').textContent=info.running+(info.pending?' (not yet confirmed)':'')+', next: '+info.next;
    $('op').textContent=info.op+(info.allowed?'':' (uploads need IDLE, MAINTENANCE or FAULT)');
    if(info.busy&&!busy)say('Another OTA update is running.','bad');
  }catch(e){info=null}
  canGo();return info}
$('file').onchange=()=>{const f=$('file').files[0];
  if(f&&info&&f.size>info.max)say('File is '+f.size+' bytes; the slot holds '+info.max+'.','bad');else say('');canGo()};
$('f').onsubmit=e=>{e.preventDefault();const f=$('file').files[0];if(!f)return;
  busy=true;canGo();$('bar').hidden=false;$('bar').value=0;say('Uploading…');
  const x=new XMLHttpRequest(),fd=new FormData();fd.append('firmware',f,f.name);
  x.upload.onprogress=ev=>{if(ev.lengthComputable){$('bar').value=Math.round(ev.loaded*100/ev.total);
    if(ev.loaded===ev.total)say('Verifying and writing…')}};
  x.onload=()=>{if(x.status===200){say(x.responseText+' Waiting for the board…','ok');waitReboot()}
    else{busy=false;say(x.responseText||('Upload failed (HTTP '+x.status+').'),'bad');load()}};
  x.onerror=()=>{busy=false;say('Connection lost during the upload. Nothing was installed.','bad');load()};
  x.open('POST','/ota');x.send(fd)};
function waitReboot(){let n=0;const t=setInterval(async()=>{n++;
  await new Promise(r=>setTimeout(r,500));
  const i=await load();
  if(i&&n>2){clearInterval(t);busy=false;$('bar').hidden=true;
    say('Board is back: running '+i.fw+' from '+i.running+'.','ok');canGo()}
  else if(n>40){clearInterval(t);busy=false;say('Board has not come back after 60 s. Check the serial log.','bad')}},1500)}
load();setInterval(()=>{if(!busy)load()},5000);
</script></body></html>)HTML";

}  // namespace

void registerRoutes(AsyncWebServer& server) {
    server.on("/ota/info", HTTP_GET, onInfo);
    server.on("/ota", HTTP_GET, [](AsyncWebServerRequest* r) {
        r->send(200, "text/html", reinterpret_cast<const uint8_t*>(kPage), sizeof(kPage) - 1U);
    });
    server.on("/ota", HTTP_POST, onUploadDone, onUpload);
    LOGI(TAG, "firmware upload page at /ota");
}

void tick(uint32_t now_ms) {
    const uint32_t at = g_reboot_at_ms.load();
    if ((at != 0U) && (static_cast<int32_t>(now_ms - at) >= 0)) {
        LOGI(TAG, "rebooting after web upload");
        delay(50);
        ESP.restart();
    }
}

}  // namespace ota_page

#else  // !PIVOT_WEB_OTA

namespace ota_page {
void registerRoutes(AsyncWebServer&) {}
void tick(uint32_t) {}
}  // namespace ota_page

#endif
