// Plumbing between the control core (core 1, src/bench/bench_io.cpp) and the
// network task (core 0, src/net/net_task.cpp). Queues are statically allocated.
//   core 1 -> core 0 : samples (28 B, 100 Hz), events (EVENT payloads)
//   core 0 -> core 1 : server commands (CALIBRATE, CLEAR_FAULT)
// The control core never blocks on these: full queue -> drop + flag.
// In the bench build (no network task) nothing is initialised and the posts are no-ops.
#pragma once

#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "app/events.h"
#include "protocol/wire_format.h"

namespace ipc {

// Command + event queues (static). The sample queue (SAMPLE_QUEUE_DEPTH x 28 B, ~11 KB
// heap) comes later, from allocSampleQueue(): BLE provisioning needs that heap at boot.
void init();
void allocSampleQueue();   // net task, once BLE has released its memory
bool ready();

QueueHandle_t sampleQueue();
QueueHandle_t commandQueue();
QueueHandle_t eventQueue();

// Non-blocking post from core 1. Returns false if the queue was full (or no queues).
bool postSample(const wire::Sample& s);
bool postEvent(const EventRecord& e);
// From core 0.
bool postCommand(const Command& c);

// Session settings from the server's STATE (core 0 writes, core 1 reads).
extern std::atomic<bool> g_stream_on;
extern std::atomic<uint8_t> g_mode;         // wire::Mode
extern std::atomic<uint8_t> g_difficulty;   // 0 none, 1..5

// Board state (core 1 writes, core 0 reads).
extern std::atomic<uint8_t> g_op_state;     // OpState
extern std::atomic<uint16_t> g_fault;       // FaultCode latched (0 = none)
extern std::atomic<uint32_t> g_last_seq;    // seq of the newest sample produced
extern std::atomic<uint8_t> g_conn_state;   // ConnState (core 0)

// Network status for the web page (core 0 writes, web task reads).
struct NetStatus {
    bool present;           // release build: a network task exists
    bool secure;            // TLS + AES-GCM LIVE (else plain TCP + HMAC LIVE)
    bool has_creds;
    bool wifi_up;
    bool registered;
    bool stream_on;
    bool key_set;           // secure: STATE carried a live key
    bool clock_synced;      // epoch from the first PING
    bool time_valid;        // SNTP wall clock (needed for TLS certificate dates)
    uint8_t mode;
    uint8_t difficulty;
    uint16_t batch_ms;
    int8_t rssi;
    char host[48];
    char last_err[64];
    uint32_t reconnects;
    uint32_t unacked;
    uint32_t ring_cap;
    int64_t last_ack;
    uint32_t udp_pps;
    uint32_t batches;
    uint32_t cmds;
    uint32_t status_replies;
    uint32_t pings;
    uint32_t free_heap;
};
void writeNetStatus(const NetStatus& s);
NetStatus readNetStatus();

}  // namespace ipc
