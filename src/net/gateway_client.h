// Persistent TCP connection to the realtime gateway (spec 7.2):
//   NONCE -> HELLO -> STATE, then BATCH/ACK, PING/PONG, CMD/EVENT.
// Reconnects with exponential backoff (cap ~10 s) and resends everything after
// the last ACK for the current boot. Polled from net_task on core 0.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "app/command_handler.h"
#include "net/transport.h"
#include "protocol/frame_parser.h"
#include "telemetry/event_buffer.h"
#include "telemetry/ring_buffer.h"

class GatewayClient {
public:
    GatewayClient(ITransport& t, SampleRing& ring, EventBuffer& events, CommandHandler& cmds);

    void setBootId(uint32_t boot_id) { boot_id_ = boot_id; }
    // Call every net tick. wifi_up gates connecting.
    void tick(uint32_t now_ms, bool wifi_up);
    void disconnect(const char* why);

    bool registered() const { return state_ == State::kRegistered; }
    bool streamOn() const { return stream_on_; }
    uint16_t batchIntervalMs() const { return batch_interval_ms_; }
    int64_t lastAckedSeq() const { return last_acked_; }
    uint32_t reconnects() const { return reconnects_; }
    // Set once the first successful registration happened (OTA image validation).
    bool everRegistered() const { return ever_registered_; }

private:
    enum class State : uint8_t { kDisconnected, kAwaitNonce, kAwaitState, kRegistered };

    bool connect(uint32_t now_ms);
    void readFrames(uint32_t now_ms);
    void handleFrame(uint32_t now_ms, uint64_t mono_rx_us);
    void sendBatches(uint32_t now_ms);
    void flushEvents();
    bool sendFrame(uint8_t type, const uint8_t* payload, size_t len);

    ITransport& t_;
    SampleRing& ring_;
    EventBuffer& events_;
    CommandHandler& cmds_;
    uint8_t rx_buf_[GATEWAY_RX_BUFFER];
    FrameParser parser_;

    State state_ = State::kDisconnected;
    uint32_t boot_id_ = 0U;
    uint32_t retry_at_ms_ = 0U;
    uint32_t backoff_ms_ = RECONNECT_BACKOFF_MIN_MS;
    uint32_t last_rx_ms_ = 0U;
    uint32_t state_since_ms_ = 0U;
    uint32_t last_batch_ms_ = 0U;
    uint32_t reconnects_ = 0U;
    bool ever_registered_ = false;

    bool stream_on_ = false;
    uint16_t batch_interval_ms_ = DEFAULT_BATCH_INTERVAL_MS;
    int64_t last_acked_ = -1;
    int64_t last_sent_ = -1;
};
