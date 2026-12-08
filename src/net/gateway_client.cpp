#include "net/gateway_client.h"

#include <Arduino.h>
#include <string.h>

#include "app/event_builder.h"
#include "app/ipc.h"
#include "net/clock_sync.h"
#include "net/wifi_mgr.h"
#include "storage/config_store.h"
#include "telemetry/packet_codec.h"
#include "util/log.h"
#include "version.h"

namespace {
constexpr const char* TAG = "gw";
constexpr uint32_t kConnectTimeoutMs = 3000U;
}  // namespace

GatewayClient::GatewayClient(ITransport& t, SampleRing& ring, EventBuffer& events, CommandHandler& cmds)
    : t_(t), ring_(ring), events_(events), cmds_(cmds), parser_(rx_buf_, sizeof(rx_buf_)) {}

void GatewayClient::disconnect(const char* why) {
    if (state_ != State::kDisconnected) {
        LOGW(TAG, "disconnect: %s (retry in %u ms)", why, static_cast<unsigned>(backoff_ms_));
    }
    t_.close();
    state_ = State::kDisconnected;
    parser_.reset();
    events_.onDisconnect();
    retry_at_ms_ = millis() + backoff_ms_;
    backoff_ms_ = (backoff_ms_ * 2U > RECONNECT_BACKOFF_MAX_MS) ? RECONNECT_BACKOFF_MAX_MS : (backoff_ms_ * 2U);
}

bool GatewayClient::sendFrame(uint8_t type, const uint8_t* payload, size_t len) {
    uint8_t hdr[wire::kFrameHeaderLen];
    codec::frameHeader(hdr, type, len);
    if (!t_.writeAll(hdr, sizeof(hdr))) { return false; }
    if ((len > 0U) && !t_.writeAll(payload, len)) { return false; }
    return true;
}

bool GatewayClient::connect(uint32_t now_ms) {
    const PivotConfig cfg = config_store::get();
    if (!cfg.hasServerCredentials()) { return false; }
    LOGI(TAG, "connecting to %s:%u", cfg.server_host, cfg.tcp_port);
    if (!t_.connect(cfg.server_host, cfg.tcp_port, kConnectTimeoutMs)) {
        disconnect("connect failed");
        return false;
    }
    ++reconnects_;
    parser_.reset();
    state_ = State::kAwaitNonce;
    state_since_ms_ = now_ms;
    last_rx_ms_ = now_ms;
    return true;
}

void GatewayClient::tick(uint32_t now_ms, bool wifi_up) {
    if (!wifi_up) {
        if (state_ != State::kDisconnected) { disconnect("wifi down"); }
        return;
    }
    if (state_ == State::kDisconnected) {
        if (static_cast<int32_t>(now_ms - retry_at_ms_) >= 0) { (void)connect(now_ms); }
        return;
    }
    if (!t_.connected()) {
        disconnect("closed by peer");
        return;
    }

    readFrames(now_ms);
    if (state_ == State::kDisconnected) { return; }

    if ((state_ != State::kRegistered) && ((now_ms - state_since_ms_) > GATEWAY_HELLO_TIMEOUT_MS)) {
        disconnect("handshake timeout");
        return;
    }
    if ((now_ms - last_rx_ms_) > GATEWAY_IDLE_TIMEOUT_MS) {
        disconnect("idle timeout");
        return;
    }
    if (state_ == State::kRegistered) {
        flushEvents();
        if (stream_on_ && ((now_ms - last_batch_ms_) >= batch_interval_ms_)) {
            last_batch_ms_ = now_ms;
            sendBatches(now_ms);
        }
    }
}

void GatewayClient::readFrames(uint32_t now_ms) {
    uint8_t chunk[256];
    for (;;) {
        const size_t n = t_.readSome(chunk, sizeof(chunk));
        if (n == 0U) { return; }
        const uint64_t mono_rx = clock_sync::monoUs();  // t2 as early as possible
        last_rx_ms_ = now_ms;
        size_t off = 0U;
        while (off < n) {
            FrameParser::Result r = FrameParser::Result::kNeedMore;
            off += parser_.feed(&chunk[off], n - off, &r);
            if (r == FrameParser::Result::kFrame) {
                handleFrame(now_ms, mono_rx);
                parser_.reset();
                if (state_ == State::kDisconnected) { return; }
            } else if (r == FrameParser::Result::kError) {
                disconnect("bad frame");
                return;
            } else {
                // need more
            }
        }
    }
}

void GatewayClient::handleFrame(uint32_t now_ms, uint64_t mono_rx_us) {
    const uint8_t type = parser_.type();
    const uint8_t* p = parser_.payload();
    const size_t len = parser_.payloadLen();

    switch (type) {
        case wire::kFrameNonce: {
            if ((state_ != State::kAwaitNonce) || (len != wire::kNonceLen)) { disconnect("unexpected NONCE"); return; }
            const PivotConfig cfg = config_store::get();
            wire::HelloFields f{};
            f.device_id = cfg.device_id;
            f.boot_id = boot_id_;
            f.fw = FW_VERSION;
            f.flags = wifi_mgr::powerSaveOn() ? wire::kHelloFlagWifiPowerSave : 0U;
            uint8_t frame[codec::kHelloFrameLen];
            (void)codec::buildHello(frame, p, f, reinterpret_cast<const uint8_t*>(cfg.device_token),
                                    strlen(cfg.device_token));
            if (!t_.writeAll(frame, sizeof(frame))) { disconnect("HELLO write"); return; }
            state_ = State::kAwaitState;
            state_since_ms_ = now_ms;
            break;
        }
        case wire::kFrameState: {
            if (len != sizeof(wire::StatePayload)) { disconnect("bad STATE"); return; }
            stream_on_ = (p[0] != 0U);
            batch_interval_ms_ = codec::getU16(&p[1]);
            if (batch_interval_ms_ == 0U) { batch_interval_ms_ = DEFAULT_BATCH_INTERVAL_MS; }
            const uint16_t rate = codec::getU16(&p[3]);
            if ((rate != 0U) && (rate != SAMPLE_RATE_HZ)) {
                LOGW(TAG, "server sample_rate_hz=%u, board runs fixed %u Hz", rate, static_cast<unsigned>(SAMPLE_RATE_HZ));
            }
            ipc::g_streaming.store(stream_on_);
            if (state_ != State::kRegistered) {
                state_ = State::kRegistered;
                ever_registered_ = true;
                backoff_ms_ = RECONNECT_BACKOFF_MIN_MS;
                last_sent_ = last_acked_;          // resend everything not yet ACKed
                last_batch_ms_ = now_ms - batch_interval_ms_;  // first batch right away
                LOGI(TAG, "registered (stream_on=%u batch=%u ms)", stream_on_, batch_interval_ms_);
            }
            break;
        }
        case wire::kFrameAck: {
            if (len != sizeof(wire::AckPayload)) { return; }
            const uint32_t boot = codec::getU32(p);
            const uint32_t seq = codec::getU32(&p[4]);
            if ((boot == boot_id_) && (static_cast<int64_t>(seq) > last_acked_)) {
                last_acked_ = seq;
                ring_.ack(seq);
                events_.onAck(seq);
            }
            break;
        }
        case wire::kFramePing: {
            if (len != 8U) { return; }
            const uint64_t t1 = codec::getU64(p);
            clock_sync::onPing(t1, mono_rx_us);
            const uint64_t t2 = clock_sync::nowUs() - (clock_sync::monoUs() - mono_rx_us);
            uint8_t frame[codec::kPongFrameLen];
            const uint64_t t3 = clock_sync::nowUs();  // as late as possible
            (void)codec::buildPong(frame, t1, t2, t3);
            if (!t_.writeAll(frame, sizeof(frame))) { disconnect("PONG write"); return; }
            break;
        }
        case wire::kFrameCmd: {
            if (state_ != State::kRegistered) { return; }
            Command c{};
            bool ok = false;
            uint8_t reason = 0U;
            const CmdParse r = cmds_.onFrame(p, len, &c, &ok, &reason);
            if (r == CmdParse::kNew) {
                if (!ipc::postCommand(c)) {
                    cmds_.recordResult(c.cmd_id, false, wire::kReasonBusy);
                    (void)events_.push(evt::cmdResult(clock_sync::nowUs(), ipc::g_last_seq.load(), c.cmd_id, false, wire::kReasonBusy));
                }
            } else if ((r == CmdParse::kDuplicateDone) || (r == CmdParse::kBadArgs)) {
                (void)events_.push(evt::cmdResult(clock_sync::nowUs(), ipc::g_last_seq.load(), codec::getU32(p), ok, reason));
            } else {
                // duplicate pending or malformed: ignore
            }
            break;
        }
        default:
            LOGD(TAG, "ignoring frame type %u", type);
            break;
    }
}

void GatewayClient::sendBatches(uint32_t) {
    const PivotConfig cfg = config_store::get();
    const uint8_t* key = reinterpret_cast<const uint8_t*>(cfg.device_token);
    const size_t key_len = strlen(cfg.device_token);
    for (;;) {
        SampleRing::Span spans[SampleRing::kMaxSpans];
        size_t n_spans = 0U;
        uint32_t last = 0U;
        const size_t n = ring_.peekAfter(last_sent_, MAX_BATCH_SAMPLES, spans, &n_spans, &last);
        if (n == 0U) { return; }

        uint8_t fh[wire::kFrameHeaderLen];
        codec::frameHeader(fh, wire::kFrameBatch, wire::messageSize(n));
        uint8_t hdr[sizeof(wire::Header)];
        codec::MessageEncoder enc;
        enc.begin(key, key_len, wire::kMsgBatch, cfg.device_id, boot_id_, static_cast<uint16_t>(n), hdr);
        bool ok = t_.writeAll(fh, sizeof(fh)) && t_.writeAll(hdr, sizeof(hdr));
        for (size_t i = 0U; ok && (i < n_spans); ++i) {
            const size_t bytes = spans[i].count * SampleRing::kSampleBytes;
            enc.addSamples(spans[i].data, bytes);
            ok = t_.writeAll(spans[i].data, bytes);
        }
        uint8_t tag[wire::kTagLen];
        enc.finish(tag);
        ok = ok && t_.writeAll(tag, sizeof(tag));
        if (!ok) { disconnect("BATCH write"); return; }
        last_sent_ = last;
        events_.onBatchSent(last);
        if (n < MAX_BATCH_SAMPLES) { return; }
    }
}

void GatewayClient::flushEvents() {
    size_t h = 0U;
    while (const EventRecord* e = events_.nextUnsent(&h)) {
        if (!sendFrame(wire::kFrameEvent, e->data, e->len)) { disconnect("EVENT write"); return; }
        events_.markSent(h);
    }
}
