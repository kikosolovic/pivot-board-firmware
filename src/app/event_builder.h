// Builds EVENT payloads: t_us u64 | seq_at u32 | event u8 | args...
#pragma once

#include <string.h>

#include "protocol/wire_format.h"
#include "telemetry/event_buffer.h"
#include "telemetry/packet_codec.h"

namespace evt {

inline EventRecord make(uint64_t t_us, uint32_t seq_at, uint8_t code, const uint8_t* args, size_t args_len) {
    EventRecord r{};
    if ((wire::kEventHeaderLen + args_len) > EVENT_MAX_PAYLOAD) { args_len = EVENT_MAX_PAYLOAD - wire::kEventHeaderLen; }
    codec::putU64(&r.data[0], t_us);
    codec::putU32(&r.data[8], seq_at);
    r.data[12] = code;
    if (args_len > 0U) { memcpy(&r.data[wire::kEventHeaderLen], args, args_len); }
    r.len = static_cast<uint8_t>(wire::kEventHeaderLen + args_len);
    return r;
}

inline EventRecord stateChanged(uint64_t t, uint32_t s, uint8_t from, uint8_t to) {
    const uint8_t a[2] = {from, to};
    return make(t, s, wire::kEvtStateChanged, a, sizeof(a));
}

inline EventRecord cmdResult(uint64_t t, uint32_t s, uint32_t cmd_id, bool ok, uint8_t reason) {
    uint8_t a[6];
    codec::putU32(a, cmd_id);
    a[4] = ok ? 1U : 0U;
    a[5] = reason;
    return make(t, s, wire::kEvtCmdResult, a, sizeof(a));
}

inline EventRecord fault(uint64_t t, uint32_t s, uint16_t code) {
    uint8_t a[2];
    codec::putU16(a, code);
    return make(t, s, wire::kEvtFault, a, sizeof(a));
}

inline EventRecord calibrationResult(uint64_t t, uint32_t s, bool ok, uint8_t reason, uint8_t flags) {
    const uint8_t a[3] = {static_cast<uint8_t>(ok ? 1U : 0U), reason, flags};
    return make(t, s, wire::kEvtCalibrationResult, a, sizeof(a));
}

inline EventRecord disturbanceStart(uint64_t t, uint32_t s, uint32_t id, const int16_t off_x100[4], uint16_t dur_ms) {
    uint8_t a[14];
    codec::putU32(a, id);
    for (uint32_t i = 0U; i < 4U; ++i) { codec::putU16(&a[4U + (2U * i)], static_cast<uint16_t>(off_x100[i])); }
    codec::putU16(&a[12], dur_ms);
    return make(t, s, wire::kEvtDisturbanceStart, a, sizeof(a));
}

inline EventRecord disturbanceEnd(uint64_t t, uint32_t s, uint32_t id) {
    uint8_t a[4];
    codec::putU32(a, id);
    return make(t, s, wire::kEvtDisturbanceEnd, a, sizeof(a));
}

inline EventRecord otaProgress(uint64_t t, uint32_t s, uint8_t pct) {
    return make(t, s, wire::kEvtOtaProgress, &pct, 1U);
}

inline EventRecord sessionSeed(uint64_t t, uint32_t s, uint32_t seed, float body_kg) {
    uint8_t a[8];
    codec::putU32(a, seed);
    uint32_t u = 0U;
    memcpy(&u, &body_kg, sizeof(u));
    codec::putU32(&a[4], u);
    return make(t, s, wire::kEvtSessionSeed, a, sizeof(a));
}

}  // namespace evt
