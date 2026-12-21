// Binary wire format v2. Mirrors the networking simulator's wire_v2.py
// (Pivot_expert_in_teams, branch networking-simulator, pivot-board-sim/wire_v2.py)
// byte for byte.
//
// What changed from v1:
//   * A sample is 28 B and carries what the app needs, not raw cells: centre of
//     pressure (CoP) x/y, roll/pitch, and the disturbance vector x/y.
//   * STATE carries the per-connection settings: stream_on, batch interval, sample
//     rate, mode (passive/active), difficulty (1-5) and the 32-byte live key.
//   * Calibration is a CMD; the board answers CMD_RESULT, then CALIBRATION_RESULT.
//   * STATUS_REQ / STATUS (alive poll) are part of the protocol.
//   * Secure mode: TCP inside TLS, UDP LIVE encrypted with AES-256-GCM using the
//     live key. Bench (plain) mode: plain TCP, UDP LIVE signed with HMAC (as in v1).
//
// Everything is little-endian and packed. Units on the wire are integers:
// mm x 10 for positions, degrees x 100 for angles.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace wire {

constexpr uint8_t  kVersion  = 2U;
constexpr uint8_t  kMsgLive  = 1U;   // UDP
constexpr uint8_t  kMsgBatch = 2U;   // TCP BATCH payload
constexpr size_t   kTagLen   = 8U;   // bench LIVE and every BATCH: first 8 B of HMAC-SHA256(token, ...)
constexpr size_t   kGcmTagLen = 16U; // secure LIVE
constexpr size_t   kLiveKeyLen = 32U;
constexpr size_t   kNonceLen = 16U;
constexpr size_t   kHmacLen  = 32U;

#pragma pack(push, 1)
struct Header {            // 12 B, "<BBHII"
    uint8_t  version;
    uint8_t  msg_type;
    uint16_t count;
    uint32_t device_id;
    uint32_t boot_id;
};

struct Sample {            // 28 B, "<QIhhhhhhBBH"
    uint64_t t_us;         // board clock, µs since Unix epoch (set from the first PING)
    uint32_t seq;          // +1 per sample within a boot (100 Hz)
    int16_t  cop_x;        // 0.1 mm, CoP from the board centre, x = right, BEFORE disturbance
    int16_t  cop_y;        // 0.1 mm, y = front
    int16_t  roll;         // 0.01 deg, + = right side down
    int16_t  pitch;        // 0.01 deg, + = front down
    int16_t  dist_x;       // 0.1 mm, disturbance vector (0 when passive)
    int16_t  dist_y;       // 0.1 mm
    uint8_t  op_state;     // OpState
    uint8_t  difficulty;   // 1-5 (0 = none set)
    uint16_t flags;        // SampleFlag bits
};
#pragma pack(pop)

static_assert(sizeof(Header) == 12U, "header must be 12 B");
static_assert(sizeof(Sample) == 28U, "sample must be 28 B");
static_assert(offsetof(Sample, seq) == 8U, "seq offset");

// header | samples | HMAC tag (8 B): every BATCH, and LIVE in bench mode.
constexpr size_t messageSize(size_t count) { return sizeof(Header) + (count * sizeof(Sample)) + kTagLen; }
// header | counter u32 | AES-GCM(samples) | GCM tag (16 B): LIVE in secure mode.
constexpr size_t kLiveCounterLen = 4U;
constexpr size_t secureLiveSize(size_t count) {
    return sizeof(Header) + kLiveCounterLen + (count * sizeof(Sample)) + kGcmTagLen;
}

// Sample.flags
enum SampleFlag : uint16_t {
    kFlagSensorFault   = 1U << 0,
    kFlagCellSaturated = 1U << 1,
    kFlagClockUnsynced = 1U << 2,   // t_us has no epoch yet (no PING this boot)
    kFlagQueueDropped  = 1U << 3,   // an unacked sample was lost before this one
    kFlagDisturbance   = 1U << 4,   // disturbance offsets are non-zero
    kFlagCalibrating   = 1U << 5,
    kFlagPattern       = 1U << 6,   // a pre-programmed sequence (PATTERN) is active
};

// STATE.mode
enum Mode : uint8_t { kModePassive = 0U, kModeActive = 1U };

// ---------------------------------------------------------------- TCP frames
// Every frame: u32 length | u8 frame_type | payload, length = 1 + len(payload).
enum FrameType : uint8_t {
    kFrameNonce     = 1U,   // S->B 16 B
    kFrameHello     = 2U,   // B->S 11 B + 32 B HMAC
    kFrameState     = 3U,   // S->B StatePayload (39 B)
    kFrameBatch     = 4U,   // B->S MSG_BATCH message
    kFrameAck       = 5U,   // S->B boot_id u32, seq u32
    kFramePing      = 6U,   // S->B t1 u64
    kFramePong      = 7U,   // B->S t1, t2, t3 u64
    kFrameCmd       = 8U,   // S->B cmd_id u32, cmd u8, args
    kFrameEvent     = 9U,   // B->S t_us u64, seq_at u32, event u8, args
    kFrameStatusReq = 10U,  // S->B poll_id u32
    kFrameStatus    = 11U,  // B->S StatusPayload
};

constexpr size_t   kFrameHeaderLen = 5U;
constexpr size_t   kMaxRxServerFrame = 600U;      // the board drops anything bigger from the server
constexpr uint8_t  kHelloFlagWifiPowerSave = 1U << 0;
constexpr uint8_t  kHelloFlagBench = 1U << 1;    // plain TCP + HMAC LIVE (no TLS)

#pragma pack(push, 1)
struct HelloFields {   // "<IIHB"
    uint32_t device_id;
    uint32_t boot_id;
    uint16_t fw;
    uint8_t  flags;
};
struct StatePayload {  // "<BHHBB32s"
    uint8_t  stream_on;
    uint16_t batch_interval_ms;
    uint16_t sample_rate_hz;
    uint8_t  mode;
    uint8_t  difficulty;
    uint8_t  live_key[kLiveKeyLen];
};
struct AckPayload {    // "<II"
    uint32_t boot_id;
    uint32_t seq;
};
struct PongPayload {   // "<QQQ"
    uint64_t t1;
    uint64_t t2;
    uint64_t t3;
};
struct StatusPayload { // "<IBHIbBHIHH"
    uint32_t poll_id;
    uint8_t  op_state;
    uint16_t fault;
    uint32_t uptime_s;
    int8_t   rssi_dbm;
    uint8_t  stream_on;
    uint16_t unacked;
    uint32_t last_acked_seq;
    uint16_t free_heap_kb;
    uint16_t fw;
};
#pragma pack(pop)
static_assert(sizeof(HelloFields) == 11U, "hello fields");
static_assert(sizeof(StatePayload) == 39U, "state");
static_assert(sizeof(AckPayload) == 8U, "ack");
static_assert(sizeof(PongPayload) == 24U, "pong");
static_assert(sizeof(StatusPayload) == 23U, "status");

// ---------------------------------------------------------------- CMD
// payload: cmd_id u32 | cmd u8 | args...
enum CmdCode : uint8_t {
    kCmdCalibrate  = 2U,
    kCmdClearFault = 7U,
    kCmdPattern    = 9U,   // args: pattern u8 (0 off, 1..3 = motion_pattern::Type), speed u8 (% 5..100, 0 = default)
};
constexpr size_t kCmdHeadLen = 5U;
constexpr size_t kCmdMaxArgs = 4U;   // args kept per command (the rest is ignored)

// ---------------------------------------------------------------- EVENT
// payload: t_us u64 | seq_at u32 | event u8 | args...
enum EventCode : uint8_t {
    kEvtStateChanged      = 1U,  // from u8, to u8
    kEvtCmdResult         = 2U,  // cmd_id u32, ok u8, reason u8
    kEvtCalibrationResult = 3U,  // ok u8, reason u8, roll_offset i16, pitch_offset i16 (0.01 deg)
    kEvtFault             = 4U,  // code u16
    kEvtPattern           = 5U,  // pattern u8 (0 = off), speed u8 (%): sent on every start / stop / change
};

constexpr size_t kEventHeaderLen = 13U;  // t_us + seq_at + event

// CMD_RESULT / CALIBRATION_RESULT reason codes.
enum CmdReason : uint8_t {
    kReasonOk             = 0U,
    kReasonInvalidState   = 1U,
    kReasonBadArgs        = 2U,
    kReasonUnknownCmd     = 3U,
    kReasonBusy           = 4U,
    kReasonNotImplemented = 5U,
    kReasonFailed         = 6U,
};

// Difficulty -> max offset per load cell, as a fraction of body weight.
// Board-side choice (2026-12-14): up to 40 % at level 5 (was 5..25 %).
constexpr float kDifficultyMaxBw[6] = {0.0F, 0.08F, 0.16F, 0.24F, 0.32F, 0.40F};

}  // namespace wire
