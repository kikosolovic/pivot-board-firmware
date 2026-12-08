// Binary wire format v1. Mirrors telemetry-example-expertinteams/protocol/telemetry.py
// byte for byte, plus the proposed CMD/EVENT frames (spec 7.6, still OPEN:
// agree the layout with the server owner before relying on it).
//
// Everything is little-endian and packed. The ESP32 is little-endian, so the
// packed structs are memcpy'd straight onto the wire.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace wire {

constexpr uint8_t  kVersion  = 1U;
constexpr uint8_t  kMsgLive  = 1U;   // UDP
constexpr uint8_t  kMsgBatch = 2U;   // TCP BATCH payload
constexpr size_t   kTagLen   = 8U;   // first 8 bytes of HMAC-SHA256
constexpr size_t   kNonceLen = 16U;
constexpr size_t   kHmacLen  = 32U;

#pragma pack(push, 1)
struct Header {            // 12 B, struct "<BBHII"
    uint8_t  version;
    uint8_t  msg_type;
    uint16_t count;
    uint32_t device_id;
    uint32_t boot_id;
};

struct Sample {            // 36 B, struct "<QI4f2hBBH"
    uint64_t t_us;         // µs since Unix epoch (board clock, set from first PING)
    uint32_t seq;          // +1 per sample, 0 at boot
    float    lc[4];        // FL, FR, BL, BR, kg
    int16_t  roll;         // 0.01 deg
    int16_t  pitch;        // 0.01 deg
    uint8_t  actuator;     // ActuatorCode
    uint8_t  mode;         // SampleMode
    uint16_t flags;        // SampleFlag bits
};
#pragma pack(pop)

static_assert(sizeof(Header) == 12U, "header must be 12 B");
static_assert(sizeof(Sample) == 36U, "sample must be 36 B");
static_assert(offsetof(Sample, seq) == 8U, "seq offset");

constexpr size_t kLivePacketSize1 = sizeof(Header) + sizeof(Sample) + kTagLen;  // 56 B
constexpr size_t messageSize(size_t count) { return sizeof(Header) + (count * sizeof(Sample)) + kTagLen; }

// Sample.flags
enum SampleFlag : uint16_t {
    kFlagSensorFault   = 1U << 0,
    kFlagCellSaturated = 1U << 1,
    kFlagClockUnsynced = 1U << 2,   // proposed (spec 7.4): t_us has no epoch yet
    kFlagQueueDropped  = 1U << 3,   // proposed: a sample before this one was dropped on core 1
    kFlagDisturbance   = 1U << 4,   // proposed: disruption offsets are non-zero
};

// Sample.mode. OPEN: code 2 still needs server agreement.
enum SampleMode : uint8_t {
    kModePassive     = 0U,
    kModeActive      = 1U,
    kModeCalibrating = 2U,
};

// Sample.actuator (proposal, extend with the server).
enum ActuatorCode : uint8_t {
    kActDisabled = 0U,   // outputs forced to zero
    kActHolding  = 1U,   // enabled, closed loop around setpoint
    kActMoving   = 2U,   // enabled and slewing
    kActFault    = 3U,
    kActStub     = 0xFFU // drivers not fitted (DEFERRED)
};

// ---------------------------------------------------------------- TCP frames
// Every frame: u32 length | u8 frame_type | payload, length = 1 + len(payload).
enum FrameType : uint8_t {
    kFrameNonce = 1U,   // S->B 16 B
    kFrameHello = 2U,   // B->S 11 B + 32 B HMAC
    kFrameState = 3U,   // S->B stream_on u8, batch_interval_ms u16, sample_rate_hz u16
    kFrameBatch = 4U,   // B->S MSG_BATCH message
    kFrameAck   = 5U,   // S->B boot_id u32, seq u32
    kFramePing  = 6U,   // S->B t1 u64
    kFramePong  = 7U,   // B->S t1, t2, t3 u64
    kFrameCmd   = 8U,   // S->B proposal
    kFrameEvent = 9U,   // B->S proposal
};

constexpr size_t   kFrameHeaderLen = 5U;
constexpr uint8_t  kHelloFlagWifiPowerSave = 1U << 0;

#pragma pack(push, 1)
struct HelloFields {   // "<IIHB"
    uint32_t device_id;
    uint32_t boot_id;
    uint16_t fw;
    uint8_t  flags;
};
struct StatePayload {  // "<BHH"
    uint8_t  stream_on;
    uint16_t batch_interval_ms;
    uint16_t sample_rate_hz;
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
#pragma pack(pop)
static_assert(sizeof(HelloFields) == 11U, "hello fields");
static_assert(sizeof(StatePayload) == 5U, "state");
static_assert(sizeof(AckPayload) == 8U, "ack");
static_assert(sizeof(PongPayload) == 24U, "pong");

// ---------------------------------------------------------------- CMD (proposal)
// payload: cmd_id u32 | cmd u8 | args...
enum CmdCode : uint8_t {
    kCmdSetMode          = 1U,   // mode u8 (0 passive, 1 active)
    kCmdStartCalibration = 2U,
    kCmdStop             = 3U,
    kCmdPause            = 4U,
    kCmdResume           = 5U,
    kCmdSetDisruption    = 6U,   // DisruptionProfileWire
    kCmdClearFault       = 7U,
    kCmdForgetWifi       = 8U,
    kCmdStartOta         = 9U,   // url_len u16, url, sha256[32]
    kCmdSetConfig        = 10U,  // optional, not implemented yet
    kCmdEnterMaintenance = 11U,  // proposed: IDLE -> MAINTENANCE
    kCmdExitMaintenance  = 12U,  // proposed: MAINTENANCE -> IDLE
};

#pragma pack(push, 1)
struct DisruptionProfileWire {
    uint16_t max_pct_x100;   // 0.01 % body weight
    uint16_t min_ms;
    uint16_t max_ms;
    uint16_t rest_min_ms;
    uint16_t rest_max_ms;
    uint16_t ramp_ms;
};
#pragma pack(pop)

// ---------------------------------------------------------------- EVENT (proposal)
// payload: t_us u64 | seq_at u32 | event u8 | args...
enum EventCode : uint8_t {
    kEvtStateChanged      = 1U,  // from u8, to u8
    kEvtCmdResult         = 2U,  // cmd_id u32, ok u8, reason u8
    kEvtCalibrationResult = 3U,  // ok u8, reason u8, flags u8
    kEvtFault             = 4U,  // code u16
    kEvtDisturbanceStart  = 5U,  // id u32, offsets 4 x i16 (0.01 %BW), duration_ms u16
    kEvtDisturbanceEnd    = 6U,  // id u32
    kEvtOtaProgress       = 7U,  // pct u8
    kEvtSessionSeed       = 8U,  // proposed: seed u32, body_weight_kg f32 (replay)
    kEvtConnStateChanged  = 9U,  // proposed: from u8, to u8 (debug)
};

constexpr size_t kEventHeaderLen = 13U;  // t_us + seq_at + event

// CMD_RESULT reason codes (proposal).
enum CmdReason : uint8_t {
    kReasonOk            = 0U,
    kReasonInvalidState  = 1U,
    kReasonBadArgs       = 2U,
    kReasonUnknownCmd    = 3U,
    kReasonBusy          = 4U,
    kReasonNotImplemented = 5U,
    kReasonFailed        = 6U,
};

}  // namespace wire
