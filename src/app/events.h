// Enums and messages shared by the control core (core 1) and the network task (core 0).
#pragma once

#include <stdint.h>

#include "build_config.h"

// Operation state (wire v2 op_state, same numbering as the simulator's OP_*).
// The board uses BOOT, SELF_TEST, IDLE, CALIBRATING, PASSIVE, ACTIVE and FAULT;
// the others are reserved in the protocol.
enum class OpState : uint8_t {
    kBoot = 0,
    kSelfTest,
    kIdle,
    kCalibrating,
    kReady,
    kPassive,
    kActive,
    kPaused,
    kFault,
    kMaintenance,
    kOtaUpdating,
};

enum class ConnState : uint8_t {
    kUnprovisioned = 0,
    kProvisioning,
    kWifiConnecting,
    kRegistering,
    kOnline,
    kOffline,
};

// FAULT event codes (u16 on the wire).
enum class FaultCode : uint16_t {
    kNone = 0,
    kEstop = 1,
    kLoadCellTimeout = 2,
    kSensorNaN = 3,
    kCellSaturated = 4,
    kTiltLimit = 5,
    kLoadSanity = 6,
    kLoopOverrun = 7,
    kSelfTestFailed = 8,
    kImuTimeout = 9,
    kActuatorFault = 10,
};

// Server command, core 0 -> core 1 (fixed size, goes through a FreeRTOS queue).
struct Command {
    uint32_t cmd_id;
    uint8_t cmd;            // wire::CmdCode
    uint8_t args_len;       // bytes after cmd, at most wire::kCmdMaxArgs kept
    uint8_t args[4];
};

// One EVENT payload: t_us u64 | seq_at u32 | event u8 | args.
struct EventRecord {
    uint8_t len;
    uint8_t data[EVENT_MAX_PAYLOAD];
};

const char* opStateName(OpState s);
const char* connStateName(ConnState s);
const char* faultName(FaultCode f);
