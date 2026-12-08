// Enums and messages shared by both state machines and both cores.
#pragma once

#include <stdint.h>

#include "control/disruption_profile.h"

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

// Internal (non-command) inputs to the operation SM.
enum class OpEvent : uint8_t {
    kBootDone,
    kSelfTestPass,
    kSelfTestFail,
    kCalibrationPass,
    kCalibrationFail,
    kFault,
    kOtaFailed,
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

// Validated command, core 0 -> core 1 (fixed size, goes through a FreeRTOS queue).
struct Command {
    uint32_t cmd_id;
    uint8_t cmd;            // wire::CmdCode
    uint8_t mode;           // SET_MODE arg
    DisruptionProfile profile;  // SET_DISRUPTION arg
};

const char* opStateName(OpState s);
const char* connStateName(ConnState s);
