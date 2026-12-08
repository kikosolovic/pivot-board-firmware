#include "app/op_state_machine.h"

#include "protocol/wire_format.h"

const char* opStateName(OpState s) {
    switch (s) {
        case OpState::kBoot: return "BOOT";
        case OpState::kSelfTest: return "SELF_TEST";
        case OpState::kIdle: return "IDLE";
        case OpState::kCalibrating: return "CALIBRATING";
        case OpState::kReady: return "READY";
        case OpState::kPassive: return "PASSIVE";
        case OpState::kActive: return "ACTIVE";
        case OpState::kPaused: return "PAUSED";
        case OpState::kFault: return "FAULT";
        case OpState::kMaintenance: return "MAINTENANCE";
        case OpState::kOtaUpdating: return "OTA_UPDATING";
        default: return "?";
    }
}

OpResult OpStateMachine::go(OpState to) {
    OpResult r{true, wire::kReasonOk, to != state_, state_, to};
    state_ = to;
    return r;
}

OpResult OpStateMachine::reject(OpState s, uint8_t reason) { return OpResult{false, reason, false, s, s}; }
OpResult OpStateMachine::accept(OpState s) { return OpResult{true, wire::kReasonOk, false, s, s}; }

bool OpStateMachine::actuatorsAllowed() const {
    return (state_ == OpState::kCalibrating) || (state_ == OpState::kActive) ||
           ((state_ == OpState::kPassive) && passive_actuation_);
}

OpResult OpStateMachine::handleCommand(const Command& cmd, bool fault_active) {
    const OpState s = state_;
    const uint8_t bad = wire::kReasonInvalidState;
    switch (cmd.cmd) {
        case wire::kCmdSetMode:
            if (s != OpState::kReady) { return reject(s, bad); }
            if (cmd.mode == wire::kModePassive) { return go(OpState::kPassive); }
            if (cmd.mode == wire::kModeActive) { return go(OpState::kActive); }
            return reject(s, wire::kReasonBadArgs);

        case wire::kCmdStartCalibration:
            if ((s == OpState::kIdle) || (s == OpState::kReady)) { return go(OpState::kCalibrating); }
            return reject(s, bad);

        case wire::kCmdStop:
            if ((s == OpState::kPassive) || (s == OpState::kActive) || (s == OpState::kPaused)) {
                return go(OpState::kReady);
            }
            if (s == OpState::kCalibrating) { return go(OpState::kIdle); }  // abort calibration
            return reject(s, bad);

        case wire::kCmdPause:
            if ((s == OpState::kPassive) || (s == OpState::kActive)) {
                paused_from_ = s;
                return go(OpState::kPaused);
            }
            return reject(s, bad);

        case wire::kCmdResume:
            if (s == OpState::kPaused) { return go(paused_from_); }
            return reject(s, bad);

        case wire::kCmdSetDisruption:
            if ((s == OpState::kFault) || (s == OpState::kOtaUpdating)) { return reject(s, bad); }
            if (!disruptionProfileValid(cmd.profile)) { return reject(s, wire::kReasonBadArgs); }
            return accept(s);

        case wire::kCmdClearFault:
            if (s != OpState::kFault) { return reject(s, bad); }
            if (fault_active) { return reject(s, wire::kReasonFailed); }
            return go(OpState::kIdle);

        case wire::kCmdForgetWifi:
            // Only where BLE is allowed to come back (spec 9).
            if ((s == OpState::kIdle) || (s == OpState::kFault) || (s == OpState::kMaintenance)) {
                return accept(s);
            }
            return reject(s, bad);

        case wire::kCmdStartOta:
            if (s == OpState::kIdle) { return go(OpState::kOtaUpdating); }
            return reject(s, bad);

        case wire::kCmdEnterMaintenance:
            if (s == OpState::kIdle) { return go(OpState::kMaintenance); }
            return reject(s, bad);

        case wire::kCmdExitMaintenance:
            if (s == OpState::kMaintenance) { return go(OpState::kIdle); }
            return reject(s, bad);

        case wire::kCmdSetConfig:
            return reject(s, wire::kReasonNotImplemented);

        default:
            return reject(s, wire::kReasonUnknownCmd);
    }
}

OpResult OpStateMachine::handleEvent(OpEvent ev) {
    const OpState s = state_;
    switch (ev) {
        case OpEvent::kBootDone:
            return (s == OpState::kBoot) ? go(OpState::kSelfTest) : reject(s, wire::kReasonInvalidState);
        case OpEvent::kSelfTestPass:
            return (s == OpState::kSelfTest) ? go(OpState::kIdle) : reject(s, wire::kReasonInvalidState);
        case OpEvent::kSelfTestFail:
            return (s == OpState::kSelfTest) ? go(OpState::kFault) : reject(s, wire::kReasonInvalidState);
        case OpEvent::kCalibrationPass:
            return (s == OpState::kCalibrating) ? go(OpState::kReady) : reject(s, wire::kReasonInvalidState);
        case OpEvent::kCalibrationFail:
            return (s == OpState::kCalibrating) ? go(OpState::kIdle) : reject(s, wire::kReasonInvalidState);
        case OpEvent::kFault:
            // any -> FAULT (spec 6). The OTA task aborts if the state leaves OTA_UPDATING.
            if (s == OpState::kFault) { return accept(s); }
            return go(OpState::kFault);
        case OpEvent::kOtaFailed:
            return (s == OpState::kOtaUpdating) ? go(OpState::kIdle) : reject(s, wire::kReasonInvalidState);
        default:
            return reject(s, wire::kReasonUnknownCmd);
    }
}
