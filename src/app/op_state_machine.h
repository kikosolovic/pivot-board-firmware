// Operation state machine (spec 6). Pure logic, owned by control_task on core 1.
//
//   BOOT -> SELF_TEST -> IDLE -> CALIBRATING -> READY -> PASSIVE <-> PAUSED
//                                                 \---> ACTIVE  <-> PAUSED
//   PASSIVE/ACTIVE/PAUSED -> READY (STOP)
//   any -> FAULT -> CLEAR_FAULT -> IDLE
//   IDLE <-> MAINTENANCE,  IDLE -> OTA_UPDATING -> reboot
#pragma once

#include <stdint.h>

#include "app/events.h"

struct OpResult {
    bool ok;          // command accepted
    uint8_t reason;   // wire::CmdReason
    bool changed;     // a transition happened
    OpState from;
    OpState to;
};

class OpStateMachine {
public:
    OpState state() const { return state_; }

    // Validates and applies a command. fault_active: a fault condition is
    // still present (CLEAR_FAULT is refused while it is).
    OpResult handleCommand(const Command& cmd, bool fault_active);

    OpResult handleEvent(OpEvent ev);

    // Actuators may move only in CALIBRATING and ACTIVE (and PASSIVE once
    // passive actuation is enabled). Everywhere else outputs are zero.
    bool actuatorsAllowed() const;
    void setPassiveActuation(bool on) { passive_actuation_ = on; }

    // The state the session resumes to after PAUSED.
    OpState pausedFrom() const { return paused_from_; }

private:
    OpResult go(OpState to);
    static OpResult reject(OpState s, uint8_t reason);
    static OpResult accept(OpState s);

    OpState state_ = OpState::kBoot;
    OpState paused_from_ = OpState::kPassive;
    bool passive_actuation_ = false;
};
