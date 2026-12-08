// Safety monitor skeleton (spec 13). Thresholds are DEFERRED: placeholders live
// in build_config.h. Any finding -> FAULT, actuators to zero. Pure logic.
#pragma once

#include <stdint.h>

#include "app/events.h"

struct SafetyInputs {
    bool estop;                 // E-stop pressed (or wire cut)
    float loads_kg[4];
    bool loads_fresh;           // every cell produced a conversion within LOAD_CELL_TIMEOUT_MS
    bool cell_saturated;
    float roll_deg;
    float pitch_deg;
    bool imu_fresh;
    bool loop_overrun;          // this tick started late
    bool check_loads;           // false before load cells are up (self-test) or in MAINTENANCE
    // Total-load range (LoadSanity). Only meaningful against a valid tare and
    // only where loads drive anything: READY, PASSIVE, ACTIVE, PAUSED. Off in
    // IDLE/FAULT (a bad stored tare would otherwise lock the board in FAULT,
    // since CALIBRATE is what fixes it) and in CALIBRATING (it re-tares).
    bool check_load_range;
    // Homing drives the actuators to their end stops, which can tilt the platform
    // past the limit on purpose: the tilt check is skipped while it runs.
    bool skip_tilt;
    bool actuator_fault;        // actuator driver reports stall / homing timeout
};

struct SafetyLimits {
    float tilt_fault_deg;
    float max_total_kg;
    float min_total_kg;
    uint32_t max_overruns;
};

class SafetyMonitor {
public:
    explicit SafetyMonitor(const SafetyLimits& lim) : lim_(lim) {}

    // Highest-priority problem present this tick, or kNone.
    FaultCode check(const SafetyInputs& in);

    uint32_t consecutiveOverruns() const { return overruns_; }

private:
    SafetyLimits lim_;
    uint32_t overruns_ = 0U;
};
