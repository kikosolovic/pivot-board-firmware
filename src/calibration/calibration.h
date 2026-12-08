// Calibration sequencer (spec 11). Pure logic, stepped once per sample tick
// (100 Hz) by control_task while the op SM is CALIBRATING.
//
//   1. TARE       board empty: average raw counts per cell -> offsets
//   2. IMU_LEVEL  average roll/pitch at rest -> level offsets
//   3. HOMING     DEFERRED: ICalActuation::home() hook (stub returns done)
//   4. SWEEP      360 deg around the pivot at max tilt, per-direction errors.
//                 Needs actuators: skipped (flagged) while they are stubs.
//                 OPEN: person on the board or empty?
//   4b. RETURN    back to level after the sweep (READY does not drive the
//                 actuators, so the platform would stay where the sweep ended)
//   5. CHECKS     cells respond, no saturation, IMU sane -> result
#pragma once

#include <stdint.h>

#include "build_config.h"

struct SweepCal {
    uint8_t valid;
    uint8_t bins;
    int16_t roll_err_x100[CAL_SWEEP_BINS];   // commanded - measured, 0.01 deg
    int16_t pitch_err_x100[CAL_SWEEP_BINS];
    int16_t cop_x_mm[CAL_SWEEP_BINS];        // load-cell response per direction
    int16_t cop_y_mm[CAL_SWEEP_BINS];
};

// Actuation the sequencer needs. Implemented over IActuators by control_task.
class ICalActuation {
public:
    virtual ~ICalActuation() = default;
    virtual bool home() = 0;                    // true when homing is done
    virtual bool canSweep() const = 0;          // false while drivers are stubs
    // Target tilt in the raw AHRS frame (level offsets NOT applied): the sequencer
    // adds the offset it just measured, the old stored one does not matter.
    // The actuators only move while a tilt is commanded.
    virtual void commandTilt(float roll_deg, float pitch_deg) = 0;
};

enum CalReason : uint8_t {
    kCalOk = 0U,
    kCalCellDead = 1U,
    kCalSaturated = 2U,
    kCalImuNotLevel = 3U,
    kCalAborted = 4U,
    kCalSensorFault = 5U,
};

enum CalFlag : uint8_t {
    kCalFlagSweepSkipped = 1U << 0,
    kCalFlagHomingSkipped = 1U << 1,
};

struct CalInputs {
    int32_t raw_counts[4];
    bool fresh;            // all four cells delivered a new conversion
    bool saturated;
    float roll_deg;        // AHRS output, before level offsets
    float pitch_deg;
    float cop_x_mm;
    float cop_y_mm;
};

struct CalResult {
    bool ok;
    uint8_t reason;        // CalReason
    uint8_t flags;         // CalFlag
    float lc_tare[4];      // raw counts at zero load
    float imu_off_roll;    // deg
    float imu_off_pitch;
    SweepCal sweep;
};

class CalibrationSequencer {
public:
    // Homing comes before IMU_LEVEL: the level offset only means something with the
    // platform at its home position (a tilted platform would be saved as "level").
    enum class Step : uint8_t { kIdle, kTare, kHoming, kImuLevel, kSweep, kSideToSide, kReturnLevel, kChecks, kDone };

    void start();
    void abort();
    // Returns true when finished (result() is then valid).
    bool tick(const CalInputs& in, uint32_t dt_ms, ICalActuation& act);
    const CalResult& result() const { return result_; }
    Step step() const { return step_; }

private:
    void finish(bool ok, uint8_t reason);

    Step step_ = Step::kIdle;
    uint32_t n_ = 0U;
    double sum_[4] = {0, 0, 0, 0};
    int32_t min_[4] = {0, 0, 0, 0};
    int32_t max_[4] = {0, 0, 0, 0};
    double roll_sum_ = 0.0;
    double pitch_sum_ = 0.0;
    bool saw_saturation_ = false;
    uint32_t sweep_ms_ = 0U;
    float bin_roll_[CAL_SWEEP_BINS] = {};
    float bin_pitch_[CAL_SWEEP_BINS] = {};
    float bin_cx_[CAL_SWEEP_BINS] = {};
    float bin_cy_[CAL_SWEEP_BINS] = {};
    uint16_t bin_n_[CAL_SWEEP_BINS] = {};
    CalResult result_ = {};
};
