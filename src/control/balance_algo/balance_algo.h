// IBalanceAlgo: the seam between the firmware and the balancing algorithm.
//
// OPEN (decision 5): mechatronics will give the exact inputs, outputs and units.
// The spec's shape is "fixed-rate step with roll, pitch and loads as inputs";
// the delivered algorithm (lib/control/pivot_adrc) is a per-axis ADRC that takes
// a tilt setpoint and the measured tilt. AdrcBalanceAlgo bridges the two.
#pragma once

struct BalanceInputs {
    float roll_rad;        // measured, level offset removed
    float pitch_rad;
    float loads_kg[4];     // FL, FR, BL, BR, disruption offsets APPLIED
    float raw_loads_kg[4]; // the same without offsets
    float dt_s;
    // PASSIVE: track the person's own CoP (raw loads) instead of the disruption shift.
    bool follow_cop;
    // Calibration sweep drives the tilt directly: when set, the algorithm tracks
    // these setpoints instead of deriving its own.
    bool sp_override;
    float sp_roll_rad;
    float sp_pitch_rad;
};

struct BalanceOutputs {
    float u_roll;          // normalised actuator command, [-1, 1]
    float u_pitch;
    float sp_roll_rad;     // setpoint the algorithm tracked (for logging)
    float sp_pitch_rad;
    // Diagnostics, roll / pitch (debug page only; 0 if the algorithm has none).
    float est_angle_rad[2];   // observer's estimate of the tilt (ADRC ESO x1)
    float est_dist[2];        // estimated total disturbance (ADRC ESO x2), rad/s
};

class IBalanceAlgo {
public:
    virtual ~IBalanceAlgo() = default;
    // Seed internal state from the current measurement (no kick at start).
    virtual void reset(float roll_rad, float pitch_rad) = 0;
    virtual BalanceOutputs step(const BalanceInputs& in) = 0;
};
