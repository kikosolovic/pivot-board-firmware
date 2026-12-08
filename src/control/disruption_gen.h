// Active-mode disruption generator (spec 10). Pure logic.
//
// Produces a random offset per load cell (FL, FR, BL, BR) in % of body weight.
// The offsets are added to the loads before they reach the balance algorithm;
// the algorithm itself is unchanged.
//
//   REST (random gap) -> HOLD (random targets, random duration, ramped in)
//        -> RAMP_OUT (back to 0) -> REST ...
// Paused (nobody on the board, FAULT, PAUSED): ramp to 0 and stay in REST.
#pragma once

#include <stdint.h>

#include "control/disruption_profile.h"
#include "util/rng.h"

class DisruptionGenerator {
public:
    struct TickOut {
        float offset_pct[4];      // current (ramped) offsets, % body weight
        bool started;             // a disturbance started this tick
        bool ended;               // a disturbance finished ramping out this tick
        uint32_t id;              // id of the disturbance that started/ended
        int16_t target_x100[4];   // on start: targets in 0.01 %BW
        uint16_t duration_ms;     // on start: hold duration
    };

    DisruptionGenerator();

    void setProfile(const DisruptionProfile& p) { profile_ = p; }
    const DisruptionProfile& profile() const { return profile_; }

    // Tilt model used for the +/-max tilt clamp: tilt = gain * CoP shift, where the
    // CoP shift from offsets (in %BW) is L * (right - left) / 100 and similar for y.
    void setTiltModel(float gain_deg_per_mm, float half_span_mm, float max_tilt_deg);

    // Offsets to 0 immediately, back to REST with a fresh rest gap.
    void reset(IRng& rng);

    void tick(uint32_t dt_ms, IRng& rng, bool paused, TickOut* out);

    // Expected tilt (deg) the given offsets would command, per axis (x: roll, y: pitch).
    void expectedTilt(const float off_pct[4], float* tilt_x_deg, float* tilt_y_deg) const;

    bool active() const { return phase_ != Phase::kRest; }

private:
    enum class Phase : uint8_t { kRest, kHold, kRampOut };

    void clampToTilt(float off_pct[4]) const;
    bool atZero() const;

    DisruptionProfile profile_;
    Phase phase_;
    uint32_t timer_ms_;
    uint32_t next_id_;
    uint32_t current_id_;
    float target_[4];
    float current_[4];
    float gain_;
    float half_span_;
    float max_tilt_;
};
