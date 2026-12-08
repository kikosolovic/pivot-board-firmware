#pragma once

#include <stdint.h>

// Disruption limits (spec 10). Received via CMD SET_DISRUPTION, stored in NVS.
// Add a stronger "rodeo" profile by adding another preset below.
struct DisruptionProfile {
    float    max_pct;       // max per-cell offset, % of body weight
    uint32_t min_ms;        // hold duration range
    uint32_t max_ms;
    uint32_t rest_min_ms;   // rest gap range
    uint32_t rest_max_ms;
    uint32_t ramp_ms;       // time for a full-scale (max_pct) change
};

namespace disruption_presets {
constexpr DisruptionProfile kGentle{20.0F, 800U, 2000U, 2000U, 5000U, 400U};
// constexpr DisruptionProfile kRodeo{...};  // later
}  // namespace disruption_presets

inline bool disruptionProfileValid(const DisruptionProfile& p) {
    return (p.max_pct >= 0.0F) && (p.max_pct <= 50.0F) && (p.min_ms <= p.max_ms) &&
           (p.rest_min_ms <= p.rest_max_ms) && (p.max_ms > 0U) && (p.max_ms <= 60000U) &&
           (p.rest_max_ms <= 60000U) && (p.ramp_ms <= 10000U);
}
