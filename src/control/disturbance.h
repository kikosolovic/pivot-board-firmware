// Active-mode disturbance (wire v2), the networking simulator's Disturbance class.
// Pure logic.
//
// Load-cell offsets (fractions of body weight, FL FR BL BR), one cell at a time:
// picks a random cell (never the same one twice in a row) and a positive offset of
// 50..100 % of the difficulty's limit (wire::kDifficultyMaxBw), eases to it
// (smoothstep; the previous cell eases out at the same time), holds it so that ramp +
// hold lasts 3..8 s, then
// picks the next one. Higher difficulty = bigger offset and a quicker ramp
// (1.0 s at level 1 .. 0.5 s at level 5). When not active it eases back to zero.
//
// The 4 offsets go out as one vector from the board centre (mm), independent of
// the person's weight:
//     x = L * ((oFR + oBR) - (oFL + oBL)),  y = L * ((oFL + oFR) - (oBL + oBR))
#pragma once

#include <stdint.h>

#include "util/rng.h"

class Disturbance {
public:
    // (ramp s, hold s) for a difficulty level 1..5.
    static void timing(int level, float* ramp_s, float* hold_s);

    void reset();
    void step(float dt_s, bool active, int level, IRng& rng);

    const float* offsets() const { return offsets_; }   // fractions of body weight
    bool nonZero() const;
    uint32_t id() const { return id_; }
    // Disturbance vector, mm from the board centre (x = right, y = front).
    void vector(float half_span_mm, float* x_mm, float* y_mm) const;

private:
    void start(const float target[4], float ramp_s, float hold_s);

    float offsets_[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    float from_[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    float to_[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    float t_ = 0.0F;
    float ramp_ = 1.0F;
    float hold_ = 0.0F;
    uint32_t id_ = 0U;
    int last_cell_ = -1;
};
