#include "control/disruption_gen.h"

#include <math.h>
#include <string.h>

#include "build_config.h"

namespace {
constexpr int kFL = 0;
constexpr int kFR = 1;
constexpr int kBL = 2;
constexpr int kBR = 3;
}  // namespace

DisruptionGenerator::DisruptionGenerator()
    : profile_(disruption_presets::kGentle),
      phase_(Phase::kRest),
      timer_ms_(0U),
      next_id_(1U),
      current_id_(0U),
      target_{0.0F, 0.0F, 0.0F, 0.0F},
      current_{0.0F, 0.0F, 0.0F, 0.0F},
      gain_(BALANCE_TILT_DEG_PER_MM),
      half_span_(HALF_SPAN_MM),
      max_tilt_(MAX_TILT_DEG) {}

void DisruptionGenerator::setTiltModel(float gain_deg_per_mm, float half_span_mm, float max_tilt_deg) {
    gain_ = gain_deg_per_mm;
    half_span_ = half_span_mm;
    max_tilt_ = max_tilt_deg;
}

void DisruptionGenerator::reset(IRng& rng) {
    for (int i = 0; i < 4; ++i) { target_[i] = 0.0F; current_[i] = 0.0F; }
    phase_ = Phase::kRest;
    timer_ms_ = rng.range(profile_.rest_min_ms, profile_.rest_max_ms);
}

void DisruptionGenerator::expectedTilt(const float o[4], float* tx, float* ty) const {
    const float dx_mm = half_span_ * ((o[kFR] + o[kBR]) - (o[kFL] + o[kBL])) / 100.0F;
    const float dy_mm = half_span_ * ((o[kFL] + o[kFR]) - (o[kBL] + o[kBR])) / 100.0F;
    *tx = gain_ * dx_mm;
    *ty = gain_ * dy_mm;
}

void DisruptionGenerator::clampToTilt(float o[4]) const {
    float tx = 0.0F;
    float ty = 0.0F;
    expectedTilt(o, &tx, &ty);
    const float worst = fmaxf(fabsf(tx), fabsf(ty));
    if ((worst > max_tilt_) && (worst > 0.0F)) {
        const float k = max_tilt_ / worst;
        for (int i = 0; i < 4; ++i) { o[i] *= k; }
    }
}

bool DisruptionGenerator::atZero() const {
    for (int i = 0; i < 4; ++i) {
        if (current_[i] != 0.0F) { return false; }
    }
    return true;
}

void DisruptionGenerator::tick(uint32_t dt_ms, IRng& rng, bool paused, TickOut* out) {
    memset(out, 0, sizeof(*out));

    if (paused) {
        for (int i = 0; i < 4; ++i) { target_[i] = 0.0F; }
        if (phase_ == Phase::kHold) { phase_ = Phase::kRampOut; }
    } else {
        if (timer_ms_ > dt_ms) { timer_ms_ -= dt_ms; } else { timer_ms_ = 0U; }

        if ((phase_ == Phase::kRest) && (timer_ms_ == 0U)) {
            // Start a disturbance.
            for (int i = 0; i < 4; ++i) { target_[i] = rng.uniform(-profile_.max_pct, profile_.max_pct); }
            clampToTilt(target_);
            timer_ms_ = rng.range(profile_.min_ms, profile_.max_ms);
            phase_ = Phase::kHold;
            current_id_ = next_id_;
            ++next_id_;
            out->started = true;
            out->id = current_id_;
            out->duration_ms = static_cast<uint16_t>((timer_ms_ > 65535U) ? 65535U : timer_ms_);
            for (int i = 0; i < 4; ++i) { out->target_x100[i] = static_cast<int16_t>(lrintf(target_[i] * 100.0F)); }
        } else if ((phase_ == Phase::kHold) && (timer_ms_ == 0U)) {
            for (int i = 0; i < 4; ++i) { target_[i] = 0.0F; }
            phase_ = Phase::kRampOut;
        } else {
            // keep going
        }
    }

    // Slew limit: a full-scale (max_pct) change takes ramp_ms. No step changes.
    float step = profile_.max_pct;
    if (profile_.ramp_ms > 0U) {
        step = profile_.max_pct * static_cast<float>(dt_ms) / static_cast<float>(profile_.ramp_ms);
    }
    for (int i = 0; i < 4; ++i) {
        const float d = target_[i] - current_[i];
        if (fabsf(d) <= step) { current_[i] = target_[i]; } else { current_[i] += (d > 0.0F) ? step : -step; }
    }

    if ((phase_ == Phase::kRampOut) && atZero()) {
        out->ended = true;
        out->id = current_id_;
        phase_ = Phase::kRest;
        timer_ms_ = rng.range(profile_.rest_min_ms, profile_.rest_max_ms);
    }

    for (int i = 0; i < 4; ++i) { out->offset_pct[i] = current_[i]; }
}
