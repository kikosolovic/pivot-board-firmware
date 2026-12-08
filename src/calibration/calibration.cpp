#include "calibration/calibration.h"

#include <math.h>
#include <string.h>

namespace {
constexpr float kTwoPi = 6.28318530718F;

// After the circle: each axis to both ends and back (roll, pitch in degrees).
struct TiltPoint {
    float roll;
    float pitch;
};
constexpr TiltPoint kSidePoints[] = {
    {MAX_TILT_DEG, 0.0F}, {-MAX_TILT_DEG, 0.0F}, {0.0F, 0.0F},   // right side down, left side down, level
    {0.0F, MAX_TILT_DEG}, {0.0F, -MAX_TILT_DEG}, {0.0F, 0.0F},   // front up, front down, level
};
constexpr uint32_t kNumSidePoints = sizeof(kSidePoints) / sizeof(kSidePoints[0]);

int16_t clampI16(float v) {
    if (v > 32767.0F) { return 32767; }
    if (v < -32768.0F) { return -32768; }
    return static_cast<int16_t>(lrintf(v));
}
}  // namespace

void CalibrationSequencer::start() {
    memset(&result_, 0, sizeof(result_));
    step_ = Step::kTare;
    n_ = 0U;
    for (int i = 0; i < 4; ++i) { sum_[i] = 0.0; min_[i] = INT32_MAX; max_[i] = INT32_MIN; }
    roll_sum_ = 0.0;
    pitch_sum_ = 0.0;
    saw_saturation_ = false;
    sweep_ms_ = 0U;
    for (uint32_t b = 0U; b < CAL_SWEEP_BINS; ++b) {
        bin_roll_[b] = 0.0F; bin_pitch_[b] = 0.0F; bin_cx_[b] = 0.0F; bin_cy_[b] = 0.0F; bin_n_[b] = 0U;
    }
}

void CalibrationSequencer::abort() {
    if ((step_ != Step::kIdle) && (step_ != Step::kDone)) { finish(false, kCalAborted); }
}

void CalibrationSequencer::finish(bool ok, uint8_t reason) {
    result_.ok = ok;
    result_.reason = reason;
    step_ = Step::kDone;
}

bool CalibrationSequencer::tick(const CalInputs& in, uint32_t dt_ms, ICalActuation& act) {
    switch (step_) {
        case Step::kIdle:
        case Step::kDone:
            return step_ == Step::kDone;

        case Step::kTare:
            if (in.saturated) { saw_saturation_ = true; }
            if (in.fresh) {
                for (int i = 0; i < 4; ++i) {
                    sum_[i] += in.raw_counts[i];
                    if (in.raw_counts[i] < min_[i]) { min_[i] = in.raw_counts[i]; }
                    if (in.raw_counts[i] > max_[i]) { max_[i] = in.raw_counts[i]; }
                }
                ++n_;
            }
            if (n_ >= CAL_TARE_SAMPLES) {
                for (int i = 0; i < 4; ++i) { result_.lc_tare[i] = static_cast<float>(sum_[i] / n_); }
                n_ = 0U;
                sweep_ms_ = 0U;   // reused as the settle timer after homing
                step_ = Step::kHoming;
            }
            return false;

        case Step::kHoming:
            // DEFERRED on the real board: the stub returns true at once. In env:sim the
            // platform model drives both axes back to encoder zero.
            if (sweep_ms_ == 0U) {
                if (!act.home()) { return false; }
                if (!act.canSweep()) { result_.flags |= kCalFlagHomingSkipped; }
            }
            sweep_ms_ += dt_ms;   // let the AHRS settle after the move
            if (sweep_ms_ >= CAL_HOME_SETTLE_MS) {
                sweep_ms_ = 0U;
                step_ = Step::kImuLevel;
            }
            return false;

        case Step::kImuLevel:
            if (isnan(in.roll_deg) || isnan(in.pitch_deg)) {
                finish(false, kCalSensorFault);
                return true;
            }
            roll_sum_ += in.roll_deg;
            pitch_sum_ += in.pitch_deg;
            ++n_;
            if (n_ >= CAL_IMU_SAMPLES) {
                result_.imu_off_roll = static_cast<float>(roll_sum_ / n_);
                result_.imu_off_pitch = static_cast<float>(pitch_sum_ / n_);
                n_ = 0U;
                sweep_ms_ = 0U;
                step_ = Step::kSweep;
            }
            return false;

        case Step::kSweep: {
            if (!act.canSweep()) {
                result_.flags |= kCalFlagSweepSkipped;
                step_ = Step::kChecks;
                return false;
            }
            const float frac = static_cast<float>(sweep_ms_) / static_cast<float>(CAL_SWEEP_DURATION_MS);
            const float theta = frac * kTwoPi;
            const float cmd_roll = MAX_TILT_DEG * cosf(theta);
            const float cmd_pitch = MAX_TILT_DEG * sinf(theta);
            act.commandTilt(cmd_roll + result_.imu_off_roll, cmd_pitch + result_.imu_off_pitch);
            uint32_t bin = static_cast<uint32_t>(frac * static_cast<float>(CAL_SWEEP_BINS));
            if (bin >= CAL_SWEEP_BINS) { bin = CAL_SWEEP_BINS - 1U; }
            bin_roll_[bin] += cmd_roll - (in.roll_deg - result_.imu_off_roll);
            bin_pitch_[bin] += cmd_pitch - (in.pitch_deg - result_.imu_off_pitch);
            bin_cx_[bin] += in.cop_x_mm;
            bin_cy_[bin] += in.cop_y_mm;
            ++bin_n_[bin];
            sweep_ms_ += dt_ms;
            if (sweep_ms_ >= CAL_SWEEP_DURATION_MS) {
                act.commandTilt(result_.imu_off_roll, result_.imu_off_pitch);
                result_.sweep.valid = 1U;
                result_.sweep.bins = static_cast<uint8_t>(CAL_SWEEP_BINS);
                for (uint32_t b = 0U; b < CAL_SWEEP_BINS; ++b) {
                    const float n = (bin_n_[b] > 0U) ? static_cast<float>(bin_n_[b]) : 1.0F;
                    result_.sweep.roll_err_x100[b] = clampI16(100.0F * bin_roll_[b] / n);
                    result_.sweep.pitch_err_x100[b] = clampI16(100.0F * bin_pitch_[b] / n);
                    result_.sweep.cop_x_mm[b] = clampI16(bin_cx_[b] / n);
                    result_.sweep.cop_y_mm[b] = clampI16(bin_cy_[b] / n);
                }
                sweep_ms_ = 0U;   // reused as the hold timer
                n_ = 0U;          // reused as the point index
                step_ = Step::kSideToSide;
            }
            return false;
        }

        case Step::kSideToSide: {
            const TiltPoint& p = kSidePoints[n_];
            act.commandTilt(p.roll + result_.imu_off_roll, p.pitch + result_.imu_off_pitch);
            sweep_ms_ += dt_ms;
            if (sweep_ms_ >= CAL_SIDE_HOLD_MS) {
                sweep_ms_ = 0U;
                if (++n_ >= kNumSidePoints) {
                    n_ = 0U;
                    act.commandTilt(result_.imu_off_roll, result_.imu_off_pitch);
                    step_ = Step::kReturnLevel;   // sweep_ms_ reused as the return timer
                }
            }
            return false;
        }

        case Step::kReturnLevel: {
            act.commandTilt(result_.imu_off_roll, result_.imu_off_pitch);
            sweep_ms_ += dt_ms;
            const bool level = (fabsf(in.roll_deg - result_.imu_off_roll) <= CAL_RETURN_TOL_DEG) &&
                               (fabsf(in.pitch_deg - result_.imu_off_pitch) <= CAL_RETURN_TOL_DEG);
            if (level || (sweep_ms_ >= CAL_RETURN_TIMEOUT_MS)) { step_ = Step::kChecks; }
            return false;
        }

        case Step::kChecks:
            if (saw_saturation_) { finish(false, kCalSaturated); return true; }
            for (int i = 0; i < 4; ++i) {
                if (static_cast<float>(max_[i] - min_[i]) < CAL_MIN_CELL_SPAN_COUNTS) {
                    finish(false, kCalCellDead);
                    return true;
                }
            }
            if ((fabsf(result_.imu_off_roll) > CAL_IMU_MAX_LEVEL_DEG) ||
                (fabsf(result_.imu_off_pitch) > CAL_IMU_MAX_LEVEL_DEG)) {
                finish(false, kCalImuNotLevel);
                return true;
            }
            finish(true, kCalOk);
            return true;

        default:
            return false;
    }
}
