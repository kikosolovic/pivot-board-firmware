// IBalanceAlgo over the generated ADRC (lib/control/pivot_adrc_ert_rtw).
//
// The generated ADRC is a singleton (state in the global pivot_adrc_DW), so each
// axis keeps a private copy of state + tuning and swaps it in around each step,
// exactly as lib/control/main_loop_example.c does.
//
// Setpoint (OPEN, placeholder): tilt = BALANCE_TILT_DEG_PER_MM * (CoP of the
// disturbed loads - CoP of the raw loads), clamped to +/-MAX_TILT_DEG. So with
// no disruption the platform holds level; disruption offsets tilt it.
#pragma once

#include "control/balance_algo/balance_algo.h"

extern "C" {
#include "pivot_adrc_ert_rtw/pivot_adrc.h"
}

struct AdrcTuning {
    float b0;
    float wc;
    float wo;
    float umax;
};

class AdrcBalanceAlgo final : public IBalanceAlgo {
public:
    AdrcBalanceAlgo(const AdrcTuning& roll, const AdrcTuning& pitch, float ts_s);
    void reset(float roll_rad, float pitch_rad) override;
    BalanceOutputs step(const BalanceInputs& in) override;

private:
    struct Axis {
        DW_pivot_adrc_T state;
        ExtU_pivot_adrc_T in;
    };
    static void initAxis(Axis* ax, const AdrcTuning& t, float ts);
    static float stepAxis(Axis* ax, float setpoint, float measured);

    Axis roll_;
    Axis pitch_;
};
