// Wraps the generated Kalman AHRS (lib/control/pivot_ahrs_ert_rtw).
// MUST be stepped at 200 Hz (generated with pSensorPeriod = 0.005 s).
#pragma once

#include "hal/imu.h"

struct Attitude {
    float roll_rad;     // about x, NED
    float pitch_rad;    // about y
    float yaw_rad;
    float rate[3];      // bias-corrected body rates, rad/s
};

class AttitudeEstimator {
public:
    void init();
    // Restart the filter (it re-initialises on its next step).
    void reset();
    Attitude step(const ImuReading& imu);
    // Step period other than the generated 5 ms (bench: 10 ms). The generated filter
    // reads its period from pSensorPeriod / pKalmanPeriod on every step, so setting
    // them after its init makes it integrate and propagate for that period. The only
    // other place the period appears is a period^2 factor on the gyro noise inside the
    // measurement noise, about 1e-8 against 1e-2 for the accelerometer: negligible.
    // 0 = keep the generated period.
    void setPeriod(float period_s) { period_s_ = period_s; }

private:
    void applyPeriod() const;
    float period_s_ = 0.0F;
};
