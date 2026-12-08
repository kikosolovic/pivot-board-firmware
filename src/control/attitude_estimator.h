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
};
