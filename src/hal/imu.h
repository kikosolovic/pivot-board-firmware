// IMU interface. A real 9-axis IMU is used (decision 24): ICM-20948 (src/hal/imu.cpp).
//
// pivot_ahrs (lib/control) needs accel + gyro + MAGNETOMETER, in MATLAB
// ahrsfilter conventions, NED body frame (x forward, y right, z down):
//   accel m/s^2, gyro rad/s, mag uT.
// Remap/negate axes inside the concrete driver, never in the control code.
// Sanity check: flat and still -> roll and pitch ~ 0.
#pragma once

#include <stdint.h>

struct ImuReading {
    float accel[3];
    float gyro[3];
    float mag[3];
};

class IImu {
public:
    virtual ~IImu() = default;
    virtual bool begin() = 0;
    // Latest sample. false on bus error / no data (counts towards IMU timeout).
    virtual bool read(ImuReading* out) = 0;
    virtual const char* name() const = 0;
    virtual bool isStub() const { return false; }
    // Last magnetometer reading in the CHIP frame, uT, before calibration and
    // mounting rotation (for the web page's magnetometer calibration). false if none.
    virtual bool rawMag(float /*out*/[3]) const { return false; }
};

// Placeholder until the IMU part is chosen: reports a level, still board.
// The board runs end to end with it, but tilt is NOT measured.
class StubImu final : public IImu {
public:
    bool begin() override { return true; }
    bool read(ImuReading* out) override;
    const char* name() const override { return "stub (IMU part TBD)"; }
    bool isStub() const override { return true; }
};

// Returns the IMU driver compiled into this build.
IImu& boardImu();
