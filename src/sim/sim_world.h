// Peripheral simulator (env:sim, PIVOT_SIM=1). One platform model behind the
// HAL, so the real control loop, AHRS, ADRC, calibration and safety code run
// unchanged against it:
//
//   actuators  write(cmd) -> tilt rate = cmd * SIM_ACT_RATE_DEG_S (motor lag),
//              limited to +/-SIM_TRAVEL_DEG; encoders count the travel
//   IMU        gravity, gyro (with bias) and the earth field, rotated by the
//              platform tilt into the NED body frame, plus noise
//   load cells a person (on/off, mass, lean, sway) whose centre of pressure
//              shifts downhill as the platform tilts; raw NAU7802-style counts
//              with a per-cell offset and noise (calibration tares them out)
//   E-stop     a virtual button, latched like the real one
//
// step() and the HAL reads run on the control task (core 1). params()/truth()
// are read and setParams() is written by the web server (core 0): guarded by
// a spinlock.
#pragma once

#include <stdint.h>

#include "hal/imu.h"

namespace sim {

struct Params {
    bool person;          // someone on the board
    float mass_kg;
    float lean_x_mm;      // CoP offset, + = right
    float lean_y_mm;      // + = front
    bool sway;            // natural postural sway on top of the lean
    bool estop;           // virtual E-stop held down
    float act_rate_dps;   // actuator tilt rate at full command (plant gain)
    uint8_t feet;         // scales stood on, bit 0..3 = FL FR BL BR (0: free CoP model)
};

struct Truth {
    float roll_deg;       // true platform tilt (what a perfect AHRS would say)
    float pitch_deg;
    float roll_rate_dps;
    float pitch_rate_dps;
    float act_cmd[2];     // last actuator command, roll / pitch, [-1, 1]
    float cop_x_mm;       // true centre of pressure of the person
    float cop_y_mm;
    float loads_kg[4];    // true loads FL FR BL BR
};

void begin();
// Advance the model by dt (control task, every tick).
void step(float dt_s);

// HAL side (control task).
void setActuator(uint8_t axis, float cmd);   // 0 = roll, 1 = pitch
// Homing (control task): call every tick while homing; drives both axes to
// encoder zero, ignoring setActuator. Returns true once there and still.
bool home();
int32_t encoderCounts(uint8_t axis);
void readImu(ImuReading* out);
int32_t loadRaw(uint8_t cell);
bool estopHeld();

// Web side.
Params params();
void setParams(const Params& p);
Truth truth();

}  // namespace sim
