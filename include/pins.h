// All GPIO assignments for the PIVOT board (ESP32-DEV 38-pin, ESP32-WROOM-32).
// Source: the team's KiCad wiring diagram (Pivot_expert_in_teams, "Electrical files/
// Wiring diagram"). Connection diagram and deviations: docs/hardware_bringup.md.
// A value of -1 means "not connected": the driver using it stays inert.
#pragma once

#include <stdint.h>

#include "build_config.h"

namespace pins {

// I2C bus: SparkFun Qwiic TCA9548A mux (0x70). Behind it: 4x NAU7802 load cell
// ADCs (mux channels 0..3, LOAD_CELL_MUX_CHANNEL) and the BNO08x IMU (IMU_MUX_CHANNEL).
constexpr int8_t kI2cSda = 21;
constexpr int8_t kI2cScl = 22;

// E-stop: for now a plain switch in the actuator power line, not read by the
// firmware. Set a pin here to make the firmware see it too (NC switch to GND,
// internal pull-up: pressed or cable cut reads HIGH -> fault).
constexpr int8_t kEstop = -1;
constexpr bool   kEstopActiveHigh = true;

#if ACT_DRIVER == ACT_DRIVER_DFR0601
// DFRobot DFR0601 2x12 A motor driver (KiCad U3). Per channel:
//   PWM = speed (duty), INA/INB = direction: A=1 B=0 "+", A=0 B=1 "-", A=B=0 brake.
// "Actuator 1/2" are the PHYSICAL channels (M1/M2); which one tilts roll and which
// pitch is set by ACT_ROLL_CHANNEL in build_config.h after the jog test.
// As wired on the board (channels swapped relative to the KiCad sheet).
constexpr int8_t kAct1Pwm  = 26;   // PWM1
constexpr int8_t kAct1InA  = 5;    // INA1 (strapping pin, fine as an output after boot)
// INB1 -> GPIO4. GPIO4 must not also be tied to GND (the KiCad sheet draws it on GND):
// driving it high would short the pin. (-1 = INB on GND: "-" refused, no homing.)
constexpr int8_t kAct1InB  = 4;
// Encoders: as wired, actuator 1's encoder is on GPIO34/35 and actuator 2's on 32/33
// (jog test: driving actuator 1 moved the other channel's count).
constexpr int8_t kAct1EncA = 34;   // M1 ENC_A. Input-only, NO internal pull-up
constexpr int8_t kAct1EncB = 35;   // M1 ENC_B. Input-only, NO internal pull-up

constexpr int8_t kAct2Pwm  = 25;   // PWM2
constexpr int8_t kAct2InA  = 18;   // INA2
constexpr int8_t kAct2InB  = 19;   // INB2
constexpr int8_t kAct2EncA = 32;   // M2 ENC_A (internal pull-up enabled)
constexpr int8_t kAct2EncB = 33;   // M2 ENC_B (internal pull-up enabled)

#else  // ACT_DRIVER_IBT2: the old bench wiring (2x IBT-2 / BTS7960)
//   RPWM = PWM for the "+" direction, LPWM = PWM for "-", EN = R_EN and L_EN tied.
constexpr int8_t kAct1Rpwm = 25;
constexpr int8_t kAct1Lpwm = 26;
constexpr int8_t kAct1En   = 27;
constexpr int8_t kAct1EncA = 18;
constexpr int8_t kAct1EncB = 19;

constexpr int8_t kAct2Rpwm = 32;
constexpr int8_t kAct2Lpwm = 33;
constexpr int8_t kAct2En   = 14;
constexpr int8_t kAct2EncA = 34;
constexpr int8_t kAct2EncB = 35;
#endif

// IMU interrupt / data-ready (not used: the IMU is polled).
constexpr int8_t kImuInt = -1;

}  // namespace pins
