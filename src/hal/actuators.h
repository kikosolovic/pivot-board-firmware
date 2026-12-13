// Actuator layer: 2 self-locking linear actuators with Hall encoders, on a DFRobot
// DFR0601 dual H-bridge (or 2x IBT-2, ACT_DRIVER) (src/hal/actuators.cpp). Bring-up guide:
// docs/hardware_bringup.md.
//
// Two views of the same hardware:
//  - by AXIS (roll, pitch): what the control code uses. write(axis, u) with u > 0
//    tilting that axis positive, encoderCounts(axis) growing with positive tilt.
//    The mapping lives in build_config.h (ACT_ROLL_CHANNEL, ACT_*_DIR, ACT_ENC_SIGN).
//  - by CHANNEL (actuator 1, 2 = index 0, 1): the physical drivers, unmapped. Only
//    the jog / identification page uses it, to find out what that mapping is.
#pragma once

#include <stdint.h>

enum class Axis : uint8_t { kRoll = 0, kPitch = 1 };

// Actuator fault codes (ActuatorStatus::fault).
enum ActFault : uint8_t {
    kActOk = 0U,
    kActStall1 = 1U,        // actuator 1 driven above ACT_STALL_V with no encoder counts
    kActStall2 = 2U,
    kActHomeTimeout = 3U,   // homing did not finish within ACT_HOME_TIMEOUT_MS
    kActNoReverse = 4U,     // homing asked, but an actuator has no reverse pin (pins.h = -1)
    kActHomeEnc1 = 5U,      // homing: actuator 1 encoder gives no counts, or counts the wrong way
    kActHomeEnc2 = 6U,
};

struct ActuatorStatus {
    int32_t counts[2];      // per channel, ACT_ENC_SIGN applied ("+" drive counts up); 0 = centre once homed
    float volts[2];         // per channel, signed voltage being applied (+ = RPWM)
    bool homed;
    bool homing;
    uint8_t fault;          // ActFault
};

class IActuators {
public:
    virtual ~IActuators() = default;
    virtual bool begin() = 0;
    // Normalised command in [-1, 1] (ADRC u / Umax). 0 = stop (self-locking).
    virtual void write(Axis axis, float cmd) = 0;
    // Position along the axis, counts; grows with positive tilt.
    virtual int32_t encoderCounts(Axis axis) = 0;
    // Homing: call repeatedly (every sample tick) until it returns true. While it
    // runs, write() is ignored and the driver moves the actuators itself.
    virtual bool home() = 0;
    // False while the hardware is a stub (calibration sweep is skipped).
    virtual bool available() const = 0;

    // Physical channel (0 = actuator 1, 1 = actuator 2), normalised [-1, 1],
    // + = RPWM. No axis mapping. Jog / identification only.
    virtual void writeChannel(uint8_t /*ch*/, float /*cmd*/) {}
    virtual void status(ActuatorStatus* s) const { *s = ActuatorStatus{{0, 0}, {0.0F, 0.0F}, true, false, kActOk}; }
    virtual bool homing() const { return false; }
    // Abort homing now (outputs off). Without it a homing run keeps driving until
    // home() has not been called for a while.
    virtual void stopHoming() {}
    virtual uint8_t fault() const { return kActOk; }
    virtual void clearFault() {}
    // Take the current position as the centre (counts = 0) and mark homed.
    virtual void zeroHere() {}
    // Stall detection on/off (bench testing without working encoders). Default on.
    virtual void setStallCheck(bool /*on*/) {}
    virtual bool stallCheck() const { return true; }
    // Encoder limits per physical channel (counts, after zeroHere()), measured by the
    // bench homing sequence. While set, every drive is checked against them: a move
    // further out than min/max is refused, a move back inwards is allowed. They
    // replace the symmetric ACT_SOFT_LIMIT_COUNTS. clearLimits() goes back to those.
    virtual void setLimits(const int32_t /*min*/[2], const int32_t /*max*/[2]) {}
    virtual void clearLimits() {}
};

class StubActuators final : public IActuators {
public:
    bool begin() override { return true; }
    void write(Axis axis, float cmd) override { last_[static_cast<int>(axis)] = cmd; }
    int32_t encoderCounts(Axis) override { return 0; }
    bool home() override { return true; }
    bool available() const override { return false; }
    float lastCommand(Axis axis) const { return last_[static_cast<int>(axis)]; }
private:
    float last_[2] = {0.0F, 0.0F};
};

IActuators& boardActuators();

// Output stage between the controller and IActuators. Enforces:
//  - zero output unless enabled (op SM allows motion and no fault),
//  - an electronic speed limit (slew rate, report requirement),
//  - clamping to [-1, 1].
class ActuatorOutput {
public:
    explicit ActuatorOutput(IActuators& hw) : hw_(hw) {}
    void apply(bool enabled, float u_roll, float u_pitch, float dt_s);
    // Immediate zero (fault path): no ramp.
    void stopNow();
    float current(Axis a) const { return cur_[static_cast<int>(a)]; }
    bool moving() const;
private:
    IActuators& hw_;
    float cur_[2] = {0.0F, 0.0F};
};
