// Minimal NAU7802 24-bit ADC driver (Adafruit 4538). Register-level, no waits
// inside read paths: the control loop only checks data-ready and reads.
#pragma once

#include <Wire.h>
#include <stdint.h>

class Nau7802 {
public:
    explicit Nau7802(TwoWire& wire) : wire_(wire) {}

    // Reset, power up, LDO 3.3 V, gain 128, 320 SPS, AFE calibration.
    // Blocking (a few hundred ms): call only at boot / self-test.
    bool begin();

    bool dataReady();
    // Reads the 24-bit conversion (sign-extended). Call after dataReady().
    bool readRaw(int32_t* counts);

private:
    bool writeReg(uint8_t reg, uint8_t val);
    bool readReg(uint8_t reg, uint8_t* val);
    bool setBits(uint8_t reg, uint8_t mask, uint8_t val);

    TwoWire& wire_;
};
