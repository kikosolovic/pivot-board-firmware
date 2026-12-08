// 4x NAU7802 behind a TCA9548A mux. Order everywhere: FL, FR, BL, BR.
// Per poll(): switch the mux to each cell, read the result if one is ready.
// Never waits for a conversion.
#pragma once

#include <Wire.h>
#include <stdint.h>

struct LoadCellReading {
    int32_t raw[4];         // latest raw counts per cell
    float kg[4];            // (raw - tare) / scale
    float total_kg;
    bool fresh;             // every cell converted within LOAD_CELL_TIMEOUT_MS
    bool new_data[4];       // cell produced a new conversion during this poll
    bool saturated;
    uint8_t ok_mask;        // cells that initialised
};

class LoadCells {
public:
    explicit LoadCells(TwoWire& wire) : wire_(wire) {}

    // Blocking init of all cells (boot / self-test only). Returns the mask of
    // cells that came up; all four (0x0F) is required to pass self-test.
    uint8_t begin();

    void setCalibration(const float tare[4], const float scale[4]);

    void poll(uint32_t now_ms, LoadCellReading* out);

private:
    bool selectChannel(uint8_t ch);

    TwoWire& wire_;
    uint8_t ok_mask_ = 0U;
    int32_t raw_[4] = {0, 0, 0, 0};
    uint32_t last_ms_[4] = {0, 0, 0, 0};
    float tare_[4] = {0, 0, 0, 0};
    float scale_[4] = {1, 1, 1, 1};
};
