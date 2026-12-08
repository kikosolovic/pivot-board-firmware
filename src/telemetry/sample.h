// The packed 36 B telemetry sample and helpers to fill it.
#pragma once

#include <math.h>
#include <stdint.h>

#include "protocol/wire_format.h"

using Sample = wire::Sample;

// Degrees -> int16 in 0.01 deg steps, matching the Python encoder:
// round(deg * 100) with round-half-to-even, clamped to int16. NaN -> 0.
inline int16_t angleToWire(float deg) {
    if (isnan(deg)) { return 0; }
    const float scaled = deg * 100.0F;
    if (scaled >= 32767.0F) { return 32767; }
    if (scaled <= -32768.0F) { return -32768; }
    // nearbyintf uses the current rounding mode, which is round-to-nearest-even
    // by default on both the ESP32 and the host.
    return static_cast<int16_t>(nearbyintf(scaled));
}

inline float angleFromWire(int16_t v) { return static_cast<float>(v) / 100.0F; }
