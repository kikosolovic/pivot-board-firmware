// UDP live stream (spec 7.3): LIVE_SAMPLES_PER_PACKET samples per datagram
// (5 -> 200 B every 50 ms). Keep it at 1 until the server's udp.py accepts
// count 1..N; it currently drops anything that is not exactly 56 B.
#pragma once

#include <stdint.h>

#include "build_config.h"
#include "telemetry/ring_buffer.h"

namespace udp_live {

void begin();
// Re-resolves the server address (call after Wi-Fi/gateway reconnect).
void resolve();
// Adds one packed sample; sends when the packet is full. send=false (stream off
// or offline) just discards the partial packet.
void add(const uint8_t packed[SampleRing::kSampleBytes], uint32_t boot_id, bool send);
uint32_t packetsSent();

}  // namespace udp_live
