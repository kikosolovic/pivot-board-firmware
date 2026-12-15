// UDP LIVE (wire v2): LIVE_SAMPLES_PER_PACKET (5) samples per datagram while the
// server has stream_on.
//   secure: header (12 B) | counter u32 | AES-256-GCM(samples) | GCM tag (16 B)
//           key = STATE's live key, nonce = device_id | boot_id | counter, AAD = header + counter
//   plain:  header | samples | HMAC tag (8 B, token), HELLO flag BENCH
#pragma once

#include <stdint.h>

#include "build_config.h"
#include "telemetry/ring_buffer.h"

namespace udp_live {

void begin();
// Re-resolves the server address (call after (re)registering).
void resolve();
// Secure mode: the live key from STATE (nullptr = none). A new key restarts the counter.
void setKey(const uint8_t* key32);
// Adds one packed sample; sends when the packet is full. send=false (stream off,
// offline) just drops the partial packet.
void add(const uint8_t packed[SampleRing::kSampleBytes], uint32_t boot_id, bool send, bool secure);
uint32_t packetsSent();

}  // namespace udp_live
