#include "net/udp_live.h"

#include <NetworkUdp.h>
#include <WiFi.h>
#include <string.h>

#include "storage/config_store.h"
#include "telemetry/packet_codec.h"
#include "util/log.h"

static_assert((LIVE_SAMPLES_PER_PACKET >= 1) && (LIVE_SAMPLES_PER_PACKET <= 40), "LIVE_SAMPLES_PER_PACKET range");

namespace udp_live {
namespace {
constexpr const char* TAG = "udp";
NetworkUDP g_udp;
IPAddress g_ip;
bool g_resolved = false;
uint8_t g_samples[LIVE_SAMPLES_PER_PACKET * SampleRing::kSampleBytes];
uint8_t g_packet[wire::messageSize(LIVE_SAMPLES_PER_PACKET)];
uint32_t g_count = 0U;
uint32_t g_sent = 0U;
}  // namespace

void begin() { (void)g_udp.begin(0); }

void resolve() {
    const PivotConfig cfg = config_store::get();
    g_resolved = (cfg.server_host[0] != '\0') && (WiFi.hostByName(cfg.server_host, g_ip) == 1);
    if (!g_resolved) { LOGW(TAG, "could not resolve %s", cfg.server_host); }
}

void add(const uint8_t packed[SampleRing::kSampleBytes], uint32_t boot_id, bool send) {
    if (!send) {
        g_count = 0U;
        return;
    }
    memcpy(&g_samples[g_count * SampleRing::kSampleBytes], packed, SampleRing::kSampleBytes);
    ++g_count;
    if (g_count < LIVE_SAMPLES_PER_PACKET) { return; }
    g_count = 0U;
    if (!g_resolved) { return; }

    const PivotConfig cfg = config_store::get();
    const size_t len = codec::encodeMessage(reinterpret_cast<const uint8_t*>(cfg.device_token),
                                            strlen(cfg.device_token), wire::kMsgLive, cfg.device_id, boot_id,
                                            g_samples, static_cast<uint16_t>(LIVE_SAMPLES_PER_PACKET),
                                            g_packet, sizeof(g_packet));
    if (len == 0U) { return; }
    if (g_udp.beginPacket(g_ip, cfg.udp_port) == 1) {
        (void)g_udp.write(g_packet, len);
        if (g_udp.endPacket() == 1) { ++g_sent; }
    }
}

uint32_t packetsSent() { return g_sent; }

}  // namespace udp_live
