// HMAC-SHA256. On the ESP32 this is mbedTLS (hardware SHA); on the host a small
// portable implementation is used so codec tests run without mbedTLS.
#pragma once

#include <stddef.h>
#include <stdint.h>

class HmacSha256 {
public:
    static constexpr size_t kDigestLen = 32U;

    HmacSha256();
    ~HmacSha256();
    HmacSha256(const HmacSha256&) = delete;
    HmacSha256& operator=(const HmacSha256&) = delete;

    void begin(const uint8_t* key, size_t key_len);
    void update(const uint8_t* data, size_t len);
    void finish(uint8_t out[kDigestLen]);

private:
    // Opaque storage big enough for either backend's context.
    alignas(8) uint8_t storage_[400];
};

// Constant-time compare.
inline bool constTimeEqual(const uint8_t* a, const uint8_t* b, size_t len) {
    uint8_t diff = 0U;
    for (size_t i = 0U; i < len; ++i) { diff = static_cast<uint8_t>(diff | (a[i] ^ b[i])); }
    return diff == 0U;
}

// Plain SHA-256 (OTA image verification).
class Sha256 {
public:
    static constexpr size_t kDigestLen = 32U;
    Sha256();
    ~Sha256();
    Sha256(const Sha256&) = delete;
    Sha256& operator=(const Sha256&) = delete;
    void begin();
    void update(const uint8_t* data, size_t len);
    void finish(uint8_t out[kDigestLen]);
private:
    alignas(8) uint8_t storage_[256];
};
