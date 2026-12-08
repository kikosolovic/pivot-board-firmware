// Stream socket behind an interface so plain TCP can later be swapped for TLS
// (NetworkClientSecure with a pinned CA) without touching the gateway client.
#pragma once

#include <stddef.h>
#include <stdint.h>

class ITransport {
public:
    virtual ~ITransport() = default;
    virtual bool connect(const char* host, uint16_t port, uint32_t timeout_ms) = 0;
    virtual bool connected() = 0;
    // Writes all bytes or returns false (connection then considered dead).
    virtual bool writeAll(const uint8_t* data, size_t len) = 0;
    // Non-blocking: returns bytes read (0 if none).
    virtual size_t readSome(uint8_t* buf, size_t max) = 0;
    virtual void close() = 0;
};

// Plain TCP (current decision: plain TCP + HMAC tags).
ITransport& tcpTransport();
