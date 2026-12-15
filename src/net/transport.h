// Stream socket to the game server: plain TCP (bench mode) or TCP inside TLS
// (secure mode). The gateway client does not care which.
#pragma once

#include <stddef.h>
#include <stdint.h>

class ITransport {
public:
    virtual ~ITransport() = default;
    // tls_name: nullptr = plain TCP. Otherwise TLS, the server certificate checked
    // against the public CA roots built into ESP-IDF and against this name (SNI too),
    // while connecting to host (name or address).
    virtual bool connect(const char* host, uint16_t port, uint32_t timeout_ms, const char* tls_name) = 0;
    virtual bool connected() = 0;
    // Writes all bytes or returns false (connection then considered dead).
    virtual bool writeAll(const uint8_t* data, size_t len) = 0;
    // Non-blocking: returns bytes read (0 if none).
    virtual size_t readSome(uint8_t* buf, size_t max) = 0;
    virtual void close() = 0;
    virtual bool secure() const = 0;
    // Last connect error, for the page / log ("" if none).
    virtual const char* lastError() const = 0;
};

ITransport& serverTransport();
