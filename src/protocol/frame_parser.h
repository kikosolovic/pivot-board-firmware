// Incremental parser for the gateway's u32 length | u8 type | payload frames.
// Pure logic: feed bytes as they arrive, poll complete frames.
#pragma once

#include <stddef.h>
#include <stdint.h>

class FrameParser {
public:
    enum class Result { kNeedMore, kFrame, kError };

    FrameParser(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap) {}

    // Consumes bytes from data; returns how many were used. Stops after one
    // complete frame (kFrame) so the caller can handle it before feeding more.
    size_t feed(const uint8_t* data, size_t len, Result* result);

    uint8_t type() const { return buf_[0]; }
    const uint8_t* payload() const { return &buf_[1]; }
    size_t payloadLen() const { return (want_ > 0U) ? (want_ - 1U) : 0U; }

    // Call after handling a frame (or an error) to start the next one.
    void reset() { hdr_used_ = 0U; want_ = 0U; used_ = 0U; skipping_ = false; }

private:
    uint8_t* buf_;
    size_t cap_;
    uint8_t hdr_[4] = {0, 0, 0, 0};
    size_t hdr_used_ = 0U;
    size_t want_ = 0U;      // type + payload bytes of current frame
    size_t used_ = 0U;
    bool skipping_ = false; // oversized frame: discard its body, report error at end
};
