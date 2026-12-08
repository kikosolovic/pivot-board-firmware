// Buffer of EVENT payloads that survive a reconnect (spec 7.6).
//
// There is no EVENT_ACK frame (yet). Instead an event counts as delivered once
// the server ACKs a BATCH that was written to the same TCP connection AFTER the
// event: the server reads frames in order, so it has read the event by then.
// On disconnect every unconfirmed event is marked unsent and goes out again
// after HELLO. Duplicates are possible; (t_us, event) identifies one.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "build_config.h"

struct EventRecord {
    uint8_t len;
    uint8_t data[EVENT_MAX_PAYLOAD];
};

class EventBuffer {
public:
    // Adds an event; on overflow drops the oldest and returns true.
    bool push(const EventRecord& ev);

    // Oldest event not yet written on the current connection, or nullptr.
    const EventRecord* nextUnsent(size_t* handle) const;
    void markSent(size_t handle);

    // A BATCH ending at last_seq was written after all currently-sent events.
    void onBatchSent(uint32_t last_seq);
    // Server ACKed up to seq: drop events confirmed by a batch <= seq.
    void onAck(uint32_t seq);
    // Connection lost: everything unconfirmed goes out again next time.
    void onDisconnect();

    size_t size() const { return count_; }
    uint32_t dropped() const { return dropped_; }

private:
    struct Entry {
        EventRecord ev;
        bool sent;
        bool has_confirm;
        uint32_t confirm_seq;
    };
    Entry& at(size_t logical) { return entries_[(head_ + logical) % EVENT_BUFFER_ENTRIES]; }
    const Entry& at(size_t logical) const { return entries_[(head_ + logical) % EVENT_BUFFER_ENTRIES]; }

    Entry entries_[EVENT_BUFFER_ENTRIES] = {};
    size_t head_ = 0U;
    size_t count_ = 0U;
    uint32_t dropped_ = 0U;
};
