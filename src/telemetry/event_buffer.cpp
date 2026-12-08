#include "telemetry/event_buffer.h"

bool EventBuffer::push(const EventRecord& ev) {
    bool dropped = false;
    if (count_ == EVENT_BUFFER_ENTRIES) {
        head_ = (head_ + 1U) % EVENT_BUFFER_ENTRIES;
        --count_;
        ++dropped_;
        dropped = true;
    }
    Entry& e = entries_[(head_ + count_) % EVENT_BUFFER_ENTRIES];
    e.ev = ev;
    e.sent = false;
    e.has_confirm = false;
    e.confirm_seq = 0U;
    ++count_;
    return dropped;
}

const EventRecord* EventBuffer::nextUnsent(size_t* handle) const {
    for (size_t i = 0U; i < count_; ++i) {
        if (!at(i).sent) {
            *handle = i;
            return &at(i).ev;
        }
    }
    return nullptr;
}

void EventBuffer::markSent(size_t handle) {
    if (handle < count_) { at(handle).sent = true; }
}

void EventBuffer::onBatchSent(uint32_t last_seq) {
    for (size_t i = 0U; i < count_; ++i) {
        Entry& e = at(i);
        if (e.sent && !e.has_confirm) {
            e.has_confirm = true;
            e.confirm_seq = last_seq;
        }
    }
}

void EventBuffer::onAck(uint32_t seq) {
    // Confirmed events are always a prefix (they were sent in order).
    while ((count_ > 0U) && at(0U).has_confirm && (at(0U).confirm_seq <= seq)) {
        head_ = (head_ + 1U) % EVENT_BUFFER_ENTRIES;
        --count_;
    }
}

void EventBuffer::onDisconnect() {
    for (size_t i = 0U; i < count_; ++i) {
        at(i).sent = false;
        at(i).has_confirm = false;
    }
}
