// Outage ring buffer of already-packed 36 B samples (spec 8).
//
// Storage is supplied by the caller and allocated ONCE at boot. On the classic
// ESP32 a 108 KB static array does not fit in .bss (dram0 overflow), and one
// 108 KB heap block may not exist either, so the storage is split into equal
// blocks. Host tests pass a single small block. Not thread-safe: owned by
// net_task on core 0.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol/wire_format.h"

class SampleRing {
public:
    static constexpr size_t kSampleBytes = sizeof(wire::Sample);
    static constexpr size_t kMaxBlocks = 8U;
    static constexpr size_t kMaxSpans = kMaxBlocks + 1U;

    struct Span {
        const uint8_t* data;
        size_t count;   // samples
    };

    // blocks[i] each hold samples_per_block samples.
    SampleRing(uint8_t* const* blocks, size_t n_blocks, size_t samples_per_block);

    // Appends; on overflow overwrites the oldest sample and returns true.
    bool push(const uint8_t packed[kSampleBytes]);

    // Frees every sample with seq <= ack_seq.
    void ack(uint32_t ack_seq);

    // Up to max samples with seq > after_seq (after_seq < 0: from the oldest),
    // as contiguous spans (out must hold kMaxSpans). Returns total samples and
    // the number of spans used in *n_spans.
    size_t peekAfter(int64_t after_seq, size_t max, Span out[kMaxSpans], size_t* n_spans, uint32_t* last_seq) const;

    size_t size() const { return count_; }
    size_t capacity() const { return cap_; }
    bool empty() const { return count_ == 0U; }
    uint32_t oldestSeq() const;
    uint32_t newestSeq() const;
    uint32_t overflows() const { return overflows_; }
    void clear() { head_ = 0U; count_ = 0U; }

private:
    uint8_t* physPtr(size_t phys) const;
    uint32_t seqAt(size_t logical) const;     // logical 0 = oldest

    uint8_t* blocks_[kMaxBlocks];
    size_t n_blocks_;
    size_t spb_;
    size_t cap_;
    size_t head_;    // physical index of oldest
    size_t count_;
    uint32_t overflows_;
};
