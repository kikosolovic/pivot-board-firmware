#include <string.h>
#include <unity.h>

#include "app/event_builder.h"
#include "telemetry/event_buffer.h"
#include "telemetry/packet_codec.h"
#include "telemetry/ring_buffer.h"

namespace {
constexpr size_t kBlock = 4;
uint8_t b0[kBlock * 36];
uint8_t b1[kBlock * 36];
uint8_t b2[kBlock * 36];
uint8_t* blocks[3] = {b0, b1, b2};

void pushSeq(SampleRing& r, uint32_t seq) {
    wire::Sample s{};
    s.seq = seq;
    uint8_t p[36];
    codec::packSample(s, p);
    r.push(p);
}

uint32_t seqOf(const uint8_t* p) { return codec::getU32(&p[8]); }

// Collects the seqs returned by peekAfter, in order.
size_t collect(const SampleRing& r, int64_t after, size_t max, uint32_t* out, uint32_t* last) {
    SampleRing::Span spans[SampleRing::kMaxSpans];
    size_t ns = 0;
    const size_t n = r.peekAfter(after, max, spans, &ns, last);
    size_t k = 0;
    for (size_t i = 0; i < ns; ++i) {
        for (size_t j = 0; j < spans[i].count; ++j) { out[k++] = seqOf(&spans[i].data[j * 36]); }
    }
    TEST_ASSERT_EQUAL_UINT32(n, k);
    return n;
}
}  // namespace

void setUp() {}
void tearDown() {}

void test_push_peek_across_blocks() {
    SampleRing r(blocks, 3, kBlock);
    TEST_ASSERT_EQUAL_UINT32(12, r.capacity());
    for (uint32_t s = 0; s < 10; ++s) { pushSeq(r, s); }
    uint32_t seqs[16];
    uint32_t last = 0;
    TEST_ASSERT_EQUAL_UINT32(10, collect(r, -1, 100, seqs, &last));
    for (uint32_t i = 0; i < 10; ++i) { TEST_ASSERT_EQUAL_UINT32(i, seqs[i]); }
    TEST_ASSERT_EQUAL_UINT32(9, last);
    TEST_ASSERT_EQUAL_UINT32(3, collect(r, 6, 100, seqs, &last));
    TEST_ASSERT_EQUAL_UINT32(7, seqs[0]);
    TEST_ASSERT_EQUAL_UINT32(4, collect(r, 1, 4, seqs, &last));
    TEST_ASSERT_EQUAL_UINT32(5, last);
}

void test_overflow_overwrites_oldest_and_wraps() {
    SampleRing r(blocks, 3, kBlock);
    for (uint32_t s = 0; s < 20; ++s) { pushSeq(r, s); }
    TEST_ASSERT_EQUAL_UINT32(12, r.size());
    TEST_ASSERT_EQUAL_UINT32(8, r.oldestSeq());
    TEST_ASSERT_EQUAL_UINT32(19, r.newestSeq());
    TEST_ASSERT_EQUAL_UINT32(8, r.overflows());
    uint32_t seqs[16];
    uint32_t last = 0;
    TEST_ASSERT_EQUAL_UINT32(12, collect(r, -1, 100, seqs, &last));
    for (uint32_t i = 0; i < 12; ++i) { TEST_ASSERT_EQUAL_UINT32(8 + i, seqs[i]); }
}

void test_ack_frees_and_gaps_are_fine() {
    SampleRing r(blocks, 3, kBlock);
    const uint32_t seqs_in[] = {0, 1, 2, 5, 6, 9};  // gaps = dropped samples
    for (uint32_t s : seqs_in) { pushSeq(r, s); }
    r.ack(5);
    TEST_ASSERT_EQUAL_UINT32(2, r.size());
    TEST_ASSERT_EQUAL_UINT32(6, r.oldestSeq());
    uint32_t seqs[16];
    uint32_t last = 0;
    TEST_ASSERT_EQUAL_UINT32(1, collect(r, 7, 100, seqs, &last));
    TEST_ASSERT_EQUAL_UINT32(9, seqs[0]);
    TEST_ASSERT_EQUAL_UINT32(0, collect(r, 9, 100, seqs, &last));
}

void test_event_buffer_confirm_by_batch_ack() {
    EventBuffer eb;
    eb.push(evt::fault(1, 1, 1));
    eb.push(evt::fault(2, 2, 2));
    size_t h = 0;
    const EventRecord* e = eb.nextUnsent(&h);
    TEST_ASSERT_NOT_NULL(e);
    eb.markSent(h);
    eb.onBatchSent(100);          // event 1 was written before the batch ending at seq 100
    e = eb.nextUnsent(&h);
    TEST_ASSERT_NOT_NULL(e);
    eb.markSent(h);               // event 2 written after it: not confirmed yet
    eb.onAck(100);
    TEST_ASSERT_EQUAL_UINT32(1, eb.size());
    eb.onDisconnect();            // event 2 must go out again
    e = eb.nextUnsent(&h);
    TEST_ASSERT_NOT_NULL(e);
    TEST_ASSERT_EQUAL_UINT64(2, codec::getU64(e->data));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_push_peek_across_blocks);
    RUN_TEST(test_overflow_overwrites_oldest_and_wraps);
    RUN_TEST(test_ack_frees_and_gaps_are_fine);
    RUN_TEST(test_event_buffer_confirm_by_batch_ack);
    return UNITY_END();
}
