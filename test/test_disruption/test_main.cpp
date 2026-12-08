// Disruption generator: bounds, ramp, clamp, pause (spec 10).
#include <math.h>
#include <unity.h>

#include "control/disruption_gen.h"

namespace {
const DisruptionProfile kProf{5.0F, 500U, 1000U, 200U, 400U, 250U};
constexpr uint32_t kDt = 10U;
}  // namespace

void setUp() {}
void tearDown() {}

void test_offsets_within_bounds_and_events_pair() {
    DisruptionGenerator g;
    g.setProfile(kProf);
    g.setTiltModel(0.0F, 200.0F, 3.0F);  // tilt clamp disabled
    XorShift32 rng(1234);
    g.reset(rng);
    int starts = 0;
    int ends = 0;
    uint32_t open_id = 0;
    for (int i = 0; i < 20000; ++i) {
        DisruptionGenerator::TickOut o;
        g.tick(kDt, rng, false, &o);
        for (int c = 0; c < 4; ++c) { TEST_ASSERT_TRUE(fabsf(o.offset_pct[c]) <= kProf.max_pct + 1e-4F); }
        if (o.started) {
            ++starts;
            TEST_ASSERT_EQUAL_UINT32(0, open_id);
            open_id = o.id;
            TEST_ASSERT_TRUE((o.duration_ms >= kProf.min_ms) && (o.duration_ms <= kProf.max_ms));
        }
        if (o.ended) {
            ++ends;
            TEST_ASSERT_EQUAL_UINT32(open_id, o.id);
            open_id = 0;
        }
    }
    TEST_ASSERT_TRUE(starts > 50);
    TEST_ASSERT_TRUE((starts - ends) <= 1);
}

void test_ramp_is_slew_limited() {
    DisruptionGenerator g;
    g.setProfile(kProf);
    g.setTiltModel(0.0F, 200.0F, 3.0F);
    XorShift32 rng(99);
    g.reset(rng);
    const float max_step = kProf.max_pct * kDt / kProf.ramp_ms + 1e-4F;
    float prev[4] = {0, 0, 0, 0};
    for (int i = 0; i < 5000; ++i) {
        DisruptionGenerator::TickOut o;
        g.tick(kDt, rng, (i % 700) > 600, &o);  // pause now and then too
        for (int c = 0; c < 4; ++c) {
            TEST_ASSERT_TRUE(fabsf(o.offset_pct[c] - prev[c]) <= max_step);
            prev[c] = o.offset_pct[c];
        }
    }
}

void test_tilt_clamp() {
    DisruptionGenerator g;
    DisruptionProfile p = kProf;
    p.max_pct = 40.0F;  // would ask for far more than 3 deg
    g.setProfile(p);
    g.setTiltModel(0.05F, 200.0F, 3.0F);
    XorShift32 rng(7);
    g.reset(rng);
    for (int i = 0; i < 20000; ++i) {
        DisruptionGenerator::TickOut o;
        g.tick(kDt, rng, false, &o);
        float tx = 0.0F;
        float ty = 0.0F;
        g.expectedTilt(o.offset_pct, &tx, &ty);
        TEST_ASSERT_TRUE(fabsf(tx) <= 3.0F + 1e-3F);
        TEST_ASSERT_TRUE(fabsf(ty) <= 3.0F + 1e-3F);
    }
}

void test_pause_ramps_to_zero_and_ends() {
    DisruptionGenerator g;
    g.setProfile(kProf);
    g.setTiltModel(0.0F, 200.0F, 3.0F);
    XorShift32 rng(5);
    g.reset(rng);
    DisruptionGenerator::TickOut o;
    bool started = false;
    for (int i = 0; (i < 1000) && !started; ++i) {
        g.tick(kDt, rng, false, &o);
        started = o.started;
    }
    TEST_ASSERT_TRUE(started);
    for (int i = 0; i < 10; ++i) { g.tick(kDt, rng, false, &o); }  // partway in
    bool ended = false;
    for (int i = 0; i < 100; ++i) {
        g.tick(kDt, rng, true, &o);
        ended = ended || o.ended;
    }
    TEST_ASSERT_TRUE(ended);
    for (int c = 0; c < 4; ++c) { TEST_ASSERT_EQUAL_FLOAT(0.0F, o.offset_pct[c]); }
    for (int i = 0; i < 1000; ++i) {  // stays at zero while paused
        g.tick(kDt, rng, true, &o);
        TEST_ASSERT_FALSE(o.started);
    }
}

void test_same_seed_replays() {
    DisruptionGenerator a;
    DisruptionGenerator b;
    a.setProfile(kProf);
    b.setProfile(kProf);
    XorShift32 ra(42);
    XorShift32 rb(42);
    a.reset(ra);
    b.reset(rb);
    for (int i = 0; i < 3000; ++i) {
        DisruptionGenerator::TickOut oa;
        DisruptionGenerator::TickOut ob;
        a.tick(kDt, ra, false, &oa);
        b.tick(kDt, rb, false, &ob);
        for (int c = 0; c < 4; ++c) { TEST_ASSERT_EQUAL_FLOAT(oa.offset_pct[c], ob.offset_pct[c]); }
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_offsets_within_bounds_and_events_pair);
    RUN_TEST(test_ramp_is_slew_limited);
    RUN_TEST(test_tilt_clamp);
    RUN_TEST(test_pause_ramps_to_zero_and_ends);
    RUN_TEST(test_same_seed_replays);
    return UNITY_END();
}
