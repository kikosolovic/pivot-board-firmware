// Pre-programmed motion patterns for the bench page ("Pre-programmed sequences").
// Header-only (no build_src_filter changes). Each pattern repeats forever and gives a
// target tilt as fractions of the homed range, physical frame:
//   x = right side down (+) / left side down (-), y = back down (+) / front down (-),
//   each in [-1, 1]; the caller scales them by the homed tilt of that side.
// Waypoint patterns move between points with a smooth (cosine) ease, then dwell.
#pragma once

#include <math.h>
#include <stdint.h>

namespace motion_pattern {

enum Type : uint8_t {
    kOff = 0,
    kLeftRightFrontBack = 1,   // left, right, centre, front, back, centre, repeat
    kCircle = 2,               // smooth circle around the centre
    kCorners = 3,              // the four corners in turn (FL, FR, BR, BL), dwelling at each
    kTypeCount = 4,
};

inline const char* name(uint8_t t) {
    switch (t) {
        case kLeftRightFrontBack: return "left-right, front-back";
        case kCircle: return "circle";
        case kCorners: return "corners";
        default: return "off";
    }
}

struct Point {
    float x, y;
};

class Pattern {
   public:
    // move_s: time for one waypoint move; dwell_s: pause at each waypoint;
    // circle_s: one lap of the circle.
    void configure(float move_s, float dwell_s, float circle_s) {
        move_s_ = move_s;
        dwell_s_ = dwell_s;
        circle_s_ = circle_s;
    }

    void start(uint8_t type) {
        type_ = (type < kTypeCount) ? type : kOff;
        t_ = 0.0F;
        idx_ = 0U;
        from_ = Point{0.0F, 0.0F};   // starts from level
        cur_ = from_;
        laps_ = 0U;
    }
    void stop() { start(kOff); }
    bool active() const { return type_ != kOff; }
    uint8_t type() const { return type_; }
    uint32_t laps() const { return laps_; }
    // Waypoint index (0-based) of the move in progress, for the status line.
    uint8_t step() const { return idx_; }

    // Advances by dt and returns the target (fractions, see above).
    Point update(float dt) {
        if (type_ == kOff) { return Point{0.0F, 0.0F}; }
        t_ += dt;
        if (type_ == kCircle) {
            // Ease the radius in over the first move so it does not jump off level.
            const float r = (t_ < move_s_) ? ease(t_ / move_s_) : 1.0F;
            const float ph = 2.0F * static_cast<float>(M_PI) * t_ / circle_s_;
            laps_ = static_cast<uint32_t>(t_ / circle_s_);
            cur_ = Point{r * sinf(ph), -r * cosf(ph)};   // starts toward the front, turns right
            return cur_;
        }
        const Point* wp = nullptr;
        uint8_t n = 0U;
        waypoints(&wp, &n);
        const float seg = move_s_ + dwell_s_;
        while (t_ >= seg) {   // next waypoint
            t_ -= seg;
            from_ = wp[idx_];
            idx_ = static_cast<uint8_t>((idx_ + 1U) % n);
            if (idx_ == 0U) { ++laps_; }
        }
        const Point& to = wp[idx_];
        const float k = (t_ < move_s_) ? ease(t_ / move_s_) : 1.0F;
        cur_ = Point{from_.x + ((to.x - from_.x) * k), from_.y + ((to.y - from_.y) * k)};
        return cur_;
    }

   private:
    static float ease(float u) { return 0.5F - (0.5F * cosf(static_cast<float>(M_PI) * u)); }

    void waypoints(const Point** wp, uint8_t* n) const {
        static constexpr Point kLrFb[6] = {{-1.0F, 0.0F}, {1.0F, 0.0F}, {0.0F, 0.0F},
                                           {0.0F, -1.0F}, {0.0F, 1.0F}, {0.0F, 0.0F}};
        // FL = left + front down, FR = right + front, BR = right + back, BL = left + back.
        static constexpr Point kCorner[4] = {{-1.0F, -1.0F}, {1.0F, -1.0F}, {1.0F, 1.0F}, {-1.0F, 1.0F}};
        if (type_ == kCorners) {
            *wp = kCorner;
            *n = 4U;
        } else {
            *wp = kLrFb;
            *n = 6U;
        }
    }

    uint8_t type_ = kOff;
    float t_ = 0.0F;
    uint8_t idx_ = 0U;
    Point from_{0.0F, 0.0F};
    Point cur_{0.0F, 0.0F};
    uint32_t laps_ = 0U;
    float move_s_ = 3.0F;
    float dwell_s_ = 1.5F;
    float circle_s_ = 16.0F;
};

}  // namespace motion_pattern
