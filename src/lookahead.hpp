#pragma once
#include <algorithm>
#include <cmath>

namespace onebot {
// Relative coordinates: forward and against gravity are positive.
struct Lookahead {
    float speed;
    float half;
    float first = 10000.f;
    float last = -10000.f;
    float floorEnd = -10000.f;
    float landing = 10000.f;
    float highOrb = 10000.f;

    void orb(float ahead, float height) {
        if (ahead > 0.f && height > half + 20.f && height < (half < 12.f ? 70.f : 102.f))
            highOrb = std::min(highOrb, ahead);
    }

    void obstacle(float left, float right, float low, float high, bool solid) {
        if (right < -half || left > 200.f || high < -half - 2.f) return;
        if (solid && std::abs(high + half) <= 2.f) {
            if (left <= half) floorEnd = std::max(floorEnd, right);
            else landing = std::min(landing, left);
            return;
        }
        // Ignore the floor, overhead decoration and walls already behind us.
        if (high <= -half + 1.f || low >= half - 1.f || left < -half) return;
        float hit = solid ? left - half : (left + right) * .5f;
        if (hit > first + 76.f) return;
        if (hit < first - 76.f) last = -10000.f;
        first = std::min(first, hit);
        last = std::max(last, solid ? hit : right);
    }

    bool jump() const {
        // Centre the jump over a cluster. Long rows need a later take-off.
        float range = speed * (half < 12.f ? 84.f : 110.f);
        float lead = std::clamp(.46f * range - .45f * (last - first),
                                .22f * range, .43f * range);
        if (first <= lead) return true;
        if (first > range && highOrb <= range * .43f) return true;
        // A confirmed gap between two platforms at the same height.
        return floorEnd >= -half && floorEnd < .14f * range &&
               landing > floorEnd + 2.f * half && landing < .90f * range;
    }
};
}
