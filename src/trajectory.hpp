#pragma once
#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <vector>

namespace onebot {
// Forward is positive X, against gravity is positive Y. All distances are
// in GD units, relative to the player at the start of this prediction.
struct Barrier {
    float left, right, low, high;
    enum Shape { Box, Disc, Floor, Ceiling } shape = Box;
    float startY = 0, endY = 0;
    bool solid = false;

    // Vertical band occupied at x, expanded for the player's half-width.
    bool band(float x, float half, float& bottom, float& top) const {
        if (x + half < left || x - half > right) return false;
        bottom = low;
        top = high;
        if (shape == Disc) {
            float radius = (right-left)*.5f;
            float dx = std::max(0.f,std::abs(x-(left+right)*.5f)-half);
            float dy = std::sqrt(std::max(0.f,radius*radius-dx*dx));
            bottom = (low+high)*.5f-dy;
            top = (low+high)*.5f+dy;
        } else if (shape != Box && right > left) {
            bool plus = (endY > startY) == (shape == Floor);
            float u = std::clamp(((plus ? x+half : x-half)-left)/(right-left),0.f,1.f);
            float edge = startY + u*(endY-startY);
            if (shape == Floor) top = edge;
            else bottom = edge;
        }
        return true;
    }
};

struct FlightPlan {
    static constexpr int limit=128;
    std::bitset<limit> inputs;
    int steps = 0;
    bool held(int step) const {
        return step >= 0 && step < steps && inputs[step];
    }
};

// For constant wave speed every path reaches one of t+1 heights after
// t ticks. Keep the cheapest path per height AND incoming direction.
// Only the current and previous rows need to be kept.
struct WaveForecast {
    static constexpr int horizon = FlightPlan::limit;
    static constexpr float inf = 1e9f;
    struct State {
        float cost;
        std::bitset<horizon> inputs;
    };
    using Row = std::array<std::array<State,2>,horizon+1>;
    Row rows[2];
    std::vector<Barrier> walls;

    FlightPlan predict(float speed, bool mini, bool held, float margin = 0.f) {
        if (!(speed > .35f && speed <= 3.f) || walls.empty()) return {};
        float dy = speed*(mini ? 2.f : 1.f);
        float half = std::max(1.f,(mini ? 3.f : 5.f)+margin);
        auto& root = rows[0][0];
        root[held] = {0,0};
        root[!held] = {inf,0};
        FlightPlan best;
        for (int t=1; t<=horizon; ++t) {
            auto& prev = rows[(t-1)&1];
            auto& next = rows[t&1];
            // Rasterize each obstacle only over nearby reachable heights.
            float space[horizon+1];
            std::fill_n(space,t+1,18.f);
            float base = -t*dy, stride = 2*dy;
            for (auto const& b : walls) {
                float lo,hi;
                if (!b.band(speed*t,half,lo,hi)) continue;
                lo -= half;
                hi += half;
                if (!std::isfinite(lo) || !std::isfinite(hi) || hi < lo) continue;
                int a = int(std::clamp((lo-18-base)/stride,0.f,float(t)));
                int z = int(std::clamp((hi+18-base)/stride+1.f,0.f,float(t)));
                for (int i=a; i<=z; ++i) {
                    float y = base+stride*i;
                    space[i] = std::min(space[i],std::max(lo-y,y-hi));
                }
            }
            float winner = inf;
            for (int i=0; i<=t; ++i) {
                next[i][0] = next[i][1] = {inf,0};
                if (space[i] <= 0.f) continue;
                float y = base+stride*i;
                float clearance = 18.f-space[i];
                float penalty = clearance*clearance*.006f + std::abs(y)*.001f;
                for (int d=0; d<2; ++d) {
                    if (i<d || i-d>=t) continue;
                    auto const& parents = prev[i-d];
                    bool change = parents[!d].cost+3.f < parents[d].cost;
                    auto s = parents[change ? !d : d];
                    if (s.cost >= inf) continue;
                    s.cost += penalty + (change ? 3.f : 0.f);
                    if (d) s.inputs[t-1] = true;
                    next[i][d] = s;
                    float score = s.cost + std::abs(y)*.021f;
                    if (score < winner) {
                        winner = score;
                        best = {s.inputs,t};
                    }
                }
            }
            if (winner == inf) break;
        }
        return best;
    }
};
}
