#pragma once
#include "planner.hpp"
#include <deque>

namespace onebot {

// Replay only as far as the change under test. After that, hand control
// back to the live predictor, which will see the new position and velocity.
class RetrySearch {
    static constexpr int window = 240;
    struct Sample {
        int tick;
        bool canPress;
        bool orb;
    };
    struct Attempt {
        int end;
        std::vector<int> edges;
        bool script;
    };

    Macro guide;
    std::deque<Sample> recent, samples;
    std::vector<Attempt> tried;
    std::vector<int> script;
    Cursor cursor;
    int anchor = 0, firstChange = 0, resume = 0;
    int stalled = 0, furthest = 0;
    bool reachedChange = false, handoff = false;

    // Keep only the last second of decisions, even on a very long level.
    // The part before this window is identical for all variants.
    void remember(std::vector<int> const& edges, int end, bool requested=false) {
        auto first = std::lower_bound(edges.begin(), edges.end(), anchor-window);
        tried.push_back({end, {first, edges.end()}, requested});
    }

    // Keep 'count' original edges and optionally insert a new edge.
    // Check both the requested and actually delivered inputs. A skipped
    // callback may have moved a press or release to a different tick.
    bool propose(std::size_t count, int edge, int until) {
        auto const& e = guide.edges;
        int old = count < e.size() ? e[count] : guide.ticks;
        int change = edge < 0 ? old : std::min(old, edge);
        if (change < std::max(0, guide.ticks-window) || change >= guide.ticks ||
            edge == old || (edge >= 0 && count && edge <= e[count-1])) return false;
        auto last = e.begin() + count;
        auto first = std::lower_bound(e.begin(), last, anchor-window);
        std::vector<int> tail(first,last);
        if (edge >= 0) tail.push_back(edge);
        for (auto const& prev : tried) {
            // A short script hands off to the predictor. Only the actual
            // trace tells us whether the button stayed down after handoff.
            if (prev.script && until>prev.end) continue;
            int end = std::min(until, prev.end);
            if (std::equal(tail.begin(), std::lower_bound(tail.begin(), tail.end(), end),
                           prev.edges.begin(), std::lower_bound(prev.edges.begin(), prev.edges.end(), end)))
                return false;
        }
        script.assign(e.begin(),last);
        if (edge >= 0) script.push_back(edge);
        firstChange = change;
        resume = until;
        return true;
    }

    bool choose() {
        auto const& e = guide.edges;
        bool tap = guide.kind == Kind::Tap;
        int duration = tap ? 1 : 5;
        // Use the ticks at which the game actually accepted commands.
        // For a delayed jump the original trace is already airborne, so
        // ground contact is only a constraint when moving it earlier.
        auto available = [&](int t, bool needContact) {
            if (t < 0 || t >= guide.ticks) return false;
            if (samples.empty()) return true;
            auto it = std::lower_bound(samples.begin(),samples.end(),t,
                [](Sample s,int tick){ return s.tick < tick; });
            return it != samples.end() && it->tick == t && (!needContact || it->canPress);
        };
        auto shift = [&](std::size_t i,int delta) {
            int t = e[i]+delta;
            if (!available(t, tap && delta<0)) return false;
            return propose(i,t,t+duration);
        };
        auto insert = [&](int t) {
            if (!available(t,tap)) return false;
            auto i = std::lower_bound(e.begin(),e.end(),t)-e.begin();
            // A long hold can span the whole search window. Release it
            // to give the predictor another chance to trigger a jump.
            if (tap && i%2 && t-e[i-1]<6) return false;
            return propose(i,t,t+duration);
        };

        // Move whole taps, but adjust each turn or hold/release separately
        // for the wave, ship, robot and dash. Also try a missing input
        // when the predictor saw no safe path at all.
        std::size_t n = e.size();
        if (tap && n && n%2==0) --n;
        std::size_t stride = tap ? 2 : 1;
        struct Probe { int shift, jumpLead, turnLead; };
        constexpr Probe probes[] = {
            {2,32,8}, {4,48,16}, {1,16,4}, {8,64,24}, {12,24,12}, {3,8,32},
            {6,40,2}, {16,56,20}, {24,4,6}, {5,72,40}, {10,12,10}, {20,88,14},
            {32,20,28}, {7,36,48}, {9,52,36}, {14,68,3}, {28,80,1}, {40,96,56}
        };
        bool distant = n && guide.ticks-e[n-1] > (tap ? 96 : 48);
        // A ground jump and an orb are separate presses. Probe actual
        // contact windows before spending the budget on unrelated shifts.
        if (tap && stalled%3!=0) {
            for (auto it=samples.rbegin();it!=samples.rend();) {
                if (!it->orb) { ++it; continue; }
                int last=it->tick, first=last;
                while (it!=samples.rend() && it->orb) { first=it->tick; ++it; }
                for (int t:{(first+last)/2,first,last,first+2,last-2})
                    if (first<=t && t<=last && insert(t)) return true;
            }
        }
        for (auto [d,jump,turn] : probes) {
            int t = guide.ticks-(tap ? jump : turn);
            if (distant && insert(t)) return true;
            if (n && (shift(n-1,-d) || shift(n-1,d))) return true;
            if (!distant && insert(t)) return true;
            // A narrow ledge can give the cube a second jump for just
            // one step. Vary takeoff AND hold through the landing so GD
            // jumps at first contact, even between two command callbacks.
            if (tap && n && !distant && guide.ticks-e[n-1]>=24 && d<=16) {
                int down=e[n-1];
                if (d==2 && n<e.size() && propose(n,-1,guide.ticks)) return true;
                if (available(down-d,true) && propose(n-1,down-d,guide.ticks)) return true;
                if (available(down+d,false) && propose(n-1,down+d,guide.ticks)) return true;
            }
            // Also try starting a full jump earlier to land on a step.
            if (tap && n && !distant && (d==2 || d==4 || d==8 || d==12)) {
                int down=e[n-1], approach=down-92+d;
                if (available(approach,true) && propose(n-1,approach,down+16)) return true;
            }
            if (d==1 && n && propose(n-1,-1,e[n-1]+12)) return true;
            if (n>stride && (shift(n-1-stride,-d) || shift(n-1-stride,d))) return true;
        }
        // Short landing and orb windows may fall between the coarse probes.
        for (auto it=samples.rbegin(); it!=samples.rend(); ++it)
            if (it->canPress && insert(it->tick)) return true;
        return false;
    }

public:
    static constexpr int maxStalled = 32;
    int attempts = 0;

    void start(Macro const& saved) {
        *this = {};
        if (!saved.ticks || saved.complete) return;
        guide = saved;
        anchor = guide.ticks;
        remember(guide.edges,guide.ticks);
        choose();
    }
    void restart() {
        ++attempts;
        cursor = {};
        reachedChange = handoff = false;
        recent.clear();
    }
    std::optional<bool> command(int tick, bool canPress, bool orb=false) {
        while (!recent.empty() && recent.front().tick <= tick-window) recent.pop_front();
        recent.push_back({tick,canPress || orb,orb});
        if (handoff || (tick >= resume && cursor.next == script.size())) return {};
        cursor.advance(script,tick,[](bool){});
        if (!reachedChange && tick >= firstChange) {
            reachedChange = true;
            // A press moved earlier can land right back on the original
            // press when the callback skips over it. In that case skip the
            // original input for one callback, then replan from live data.
            if (tick > firstChange && tick < guide.ticks) {
                auto count = std::upper_bound(guide.edges.begin(),guide.edges.end(),tick)-guide.edges.begin();
                if (cursor.held == bool(count%2)) {
                    handoff = true;
                    return !cursor.held;
                }
            }
        }
        return cursor.held;
    }
    bool retry(Macro const& run) {
        if (run.complete || run.ticks <= 0 || run.ticks >= limit) return false;
        // If a stored prefix itself no longer works, repair the earlier
        // death locally. The on-disk best is managed independently.
        bool early = run.ticks <= firstChange;
        // The working guide can move backwards. Only reset the retry
        // budget for new progress in this session, never for a recovery.
        if (!furthest || run.ticks >= furthest+12) {
            furthest = run.ticks;
            stalled = 0;
        }
        if (!anchor || early || run.ticks >= anchor+12) {
            tried.clear();
            anchor = run.ticks;
        } else if (resume) remember(script,resume,true);
        remember(run.edges,run.ticks);
        if (early || run.ticks > guide.ticks) {
            guide = run;
            samples = recent;
        } else if (samples.empty() || (!recent.empty() && recent.back().tick > samples.back().tick)) {
            // ONEBOT1 files have no callback/contact trace. Recover the
            // cadence on the first retry. After the input changed, contacts
            // belong to a different path, so don't rule out a jump there.
            samples = recent;
            for (auto& sample : samples)
                if (sample.tick >= firstChange) sample.canPress = true;
        }
        if (++stalled >= maxStalled) return false;
        return choose();
    }
};
}
