#pragma once
#include <cstdio>
#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace onebot {
constexpr int limit = 240 * 60 * 60;
enum class Kind { Tap, Hold, Flight };

// Each edge toggles the jump button. The initial state is always released.
struct Macro {
    int ticks = 0;
    bool complete = false;
    Kind kind = Kind::Tap;
    std::vector<int> edges;

    std::string encode() const {
        std::ostringstream s;
        s << "ONEBOT1 240 " << ticks << ' ' << complete << ' ' << int(kind) << '\n';
        for (auto t : edges) s << t << '\n';
        return s.str();
    }

    static std::optional<Macro> decode(std::string const& data) {
        std::istringstream s(data);
        Macro m;
        std::string magic;
        int rate, k;
        if (!(s >> magic >> rate >> m.ticks >> m.complete >> k) ||
            magic != "ONEBOT1" || rate != 240 || m.ticks < 1 ||
            m.ticks > limit || k < 0 || k > 2) return {};
        m.kind = Kind(k);
        while ((s >> std::ws).peek() != EOF) {
            int t;
            if (!(s >> t) || t < 0 || t >= m.ticks ||
                (!m.edges.empty() && t <= m.edges.back())) return {};
            m.edges.push_back(t);
        }
        return m;
    }
};

struct Cursor {
    std::size_t next = 0;
    bool held = false;
    template<class Emit>
    void advance(std::vector<int> const& edges, int tick, Emit emit) {
        while (next < edges.size() && edges[next] <= tick) {
            ++next;
            held = !held;
            emit(held);
        }
    }
};

class Planner {
    std::mt19937 rng;
    unsigned misses = 0;
    int sample(int low, int high) {
        return std::uniform_int_distribution<int>(low, high)(rng);
    }

public:
    Macro best;
    std::vector<int> trial;
    explicit Planner(unsigned seed = 42) : rng(seed) {}

    void plan() {
        trial = best.edges;
        if (!best.ticks || best.complete) return;
        // First try common take-off distances, then search a wider window.
        constexpr std::array leads{42, 26, 58, 15, 72, 34, 50, 7, 86, 20, 64, 100};
        int lead = misses < leads.size() ? leads[misses] :
            sample(1, std::min(720, 110 + int(std::min(misses, 100u)) * 6));
        if (best.kind == Kind::Flight && misses < leads.size()) lead = lead / 2 + 1;
        int start = std::max(0, best.ticks - lead);
        // Keep the successful prefix, including the button state at the cut.
        trial.erase(std::lower_bound(trial.begin(), trial.end(), start), trial.end());
        bool down = (trial.size() % 2) != 0;
        if (misses >= leads.size() && misses % 5 == 0) return; // delete a bad jump
        int count = misses < leads.size() ? 1 : sample(1, 4);
        for (int i = 0; i < count && start < limit; ++i) {
            if (down) {
                trial.push_back(start);
                down = false;
                if (misses < leads.size()) break;
                start += sample(2, 28);
                if (start >= limit) break;
            }
            trial.push_back(start);
            int length = best.kind == Kind::Tap ? 5 : best.kind == Kind::Hold ? 54 : 38;
            if (misses >= leads.size()) length = sample(2, 95);
            start += length;
            if (start < limit) trial.push_back(start);
            start += sample(4, 60);
        }
    }

    bool finish(int ticks, Kind kind, bool won) {
        if (ticks <= 0 || ticks > limit || best.complete) return false;
        if (!won && ticks <= best.ticks) {
            ++misses;
            return false;
        }
        best.ticks = ticks;
        best.complete = won;
        best.kind = kind;
        best.edges.assign(trial.begin(), std::lower_bound(trial.begin(), trial.end(), ticks));
        misses = 0;
        return true;
    }
};
}
