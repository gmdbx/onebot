#pragma once
#include <cstdio>
#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <utility>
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
    int lastSent = -1;
    template<class Emit>
    void advance(std::vector<int> const& edges, int tick, Emit emit) {
        // A delayed callback must not deliver down + up in one physics step.
        if (tick > lastSent && next < edges.size() && edges[next] <= tick) {
            lastSent = tick;
            ++next;
            held = !held;
            emit(held);
        }
    }
};


// Recording is independent of steering. A failed run cannot affect the
// controller, and a shorter recording never overwrites a better save.
inline bool improve(Macro& best, Macro const& run) {
    if (run.ticks <= 0 || run.ticks > limit || best.complete ||
        (!run.complete && run.ticks <= best.ticks)) return false;
    best = run;
    return true;
}
}
