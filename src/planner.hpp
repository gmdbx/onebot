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
#include <unordered_set>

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

struct Contact {
    int id, first, last;
    bool dash;
    int press = -1;
    bool consumed = false;
};

class Planner {
    std::mt19937 rng;
    std::unordered_set<std::uint64_t> tried;
    std::vector<Contact> contacts, guide;
    int anchor = 0;
    int autoFrom = 0;
    int jumpAfter = 0;
    int ignoreId = -1;
    int ignoreUntil = -1;
    int nextOrb = -1;
    int nextDelay = 2;
    bool observed = false;

    int sample(int low, int high) {
        return std::uniform_int_distribution<int>(low, high)(rng);
    }
    static std::uint64_t signature(std::vector<int> const& edges) {
        std::uint64_t h = 14695981039346656037ull;
        for (auto t : edges) h = (h ^ unsigned(t)) * 1099511628211ull;
        return h;
    }
    void tap(int tick, int length) {
        if (tick >= limit) return;
        trial.push_back(tick);
        if (tick + length < limit) trial.push_back(tick + length);
    }
    // Preserve all earlier inputs, including the jump that reached the orb.
    void prefix(int cut) {
        trial.assign(best.edges.begin(), std::lower_bound(best.edges.begin(), best.edges.end(), cut));
        if (trial.size() % 2) trial.push_back(cut);
        ignoreId = ignoreUntil = nextOrb = -1;
        nextDelay = 2;
        jumpAfter = 0;
        autoFrom = cut;
    }
    bool fresh() {
        auto key = signature(trial);
        if (ignoreId != -1) key ^= (std::uint64_t(unsigned(ignoreId)) + 1) * 0x9e3779b97f4a7c15ull;
        if (nextOrb != -1) key ^= (std::uint64_t(unsigned(nextOrb)) + 1) * 131 + nextDelay;
        if (trial == best.edges && ignoreId == -1) return false;
        return tried.insert(key).second;
    }
    bool changeOrb(Contact const& c, int delay, int hold = 0, int follow = -1) {
        prefix(c.first);
        if (follow >= 0) {
            nextOrb = guide.back().id;
            nextDelay = follow;
        }
        ignoreId = c.id;
        ignoreUntil = std::max(c.last, c.first + 45);
        if (delay < 0) {
            // Do not immediately replace a skipped ground orb with a jump.
            jumpAfter = c.last + 2;
        } else {
            int t = c.first + delay;
            if (!trial.empty()) t = std::max(t, trial.back() + 1);
            if (t >= best.ticks || (t == c.press && !hold && nextOrb == -1)) return false;
            tap(t, hold ? hold : (c.dash ? 54 : 4));
            autoFrom = t + 1;
        }
        return fresh();
    }
    bool changeJump(int start, int length, int cut) {
        if (start < 0 || start >= best.ticks) return false;
        prefix(std::min(start, cut));
        // If a hold was cut here, that release alone is the variation.
        if (trial.empty() || trial.back() < start) tap(start, length);
        autoFrom = start + 1;
        jumpAfter = start + 10;
        return fresh();
    }

    bool choose() {
        int length = best.kind == Kind::Tap ? 5 : best.kind == Kind::Hold ? 54 : 38;
        auto jump = [&](int lead) {
            int t = best.ticks - (best.kind == Kind::Flight ? lead / 2 + 1 : lead);
            return changeJump(t, length, t);
        };
        // Alternate changing orb timings with changing the approach.
        auto orb = [&](int index, int delay, int hold = 0) {
            if (int(guide.size()) <= index) return false;
            auto const& c = guide[guide.size() - index - 1];
            if (best.ticks - c.last > 380 || (hold && !c.dash)) return false;
            return changeOrb(c, delay, hold);
        };
        if (orb(0, 9) || orb(0, -1) || orb(0, 0) || jump(42) || orb(0, 17) ||
            orb(1, 8) || jump(26) || orb(0, 2, 22) || orb(1, -1) || jump(58)) return true;

        // Some pairs only work when both inputs change on the same attempt.
        // Anchor the second press to its new contact time, not the old path.
        if (guide.size() >= 2 && best.ticks - guide[guide.size()-2].last <= 380) {
            auto const& first = guide[guide.size()-2];
            if (changeOrb(first, 9, 0, 9) || changeOrb(first, 0, 0, 9) ||
                changeOrb(first, 9, 0, 0) || changeOrb(first, -1, 0, 9)) return true;
        }

        // Move the previous take-off instead of adding ineffective mid-air taps.
        int lastDown = -1;
        for (int i = int(best.edges.size()) - 1; i >= 0; --i) {
            if (i % 2 || best.ticks - best.edges[i] > 420) continue;
            bool ring = false;
            for (auto const& c : guide)
                if (c.press == best.edges[i]) ring = true;
            if (!ring) { lastDown = best.edges[i]; break; }
        }
        if (lastDown >= 0) {
            for (int shift : {-9, 9, -19, 19, -4, 4})
                if (changeJump(lastDown + shift, length, lastDown)) return true;
            prefix(lastDown);
            jumpAfter = lastDown + 65;
            if (fresh()) return true;
        }
        for (int lead : {15, 72, 34, 50, 7, 86, 20, 64, 100, 122, 145, 172})
            if (jump(lead)) return true;
        for (int d : {5, 13, 23, 1, 7, 11, 3, 19, 27, 33, 15, 4, 6, 8, 10, 12, 14, 16, 18, 20})
            if (orb(0, d) || orb(1, d) || orb(2, d)) return true;
        return false;
    }

public:
    static constexpr int maxStale = 96;
    int stale = 0;
    int attempts = 0;
    Macro best;
    std::vector<int> trial;
    explicit Planner(unsigned seed = 42) : rng(seed) {}

    void plan() {
        contacts.clear();
        ignoreId = ignoreUntil = nextOrb = -1;
        nextDelay = 2;
        jumpAfter = 0;
        ++attempts;
        if (!observed || !best.ticks || best.complete) {
            // Re-scan the end of a v1 save: it contains no contact information.
            trial = best.edges;
            anchor = best.ticks;
            autoFrom = std::max(0, best.ticks - 320);
            if (!trial.empty()) autoFrom = std::max(autoFrom, trial.back() + 1);
            return;
        }
        if ((stale < 16 || stale % 5 != 0) && choose()) return;
        // Backtrack progressively. Random proposals are checked before use.
        for (int tries = 0; tries < 48; ++tries) {
            int t = sample(std::max(0, best.ticks - std::min(900, 165 + stale * 9)), best.ticks - 1);
            prefix(t);
            if (trial.empty() || trial.back() < t) tap(t, sample(2, 77));
            autoFrom = t + 1;
            jumpAfter = t + 14;
            if (fresh()) return;
        }
    }

    // Called before Cursor::advance, including during the preserved prefix.
    // The game can report the same contact on several successive physics ticks.
    void touch(int tick, int id, bool dash, bool used) {
        Contact* c = nullptr;
        for (auto it = contacts.rbegin(); it != contacts.rend(); ++it) {
            if (it->id == id && tick - it->last <= 8) { c = &*it; break; }
        }
        if (!c) {
            if (contacts.size() == 12) contacts.erase(contacts.begin());
            contacts.push_back({id, tick, tick, dash});
            c = &contacts.back();
        }
        c->last = tick;
        c->consumed |= used;
        if (c->press >= 0) return;
        auto edge = std::lower_bound(trial.begin(), trial.end(), c->first);
        if ((edge - trial.begin()) % 2 && edge != trial.end()) ++edge;
        if (edge != trial.end() && *edge <= tick) { c->press = *edge; return; }
        if (c->consumed || tick < autoFrom || (ignoreId == id && tick <= ignoreUntil)) return;
        if (!trial.empty() && trial.back() >= tick) {
            // A long ground jump or robot hold needs a new edge for the orb.
            if (trial.size() >= 2 && !(trial.size() % 2) &&
                trial[trial.size()-2] < c->first && trial.back() > tick)
                trial.back() = tick;
            return;
        }
        if (trial.size() % 2) { trial.push_back(tick); return; }
        if (tick < c->first + (nextOrb == id ? nextDelay : 2)) return;
        tap(tick, dash ? 54 : 4);
        c->press = tick;
        jumpAfter = tick + 10;
    }

    bool canJump(int tick) const {
        return tick >= autoFrom && tick >= jumpAfter && trial.size() % 2 == 0 &&
               (trial.empty() || trial.back() < tick);
    }
    void obstacle(int tick, bool robot) {
        if (!canJump(tick)) return;
        tap(tick, robot ? 54 : 5);
        jumpAfter = tick + 18;
    }

    bool finish(int ticks, Kind kind, bool won) {
        if (ticks <= 0 || ticks > limit || best.complete) return false;
        const bool rescan = !observed;
        observed = true;
        if (ticks <= best.ticks && !won) {
            if (rescan) guide = contacts;
            ++stale;
            return false;
        }
        if (ticks >= anchor + 24 || won) {
            anchor = ticks;
            stale = 0;
            tried.clear();
        } else ++stale;
        best.ticks = ticks;
        best.complete = won;
        best.kind = kind;
        best.edges.assign(trial.begin(), std::lower_bound(trial.begin(), trial.end(), ticks));
        guide = contacts;
        tried.insert(signature(best.edges));
        return true;
    }
};
}
