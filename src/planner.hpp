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

struct Contact {
    int id, first, last;
    bool dash;
    int press = -1;
    bool consumed = false;
    bool retried = false;
};

struct DashRun {
    int id = -1;
    int press = -1;
    int end = -1;
    bool automatic = false;
    bool forcedStop = false;
    bool active() const { return press >= 0 && end < 0; }
};

class Planner {
    DashRun dash, bestDash;
    int freePress = -1;
    int timedPress = -1;
    int knownCrash = -1;
    int crashPress = -1;
    std::unordered_set<std::uint64_t> dashTried;
    static constexpr int activationWindow = 6;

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
    int waveStart = -1, bestWaveStart = -1;
    int predictFrom = limit;
    float buffer = 0.f;
    struct WaveRoute {
        std::size_t keep;
        std::uint64_t prefixHash;
        int turn, impact;
    };
    std::vector<WaveRoute> routes;
    std::optional<WaveRoute> probe;
    struct Ground {
        bool cube = false;
        int landed = -1;
        int last = -1;
    } floor, bestFloor;

    int protectedTick() const {
        if (bestDash.forcedStop && bestDash.end >= 0 && best.ticks - bestDash.end > 165)
            return bestDash.end + 1;
        return 0;
    }

    int sample(int low, int high) {
        return std::uniform_int_distribution<int>(low, high)(rng);
    }
    static std::uint64_t signature(std::vector<int> const& edges, std::size_t n = SIZE_MAX) {
        std::uint64_t h = 14695981039346656037ull;
        for (std::size_t i=0; i<std::min(edges.size(),n); ++i)
            h = (h ^ unsigned(edges[i])) * 1099511628211ull;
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
        freePress = timedPress = -1;
    }
    bool fresh() {
        auto key = signature(trial);
        if (ignoreId != -1) key ^= (std::uint64_t(unsigned(ignoreId)) + 1) * 0x9e3779b97f4a7c15ull;
        if (nextOrb != -1) key ^= (std::uint64_t(unsigned(nextOrb)) + 1) * 131 + nextDelay;
        if (trial == best.edges && ignoreId == -1) return false;
        return tried.insert(key).second;
    }
    bool changeOrb(Contact const& c, int delay, int hold = 0, int follow = -1) {
        if (c.first < protectedTick()) return false;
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
            tap(t, hold ? hold : (c.dash ? activationWindow : 4));
            if (c.dash && !hold) freePress = t;
            autoFrom = t + 1;
        }
        return fresh();
    }
    bool changeJump(int start, int length, int cut) {
        if (start < protectedTick() || cut < protectedTick() || start >= best.ticks) return false;
        prefix(std::min(start, cut));
        // If a hold was cut here, that release alone is the variation.
        if (trial.empty() || trial.back() < start) tap(start, length);
        autoFrom = start + 1;
        jumpAfter = start + 10;
        return fresh();
    }

    // Keep the original entry and solve for release independently. If the
    // player hit a wall mid-dash, later releases on this path cannot help.
    bool chooseRelease() {
        int start = bestDash.press;
        if (start < 0 || (bestDash.end >= 0 && best.ticks - bestDash.end > 165)) return false;
        auto edge = std::lower_bound(best.edges.begin(), best.edges.end(), start);
        if (edge == best.edges.end() || *edge != start || (edge - best.edges.begin()) % 2)
            return false;
        const int stop = bestDash.active() ? best.ticks : bestDash.end;
        const int ceiling = crashPress == start ? knownCrash : limit;
        auto tryAt = [&](int t) {
            if (t <= start + 1 || t >= ceiling || t >= limit || t == stop) return false;
            auto key = (std::uint64_t(start) << 32) | unsigned(t);
            if (!dashTried.insert(key).second) return false;
            prefix(start);
            tap(start, t - start);
            timedPress = start;
            autoFrom = t + 1;
            return true;
        };
        if (bestDash.active() || bestDash.forcedStop) {
            for (int lead : {20, 36, 10, 52, 4, 28, 68, 14, 44, 80})
                if (tryAt(stop - lead)) return true;
            // Cover the full length of long corridors, then refine near impact.
            for (int parts : {2, 4, 8, 16, 32}) {
                for (int n = parts - 1; n >= 1; n -= 2)
                    if (tryAt(start + (stop - start) * n / parts)) return true;
            }
        } else {
            for (int offset : {24, -12, 48, 10, -26, 5, -5, 80, -40, 16, -18, 120})
                if (tryAt(stop + offset)) return true;
        }
        // Refine around the longest surviving release, including one-tick windows.
        for (int d = 1; d <= 48; ++d) {
            if (tryAt(stop - d)) return true;
            if (!bestDash.active() && !bestDash.forcedStop && tryAt(stop + d)) return true;
        }
        return false;
    }

    // A grounded cube cannot change its arc with mid-air taps. Search individual
    // take-off ticks, including pairs when the first landing constrains the second.
    bool preciseCube() {
        if (!bestFloor.cube || best.kind != Kind::Tap || bestFloor.last < 0 ||
            best.ticks - bestFloor.last > 155) return false;
        if (!guide.empty() && best.ticks - guide.back().last <= 112) return false;
        auto const& e = best.edges;
        int lower = std::max(protectedTick(), best.ticks - 330);
        int last = int(e.size()) - 1;
        if (last % 2 != 0) --last;
        auto basic = [&](int i) {
            if (i < 0 || e[i] < lower || e[i] == bestDash.press) return false;
            if (i + 1 < int(e.size()) && e[i+1] - e[i] > 28) return false;
            for (auto const& c : guide) if (c.press == e[i]) return false;
            return true;
        };
        bool recent = basic(last) && best.ticks - e[last] <= 142;
        auto atGround = [&](int tick) {
            if (tick < lower || tick < bestFloor.landed || tick > bestFloor.last) return false;
            if (!e.empty() && tick <= e.back()) return false;
            return changeJump(tick, 5, tick);
        };
        if (!recent || bestFloor.landed > e[last]+6) {
            // New obstacle, or a very short landing between spikes.
            for (int lead : {32, 23, 42, 16, 10})
                if (atGround(best.ticks-lead)) return true;
            if (atGround(bestFloor.landed) || atGround(bestFloor.last)) return true;
        }
        if (recent) {
            auto shift = [&](int a, int b) {
                int begin = b ? last-2 : last;
                if (b && !basic(begin)) return false;
                int firstTick = e[begin] + (b ? b : a);
                if (firstTick < lower || (begin && e[begin-1] >= firstTick)) return false;
                int endTick = e[last]+a;
                if (endTick >= best.ticks || (b && firstTick + 5 >= endTick)) return false;
                prefix(e[begin]);
                if (b) tap(firstTick, 5);
                tap(endTick, 5);
                autoFrom = endTick+1;
                jumpAfter = endTick+12;
                return fresh();
            };
            const int lead = best.ticks - e[last];
            // A late tap just before impact may still be near the foot of
            // the obstacle. Try wider offsets first, then refine by one tick.
            if (lead <= 13 && bestFloor.last >= e[last]-2) {
                for (int d : {35, 9, 17, 26, 6, 12, 21})
                    if (shift(-d, 0)) return true;
            }
            // Moving the approach can put the cube on top of a ledge,
            // making the old second jump fatal. Give it a chance to walk
            // off instead. Orb contacts are still processed in this window.
            const bool pair = basic(last-2) && e[last]-e[last-2] <= 145;
            auto walkOff = [&](int delta) {
                if (!pair) return false;
                int begin = last-2;
                int tick = e[begin]+delta;
                if (tick < lower || (begin && e[begin-1] >= tick) ||
                    tick+5 >= e[last]) return false;
                prefix(e[begin]);
                tap(tick, 5);
                autoFrom = tick+1;
                jumpAfter = best.ticks;
                return fresh();
            };
            if (pair && lead >= 30 && bestFloor.last <= e[last]+6) {
                for (int d : {0, 4, 8, -4, 12, -8})
                    if (walkOff(d)) return true;
            }
            for (int d = 1; d <= 24; ++d) {
                if (shift(-d,0) || shift(d,0)) return true;
                if (d == 2) {
                    prefix(e[last]);
                    jumpAfter = e[last]+55;
                    if (fresh()) return true;
                }
                if (d <= 12 && pair) {
                    if (shift(-d,-d) || shift(d,d)) return true;
                    if (d <= 6 && (shift(0,-d) || shift(0,d))) return true;
                    if (d >= 4 && (walkOff(d-3) || walkOff(3-d))) return true;
                }
            }
            for (int d = 10; d <= 24; ++d)
                if (walkOff(d) || walkOff(-d)) return true;
        }
        // Sweep every possible grounded tick, not additional taps in free fall.
        for (int t = std::max(bestFloor.landed, best.ticks-75); t <= bestFloor.last; ++t)
            if (atGround(t)) return true;
        return false;
    }

    // Keep near misses long enough to extend a different line through a fork.
    // Store only the changed turn and the fingerprint of its unchanged prefix.
    void rememberRoute(int ticks) {
        if (!probe || waveStart < 0 || ticks < best.ticks-42 ||
            probe->turn < waveStart || ticks-probe->turn < 8 ||
            trial.size() != probe->keep+1 || trial.back() != probe->turn ||
            signature(trial,probe->keep) != probe->prefixHash) return;
        probe->impact = ticks-1;
        for (auto& r : routes) {
            if (r.keep == probe->keep && r.prefixHash == probe->prefixHash &&
                std::abs(r.turn-probe->turn) < 3) {
                if (r.impact < probe->impact) r = *probe;
                return;
            }
        }
        routes.push_back(*probe);
        std::sort(routes.begin(), routes.end(), [](auto const& a, auto const& b) {
            return a.impact > b.impact;
        });
        if (routes.size() > 8) routes.pop_back();
    }

    // A wave changes slope on either edge. Plan a single turn first,
    // then move the previous turn if the corridor needs a different height.
    bool steerWave() {
        if (bestWaveStart < 0 || best.kind != Kind::Flight) return false;
        auto const& e = best.edges;
        int floorTick = std::max({bestWaveStart, protectedTick(), best.ticks-96});
        if (!guide.empty()) floorTick = std::max(floorTick, guide.back().last+1);
        const int impact = best.ticks-1;
        auto turn = [&](std::size_t keep, int t, int second = -1) {
            if (t < floorTick || t >= impact || (keep && e[keep-1] >= t)) return false;
            if (second != -1 && (second <= t || second >= impact)) return false;
            trial.assign(e.begin(), e.begin()+keep);
            trial.push_back(t);
            if (second != -1) trial.push_back(second);
            autoFrom = trial.back()+1;
            if (!fresh()) return false;
            if (second == -1) probe = WaveRoute{keep, signature(e,keep), t, -1};
            return true;
        };
        auto n = e.size();
        auto extend = [&] {
            for (int lead : {5, 10, 3, 15, 8, 2, 20, 12})
                for (auto const& r : routes)
                    if (r.keep <= n && r.turn >= floorTick &&
                        signature(e,r.keep) == r.prefixHash &&
                        turn(r.keep,r.turn,r.impact-lead)) return true;
            return false;
        };
        // Discard a cluster of last-second corrections together. A long
        // diagonal may need a turn well before the final point of impact.
        auto rewind = [&](int lead) {
            int t = impact-lead;
            if (t < floorTick) return false;
            auto it = std::lower_bound(e.begin(),e.end(),std::max(floorTick,t-2));
            return turn(std::size_t(it-e.begin()), t);
        };
        if (stale > 3 && stale % 3 == 2 && extend()) return true;
        if (stale >= 4 && stale % 2 == 0) {
            for (int lead : {32, 16, 24, 38, 9, 28, 44, 34, 20, 50, 12})
                if (rewind(lead)) return true;
        }
        for (int lead : {5, 9, 3, 14, 2, 7, 1, 11, 18, 22})
            if (turn(n,impact-lead)) return true;
        if (extend()) return true;
        for (int lead=3; lead<=52; ++lead)
            if (rewind(lead)) return true;
        if (n && e.back() >= floorTick) {
            for (int d = 1; d <= 12; ++d)
                if (turn(n-1,e.back()+d) || turn(n-1,e.back()-d)) return true;
            for (int d : {2, -2, 4, -4, 1, -1, 6, -6, 8, -8})
                for (int lead : {4, 8, 2, 12})
                    if (turn(n-1,e.back()+d,impact-lead)) return true;
        }
        return false;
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
            if (c.first < protectedTick() || best.ticks - c.last > 380 || (hold && !c.dash)) return false;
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
        if (lastDown >= protectedTick()) {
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
    static constexpr int maxStale = 160;
    void observeGround(int tick, bool cube, bool grounded, bool wave = false) {
        if (!wave) waveStart = -1;
        else if (waveStart < 0) waveStart = tick;
        floor.cube = cube;
        if (cube && grounded) {
            if (floor.last < 0 || floor.last < tick - 1) floor.landed = tick;
            floor.last = tick;
        }
    }
    int lastGround() const { return floor.last; }
    int stale = 0;
    int attempts = 0;
    Macro best;
    std::vector<int> trial;
    explicit Planner(unsigned seed = 42) : rng(seed) {}

    bool canForecast(int tick, std::size_t sent) const {
        if (waveStart < 0 || dash.active() || sent > trial.size() ||
            (!contacts.empty() && tick <= contacts.back().last+2)) return false;
        // Avoid overriding an orb, a delayed input, or an unfinished trial.
        if (sent < trial.size() && trial[sent] < tick) return false;
        return tick >= predictFrom ||
               (tick >= best.ticks && sent == trial.size() && tick >= autoFrom);
    }
    float forecastMargin() const { return buffer; }
    void fly(int tick, std::size_t sent, bool hold) {
        if (!canForecast(tick,sent)) return;
        trial.resize(sent);
        if (bool(sent%2) != hold) trial.push_back(tick);
        autoFrom = tick+1;
        probe.reset();
    }

    void plan(bool forecast = false) {
        predictFrom = limit;
        buffer = 0.f;
        floor = {};
        waveStart = -1;
        probe.reset();
        contacts.clear();
        dash = {};
        freePress = timedPress = -1;
        ignoreId = ignoreUntil = nextOrb = -1;
        nextDelay = 2;
        jumpAfter = 0;
        ++attempts;
        if (!observed || !best.ticks || best.complete) {
            // Re-scan the end of a v1 save: it contains no contact information.
            trial = best.edges;
            anchor = best.ticks;
            autoFrom = std::max(0, best.ticks - 320);
            if (!trial.empty()) {
                autoFrom = std::max(autoFrom, trial.back() + 1);
                // Old partial saves commonly ended with a fixed 54-tick dash.
                // Only reconsider the last hold, only if the game confirms it.
                auto last = trial.size() - 1;
                if (best.ticks - trial.back() < 180) {
                    if (trial.size() % 2) freePress = trial.back();
                    else if (trial[last] - trial[last-1] == 54 || trial[last] - trial[last-1] == 22)
                        freePress = trial[last-1];
                }
            }
            return;
        }
        // Keep ordinary timing probes interleaved with forecasts. After
        // the first pass we know the actual portal and last orb positions.
        if (forecast && bestWaveStart >= 0 && best.kind == Kind::Flight &&
            stale % 3 == 1 && stale < 73) {
            constexpr int leads[] = {32, 54, 16, 72, 24, 44};
            constexpr float buffers[] = {0.f, -1.5f, 1.5f, -2.5f};
            int variant = stale/3;
            predictFrom = std::max({bestWaveStart, protectedTick(), best.ticks-leads[variant%6]});
            if (!guide.empty()) predictFrom = std::max(predictFrom,guide.back().last+3);
            buffer = buffers[(variant/6+variant%6)%4];
            trial = best.edges;
            autoFrom = best.ticks;
            if (predictFrom < best.ticks) return;
        }
        if ((stale < 10 || stale % 5 != 0) && steerWave()) return;
        // Interleave entry and jump changes so a solved dash cannot monopolize search.
        if (stale % 3 != 2 && (stale < 16 || stale % 5 != 0) && chooseRelease()) return;
        if ((stale < 10 || stale % 4 != 3) && preciseCube()) return;
        if ((stale < 16 || stale % 5 != 0) && choose()) return;
        if (preciseCube()) return;
        // Backtrack progressively. Random proposals are checked before use.
        for (int tries = 0; tries < 48; ++tries) {
            int t = sample(std::max(protectedTick(), best.ticks - std::min(900, 165 + stale * 9)), best.ticks - 1);
            prefix(t);
            if (trial.empty() || trial.back() < t) tap(t, sample(2, 77));
            autoFrom = t + 1;
            jumpAfter = t + 14;
            if (fresh()) return;
        }
    }

    DashRun const& lastDash() const { return dash; }

    // Only inspect edges already sent to GD. A pending up-edge is provisional
    // until the game actually enters dash mode. Never edit a replay or a prefix.
    void dashFrame(int tick, bool active, int sourceId, std::size_t sent) {
        if (!sent || sent > trial.size()) return;
        if (active && !dash.active() && sent % 2) {
            int down = trial[sent - 1];
            if (sourceId < 0) {
                for (auto it = contacts.rbegin(); it != contacts.rend(); ++it)
                    if (it->dash && it->press == down) { sourceId = it->id; break; }
            }
            bool automatic = (down == freePress || down >= autoFrom) &&
                             trial.size() <= sent + 1;
            dash = {sourceId, down, -1, automatic};
            if (automatic && trial.size() > sent) trial.pop_back();
        }
        if (!dash.active()) return;
        if (!active || !(sent % 2)) {
            bool held = sent % 2;
            dash.end = held ? tick : trial[sent - 1];
            dash.forcedStop = held;
            if (held && (dash.automatic || dash.press == timedPress)) {
                if (sent == trial.size()) trial.push_back(tick);
                else if (trial[sent] > tick) trial[sent] = tick;
                autoFrom = tick + 1;
            }
        }
    }

    // Called before Cursor::advance, including during the preserved prefix.
    // The game can report the same contact on several successive physics ticks.
    void touch(int tick, int id, bool isDash, bool used) {
        if (dash.active()) {
            // Transfer to the next orb with a real release before the next press.
            if (dash.automatic && dash.id >= 0 && id != dash.id &&
                !used && tick > dash.press + 2 && trial.size() % 2) {
                trial.push_back(tick);
                autoFrom = tick + 1;
            }
            return;
        }
        if (isDash && dash.id == id && dash.end >= 0 &&
            tick - dash.end <= 30) return;
        Contact* c = nullptr;
        for (auto it = contacts.rbegin(); it != contacts.rend(); ++it) {
            if (it->id == id && tick - it->last <= 8) { c = &*it; break; }
        }
        if (!c) {
            if (contacts.size() == 12) contacts.erase(contacts.begin());
            contacts.push_back({id, tick, tick, isDash});
            c = &contacts.back();
        }
        c->last = tick;
        c->consumed |= used;
        if (c->press >= 0) {
            // A proximity hit can precede the real activation window.
            if (isDash && !c->consumed && !c->retried && c->press == freePress &&
                tick >= c->press + activationWindow + 1 && tick >= autoFrom &&
                !trial.empty() && trial.back() < tick && trial.size() % 2 == 0) {
                tap(tick, activationWindow);
                c->press = freePress = tick;
                c->retried = true;
            }
            return;
        }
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
        tap(tick, isDash ? activationWindow : 4);
        if (isDash) freePress = tick;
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
        if (dash.active() && !won) {
            crashPress = dash.press;
            knownCrash = ticks;
        }
        if (dash.press >= 0 && dash.end >= 0)
            dashTried.insert((std::uint64_t(dash.press) << 32) | unsigned(dash.end));
        const bool rescan = !observed;
        observed = true;
        if (ticks <= best.ticks && !won) {
            if (kind == Kind::Flight) rememberRoute(ticks);
            if (rescan) {
                bestFloor = floor;
                bestWaveStart = waveStart;
                guide = contacts;
                bestDash = dash;
                // The old release may have survived longer than the new full hold.
                if (dash.active() && !best.edges.empty() && best.edges.size() % 2 == 0 &&
                    best.edges[best.edges.size()-2] == dash.press)
                    bestDash.end = best.edges.back();
            }
            ++stale;
            return false;
        }
        if (ticks >= anchor + 24 || won) {
            anchor = ticks;
            stale = 0;
            tried.clear();
            routes.clear();
        } else ++stale;
        if (waveStart < 0) routes.clear();
        best.ticks = ticks;
        best.complete = won;
        best.kind = kind;
        best.edges.assign(trial.begin(), std::lower_bound(trial.begin(), trial.end(), ticks));
        guide = contacts;
        bestDash = dash;
        bestFloor = floor;
        bestWaveStart = waveStart;
        if (dash.press < 0 || (dash.end >= 0 && ticks - dash.end > 165)) {
            dashTried.clear();
            crashPress = -1;
        }
        tried.insert(signature(best.edges));
        return true;
    }
};
}
