#include "../src/planner.hpp"
#include <cassert>
#include <iostream>

using namespace onebot;

#include "../src/lookahead.hpp"
#include <set>

static void orbTests() {
    // One jump, three orbs, no prior deaths. Long touches must not double-click.
    Planner chain;
    chain.plan();
    chain.obstacle(120, true);
    for (int t = 150; t <= 170; ++t) chain.touch(t, 12, false, false);
    for (int t = 195; t <= 212; ++t) chain.touch(t, 18, false, false);
    for (int t = 280; t <= 302; ++t) chain.touch(t, 54, true, false);
    assert((chain.trial == std::vector<int>{120,150,152,156,197,201,282,336}));
    assert(chain.finish(390, Kind::Tap, true));
    assert(Macro::decode(chain.best.encode())->edges == chain.trial);

    // Skip a decoy, delay a real orb, retain the previous jump on every retry.
    for (bool trap : {false,true}) {
        Planner search;
        for (int attempt = 0; attempt < 4; ++attempt) {
            search.plan();
            if (!attempt) search.obstacle(120, false);
            for (int t = 190; t < 214; ++t) search.touch(t, 5, false, false);
            assert(search.trial[0] == 120 && search.trial[1] == 125);
            bool pass = trap ? search.trial.size() == 2 :
                search.trial.size() == 4 && search.trial[2] == 199;
            search.finish(pass ? 420 : 290,Kind::Tap,pass);
            if (pass) break;
        }
        assert(search.best.complete && search.attempts == (trap ? 3 : 2));
    }

    Planner pair;
    for (int attempt = 0; attempt < 15 && !pair.best.complete; ++attempt) {
        pair.plan();
        for (int t = 150; t <= 170; ++t) pair.touch(t, 11, false, false);
        int next = !pair.trial.empty() && pair.trial.front() == 159 ? 230 : 220;
        for (int t = next; t <= next + 20; ++t) pair.touch(t, 12, false, false);
        bool works = pair.trial == std::vector<int>{159,163,239,243};
        pair.finish(works ? 500 : 310,Kind::Tap,works);
    }
    assert(pair.best.complete);

    Planner old;
    old.best = *Macro::decode("ONEBOT1 240 2954 0 0 2206 2211");
    old.plan();
    old.touch(111, 77, false, false);
    for (int t = 2740; t <= 2760; ++t) old.touch(t, 1, false, false);
    assert((old.trial == std::vector<int>{2206,2211,2742,2746}));
    assert(old.finish(3000,Kind::Tap,false));
    old.plan();
    for (int t = 2740; t <= 2760; ++t) old.touch(t, 1, false, false);
    assert((old.trial == std::vector<int>{2206,2211,2749,2753}));
    assert(!old.finish(2999,Kind::Tap,false));
    assert(old.best.edges[2] == 2742);

    Planner consumed;
    consumed.plan();
    for (int t = 1; t < 30; ++t) consumed.touch(t, 9, false, t == 1);
    assert(consumed.trial.empty());
}

static void sceneTests() {
    Lookahead floor{1.3f,15.f};
    floor.obstacle(-50, 8, -45, -15, true);
    floor.obstacle(9, 39, 20, 50, true);
    assert(!floor.jump());
    floor.obstacle(60, 90, -45, -15, true);
    assert(floor.jump());
    Lookahead high{1.3f,15.f};
    high.orb(50,15);
    assert(!high.jump());
    high.orb(50,75);
    assert(high.jump());

    // Model a cube jump on a straight row of single and double spikes.
    Planner run;
    run.plan();
    int takeoff = -1000;
    for (int tick = 0; tick < 1600; ++tick) {
        int age = tick - takeoff;
        float height = age < 110 ? .025f * age * (110 - age) : 0.f;
        Lookahead view{1.3f,15.f};
        for (int hit : {160, 360, 383, 600, 800, 1000, 1200, 1400}) {
            float dx = (hit - tick) * 1.3f;
            view.obstacle(dx - 5, dx + 5, -12, 9, false);
            if (std::abs(dx) < 15) assert(height > 26);
        }
        if (age >= 110 && view.jump() && run.canJump(tick)) {
            run.obstacle(tick, false);
            takeoff = tick;
        }
    }
    assert(run.trial.size() == 14 && run.attempts == 1);
}

static void stallTests() {
    Planner p;
    p.plan();
    p.finish(1050,Kind::Tap,false);
    std::set<std::vector<int>> seen;
    for (int i = 1; i <= Planner::maxStale; ++i) {
        p.plan();
        assert(seen.insert(p.trial).second);
        assert(!p.finish(1050, Kind::Tap, false));
        assert(p.stale == i);
    }
    // A one-tick personal best must not restart the search.
    Planner slow;
    slow.plan();
    slow.finish(1830,Kind::Tap,false);
    for (int i = 1; i <= 23; ++i) {
        slow.plan();
        slow.finish(1830+i,Kind::Tap,false);
        assert(slow.stale == i);
    }
    slow.plan();
    slow.finish(1854,Kind::Tap,false);
    assert(!slow.stale);
}

int main() {
    sceneTests();
    orbTests();
    stallTests();
    Planner p;
    // Simulated obstacles. Each requires a jump in a short window before impact.
    for (int attempt = 0; attempt < 30 && !p.best.complete; ++attempt) {
        p.plan();
        int death = 0;
        for (auto [wall, lead] : {std::pair{200,42}, {370,26}, {600,58}}) {
            bool cleared = false;
            for (std::size_t i = 0; i < p.trial.size(); i += 2)
                if (std::abs(wall - p.trial[i] - lead) < 3) cleared = true;
            if (!cleared) { death = wall; break; }
        }
        auto previous = p.best.encode();
        if (!p.finish(death ? death : 750, Kind::Tap, !death))
            assert(p.best.encode() == previous);
    }
    assert(p.best.complete && p.best.ticks == 750);
    assert(!p.finish(800, Kind::Tap, false));
    auto saved = Macro::decode(p.best.encode());
    assert(saved && saved->complete && saved->edges == p.best.edges);
    assert((saved->edges == std::vector<int>{158,163,344,349,542,547}));
    Cursor cursor;
    std::vector<int> replay;
    for (int t = 0; t < 750; ++t)
        for (int half = 0; half < 2; ++half)
            cursor.advance(saved->edges,t,[&](bool down){
                assert(down == (replay.size()%2 == 0));
                replay.push_back(t);
            });
    assert(replay == saved->edges && !cursor.held);
    for (auto bad : {"", "ONEBOT1 240 0 0 1", "ONEBOT1 60 3 0 0", "ONEBOT1 240 3 0 0 3",
         "ONEBOT1 240 10 0 0 3 3", "ONEBOT1 240 10 0 0 3 2", "ONEBOT1 240 10 0 0 -1",
         "ONEBOT1 240 10 0 0 3 rubbish", "ONEBOT1 240 10 0 0 3000000000000"})
        assert(!Macro::decode(bad));
    for (auto kind : {Kind::Tap,Kind::Hold,Kind::Flight}) {
        Planner search;
        search.trial = {0, 4, 17, 26, 91};
        assert(search.finish(100,kind,false));
        for (int i = 0; i < 5000; ++i) {
            search.plan();
            int last = -1;
            for (int t : search.trial) { assert(t > last && t < limit); last = t; }
            assert(!search.finish(95,kind,false));
        }
    }
    std::cout << "OneBot planner tests passed\n";
}
