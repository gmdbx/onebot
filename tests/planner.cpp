#include "../src/planner.hpp"
#include "../src/trajectory.hpp"
#include <cassert>
#include <iostream>

using namespace onebot;

#include "../src/lookahead.hpp"
#include <set>

static void dashTests() {
    // All samples use the same event ordering as the live game: observe
    // physics, report contacts, then emit the current tick's inputs.
    auto step = [](Planner& p, Cursor& cursor, int t, bool active, int id,
                   int touchId = -1, bool dash = true) {
        p.dashFrame(t, active, id, cursor.next);
        if (touchId >= 0) p.touch(t, touchId, dash, false);
        assert(cursor.next <= p.trial.size());
        cursor.advance(p.trial, t, [](bool){});
    };
    for (int length : {6, 25, 55, 124, 480, 900}) {
        Planner search;
        Cursor cur;
        search.plan();
        for (int t = 0; t <= 150 + length; ++t) {
            bool active = t > 102 && t < 102 + length;
            step(search,cur,t,active,27,t >= 100 && t <= 120 ? 27 : -1);
            assert(cur.held == (t >= 102 && t < 102 + length));
        }
        assert((search.trial == std::vector<int>{102,102+length}));
        assert(search.lastDash().forcedStop);
        assert(search.finish(200+length,Kind::Tap,true));
        assert(Macro::decode(search.best.encode())->edges == search.trial);
    }

    // Legacy attempt that died after the old fixed release. The preserved
    // prefix must play exactly, and the final dash can now reach a stop block.
    Planner old;
    old.best = *Macro::decode("ONEBOT1 240 4751 0 0 120 174 4200 4205 4649 4703");
    old.plan();
    Cursor prev;
    for (int t = 0; t < 5000; ++t) {
        bool early = t > 120 && t <= 174;
        bool late = t > 4649 && t < 4830;
        step(old,prev,t,early || late, early ? 12 : 32,t >= 4647 && t < 4652 ? 32 : -1);
        assert(prev.held == ((t >= 120 && t < 174) || (t >= 4200 && t < 4205) ||
                             (t >= 4649 && t < 4830)));
    }
    assert(old.finish(5000,Kind::Tap,true));
    assert(old.best.edges.back() == 4830);

    // If a wall kills a continuing dash, keep the same press but learn an
    // earlier release. A failed trial must not erase the working approach.
    Planner wall;
    for (int i = 0; i < 12 && !wall.best.complete; ++i) {
        wall.plan();
        Cursor cur;
        for (int t = 0; t <= 301; ++t) {
            step(wall,cur,t,cur.held,37,t >= 100 && t <= 117 ? 37 : -1);
        }
        bool ok = wall.trial == std::vector<int>{102,266};
        wall.finish(ok ? 500 : 302,Kind::Tap,ok);
    }
    assert(wall.best.complete && wall.attempts <= 4);

    // An early geometric contact didn't start a dash: release and try once more.
    Planner missed;
    missed.plan();
    Cursor m;
    for (int t = 100; t < 225; ++t)
        step(missed,m,t,t > 109 && t < 213,6,t < 127 ? 6 : -1);
    assert((missed.trial == std::vector<int>{102,108,109,213}));

    // Chained dash -> dash -> normal orb. Each requires a separate press.
    Planner chain;
    Cursor c;
    chain.plan();
    for (int t = 0; t < 360; ++t) {
        int touch = t >= 100 && t < 114 ? 1 : t >= 200 && t < 213 ? 2 :
                    t >= 330 && t < 350 ? 3 : -1;
        bool a = t > 102 && t <= 200;
        bool b = t > 203 && t <= 330;
        step(chain,c,t,a || b,a ? 1 : 2,touch,touch != 3);
    }
    assert((chain.trial == std::vector<int>{102,200,203,330,333,337}));
    assert(!c.held);
}

static void orbTests() {
    // One jump, three orbs, no prior deaths. Long touches must not double-click.
    Planner chain;
    chain.plan();
    chain.obstacle(120, true);
    for (int t = 150; t <= 170; ++t) chain.touch(t, 12, false, false);
    for (int t = 195; t <= 212; ++t) chain.touch(t, 18, false, false);
    Cursor cur;
    for (int t = 0; t <= 355; ++t) {
        chain.dashFrame(t, t > 282 && t < 345, 54, cur.next);
        if (t >= 280 && t <= 302) chain.touch(t, 54, true, false);
        cur.advance(chain.trial, t, [](bool){});
    }
    assert((chain.trial == std::vector<int>{120,150,152,156,197,201,282,345}));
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

static void precisionTests() {
    // At 25x several physics callbacks may share one rendered frame.
    // Repeated callbacks do not create taps. A skipped tick cannot collapse a tap.
    Cursor cursor;
    std::vector<int> events{31,35,51,55}, delivered;
    for (int tick : {0, 30, 36, 36, 37, 51, 51, 55}) {
        cursor.advance(events, tick, [&](bool){ delivered.push_back(tick); });
    }
    assert((delivered == std::vector<int>{36,37,51,55}) && !cursor.held);

    for (int offset : {-3, -1, 1, 2, 5, -12}) {
        Planner search;
        search.best = *Macro::decode("ONEBOT1 240 1040 0 0 220 475 658 663 790 795 860 865 967 972");
        auto prefix = search.best.edges;
        for (int i = 0; i < Planner::maxStale && !search.best.complete; ++i) {
            search.plan();
            for (int t = 950; t <= 967; ++t) search.observeGround(t,true,true);
            search.observeGround(1039,true,false);
            bool pass = search.trial.size() == prefix.size() && search.trial[8] == 967+offset &&
                        std::equal(prefix.begin(),prefix.begin()+8,search.trial.begin());
            search.finish(pass ? 1300 : 1040,Kind::Tap,pass);
        }
        assert(search.best.complete);
    }
    Planner pair;
    pair.best = *Macro::decode("ONEBOT1 240 1040 0 0 220 475 658 663 790 795 860 865 967 972");
    for (int i=0; i<Planner::maxStale; ++i) {
        pair.plan();
        assert(pair.trial[0]==220 && pair.trial[1]==475);
        pair.dashFrame(221,true,37,1);
        pair.dashFrame(475,false,37,1);
        pair.observeGround(967,true,true);
        pair.observeGround(1039,true,false);
        if (pair.trial.size() == 10 && pair.trial[6] == 857 && pair.trial[8] == 964) break;
        pair.finish(1040,Kind::Tap,false);
    }
    assert(pair.attempts < 30);
}

static void recoveryTests() {
    // The highest platform requires a later approach and no second tap.
    // A ground sensor will suggest a spurious jump on the new landing.
    for (int offset : {4, 8, -4, 7, -9}) {
        Planner p;
        p.best = *Macro::decode("ONEBOT1 240 1100 0 0 180 400 840 845 914 919 1026 1031");
        while (p.attempts < 120 && !p.best.complete) {
            p.plan();
            p.dashFrame(181,true,12,1);
            p.dashFrame(400,false,12,1);
            p.observeGround(1026,true,true);
            if (p.canJump(1026)) p.obstacle(1026,false);
            p.observeGround(1099,true,false);
            bool passed = p.trial == std::vector<int>{180,400,840,845,914+offset,919+offset};
            p.finish(passed ? 1200 : 1100, Kind::Tap, passed);
        }
        assert(p.best.complete);
        if (offset == 8) assert(p.attempts <= 5);
    }

    Planner late;
    late.best = *Macro::decode("ONEBOT1 240 600 0 0 490 495 593 598");
    late.plan();
    late.observeGround(593,true,true);
    late.finish(600,Kind::Tap,false);
    late.plan();
    assert((late.trial == std::vector<int>{490,495,558,563}));
    late.observeGround(558,true,true);
    late.finish(590,Kind::Tap,false);
    late.plan();
    assert((late.trial == std::vector<int>{490,495,584,589}));

    // Wave turns can be either press or release. Never move the entry.
    for (bool held : {true,false}) {
        Planner wave;
        wave.best = *Macro::decode("ONEBOT1 240 400 0 2 290 295 352 373");
        if (held) wave.best.edges.pop_back();
        auto prefix = wave.best.edges;
        for (int i=0; i<10; ++i) {
            wave.plan();
            wave.observeGround(341,false,false,true);
            assert(std::equal(prefix.begin(),prefix.end(),wave.trial.begin(),wave.trial.end()) ||
                   (wave.trial.size() == prefix.size()+1 &&
                    std::equal(prefix.begin(), prefix.end(), wave.trial.begin())));
            if (wave.trial.back() == 390) break;
            wave.finish(400,Kind::Flight,false);
        }
        assert(wave.attempts == 3 && wave.trial.back() == 390);
    }

    // At a fork the alternate line initially dies earlier. Turning again
    // on that line must work even when the record ends in several tiny taps.
    for (int loss : {0, 7, 17}) {
        Planner fork;
        fork.best = *Macro::decode("ONEBOT1 240 801 0 2 510 515 730 789 792 793 796");
        auto original = fork.best.encode();
        for (int i=0; i<16 && !fork.best.complete; ++i) {
            fork.plan();
            fork.observeGround(700,false,false,true);
            assert(fork.best.encode() == original);
            bool alternate = fork.trial == std::vector<int>{510,515,730,768};
            bool pass = fork.trial == std::vector<int>{510,515,730,768,795-loss};
            fork.finish(pass ? 900 : alternate ? 801-loss : i ? 750 : 801,
                        Kind::Flight,pass);
        }
        assert(fork.best.complete);
    }
}

static void trajectoryTests() {
    WaveForecast forecast;
    assert(!forecast.predict(2.4f,false,false).steps);
    float lo,hi;
    Barrier hill{0,30,0,30,Barrier::Floor,0,30};
    assert(hill.band(12,5,lo,hi) && lo==0 && std::abs(hi-17)<.001f);
    Barrier roof{0,30,0,30,Barrier::Ceiling,30,0};
    assert(roof.band(12,5,lo,hi) && std::abs(lo-13)<.001f && hi==30);
    Barrier saw{0,20,0,20,Barrier::Disc};
    assert(saw.band(4,0,lo,hi) && lo==2 && hi==18);
    forecast.walls = {{20,26,-100,100}};
    auto blocked = forecast.predict(1,false,true);
    assert(blocked.steps==14 && !blocked.held(14));
    assert(!forecast.predict(0,false,false).steps);

    // Every gate needs an early decision. Each path must pass the entire
    // corridor on its first attempt, with re-planning from real positions.
    for (bool mini : {false,true}) for (bool initial : {false,true})
    for (float speed : {1.05f,1.3f,1.95f,2.4f}) {
        bool held = initial;
        float x=0, y=0, half=mini ? 3.f : 5.f;
        int turns=0;
        for (int tick=0; tick<240; tick+=8) {
            forecast.walls.clear();
            for (int k=1; k<=11; ++k) {
                float gate = k*24*speed-x;
                float center = (k%2 ? 10.f : -10.f)*speed*(mini ? 2 : 1)-y;
                forecast.walls.push_back({gate-1,gate+1,-2000,center-14});
                forecast.walls.push_back({gate-1,gate+1,center+14,2000});
            }
            auto plan=forecast.predict(speed,mini,held);
            assert(plan.steps==64);
            for (int j=0; j<8; ++j) {
                turns += held!=plan.held(j);
                held = plan.held(j);
                x += speed;
                y += speed*(mini ? 2 : 1)*(held ? 1 : -1);
                for (int k=1; k<=11; ++k) {
                    if (std::abs(k*24*speed-x) <= half+1) {
                        float center=(k%2 ? 10.f : -10.f)*speed*(mini ? 2 : 1);
                        assert(std::abs(y-center)+half < 14.001f);
                    }
                }
            }
        }
        assert(turns>=9 && turns<60);
    }

    Planner p;
    p.best = *Macro::decode("ONEBOT1 240 400 0 2 105 205 341 378 392");
    auto saved = p.best.encode();
    p.plan(true);
    p.observeGround(330,false,false,true);
    assert(!p.canForecast(367,3));
    p.finish(400,Kind::Flight,false);
    p.plan(true);
    p.observeGround(330,false,false,true);
    assert(!p.canForecast(367,3) && p.canForecast(368,3));
    p.fly(368,3,false);
    p.fly(369,4,false);
    p.fly(370,4,true);
    assert((p.trial == std::vector<int>{105,205,341,368,370}));
    p.observeGround(371,false,false,false);
    assert(!p.canForecast(371,5));
    assert(!p.finish(380,Kind::Flight,false) && p.best.encode()==saved);
}

int main() {
    trajectoryTests();
    recoveryTests();
    precisionTests();
    dashTests();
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
