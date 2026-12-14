#include "../src/planner.hpp"
#include <cassert>
#include <iostream>

using namespace onebot;

int main() {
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
