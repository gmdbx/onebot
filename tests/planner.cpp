#include "../src/learn.hpp"
#include "../src/predict.hpp"
#include "../src/catalog.hpp"
#include <chrono>
#include <cassert>
#include <iostream>
#include <set>
using namespace onebot;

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
            assert(plan.steps==128);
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

}
static Barrier solid(float l,float r,float b,float h) {
    Barrier w{l,r,b,h};
    w.solid=true;
    return w;
}
static void groundTests() {
    Predictor model;
    Motion m;
    auto& walls=model.wave.walls;
    walls={solid(-500,500,-60,-15)};
    auto straight=model.predict(m);
    assert(straight.steps==320 && straight.down.none());
    walls.push_back({74,80,-15,8});
    auto jump=model.predict(m);
    assert(jump.steps==320 && jump.y[58]>23 && jump.y[159]==0);
    // A wall that requires a taller robot jump than a cube can make.
    walls[1]={93,102,-15,77};
    assert(model.predict(m).steps<320);
    m.mode=Form::Robot;
    auto robot=model.predict(m);
    assert(robot.steps==320 && robot.down.count()>=24 && robot.y[75]>92);
    for(auto mode : {Form::Ball,Form::Spider}) {
        m.mode=mode;
        walls={solid(-500,500,-60,-15),solid(-500,500,105,150),
               {86,98,-15,12},{164,174,79,105}};
        auto route=model.predict(m);
        assert(route.steps==320 && route.y[70]>27 && route.y[130]<64);
        if(mode==Form::Spider) assert(route.y[70]==90 && route.y[130]==0);
    }
    m.mode=Form::Cube;
    walls={solid(-500,50,-60,-15),solid(125,500,-60,-15)};
    auto gap=model.predict(m);
    assert(gap.steps==320 && gap.down.any() && gap.y[150]==0);
    walls={solid(-500,500,-60,-15),solid(-500,500,32,55)};
    model.rings={{40,0,Effect::Yellow}};
    assert(model.predict(m).down.none());
    m.grounded=false;
    m.vy=-1;
    model.rings={{3,0,Effect::Yellow}};
    walls={{20,40,-160,-12},solid(41,500,-60,-15)};
    auto boosted=model.predict(m);
    assert(boosted.steps==320 && boosted.held(0) && boosted.y[20]>20);
}
static void flightTests() {
    for(Form mode:{Form::Ship,Form::UFO}) {
        Predictor model;
        Motion m;
        m.grounded=false;
        m.mode=mode;
        model.wave.walls={{-30,200,65,140},{-30,200,-140,-65},{69,75,-65,2}};
        auto path=model.predict(m);
        assert(path.steps==192 && path.down.any() && path.y[55]>16);
        for(int t=1;t<=96;t++) assert(std::abs(path.y[t])<54);
    }
}
static void lookaheadTests() {
    Predictor model;
    Motion m;
    auto& walls=model.wave.walls;
    // The branch straight ahead becomes a dead end outside the old
    // horizon. Check both orientations, including the second input word.
    m.mode=Form::Wave;
    m.speed=1;
    for(bool up:{false,true}) {
        m.held=up;
        walls={{30,112,-4,4},{88,112,up?4.f:-180.f,up?180.f:-4.f}};
        auto path=model.predict(m);
        assert(path.steps==128 && (up?path.y[30]<-9:path.y[30]>9));
        float y=0;
        for(int i=0;i<path.steps;++i) {
            y+=path.held(i)?1.f:-1.f;
            assert(path.y[i+1]==y && path.x[i+1]==i+1);
            for(auto const& w:walls)
                assert(i+1<w.left-5 || i+1>w.right+5 || y<w.low-5 || y>w.high+5);
        }
    }

    // Fast portal before the spike, slow portal afterwards. Deliberately
    // supply them out of order, then check every contact from the inputs.
    m={};
    m.speed=1.f;
    walls={solid(-1000,1000,-60,-15),{113,119,-5,5}};
    model.portals={{200,Predictor::portalSpeed(200)},{32,Predictor::portalSpeed(1334)}};
    auto path=model.predict(m);
    assert(path.steps==320 && path.down.any());
    float x=0,y=0,v=0;
    for(int i=0;i<path.steps;++i) {
        if(y==0 && path.held(i)) v=2.795f;
        v-=.05989f;
        y+=v;
        if(y<0) y=v=0;
        x+=x<32 ? 1.f : x<200 ? 2.4f : 251.16f/240;
        assert(std::abs(x-path.x[i+1])<.001f);
        assert(x<98 || x>134 || y>20);
    }
    model.portals.clear();
    assert(model.predict(m).x[320]==320.f);

    // Before observing a fall, keep two recovery ticks between jumps
    // on a runway when there is room. Check the actual landing heights.
    m={};
    walls={solid(-1000,1000,-60,-15)};
    for(int j=0;j<4;++j) walls.push_back({107.f+j*104,113.f+j*104,-5,5});
    auto buffered=model.predict(m);
    assert(buffered.steps==320 && buffered.down.count()==4);
    for(int t=2;t<buffered.steps;++t) if(buffered.held(t))
        assert(buffered.y[t]==0 && buffered.y[t-1]==0 && buffered.y[t-2]==0);

    // Replan every eight ticks over four successive jumps. A late
    // take-off for the first spike leaves no room for the last one.
    m={};
    for(int gap=102;gap<=114;gap+=2) for(int offset=85;offset<=130;++offset) {
        x=y=v=0;
        m.held=false;
        m.calibrated=false;
        int age=8;
        while(x<offset+3*gap+20) {
            if(age>=8 || age>=path.steps) {
                walls={solid(-1000,1000,-60-y,-15-y)};
                for(int j=0;j<4;++j)
                    walls.push_back({offset+gap*j-x-3,offset+gap*j-x+3,-5-y,5-y});
                m.grounded=y==0;
                if(!m.grounded) m.calibrated=true;
                m.vy=v;
                path=model.predict(m);
                age=0;
            }
            m.held=path.held(age++);
            if(y==0 && m.held) v=2.795f;
            v-=.05989f;
            x+=1.3f;
            y+=v;
            if(y<=0) y=v=0;
            for(int j=0;j<4;++j)
                assert(std::abs(x-offset-j*gap)>18 || y>20);
        }
    }
}

static void takeoffTests() {
    // Reconstruct height independently from the first press. Check the
    // front face at first contact, not just the centre of the obstacle.
    Predictor model;
    Motion m;
    for(float speed:{1.0465f,1.29825f,1.614f,1.95f,2.4f})
    for(int height:{0,30,60}) for(int offset:{145,158,173})
    for(bool blockedLater:{false,true}) {
        m.speed=speed;
        auto& walls=model.wave.walls;
        walls={solid(-1000,1000,-60,-15)};
        if(height==0) walls.push_back({offset-3.f,offset+3.f,-5,5});
        for(int h=0;h<height;h+=30)
            walls.push_back(solid(offset-15.f,offset+15.f,h-15.f,h+15.f));
        if(blockedLater) walls.push_back({offset+120.f,offset+150.f,-30,270});
        auto path=model.predict(m);
        int start=0;
        while(start<path.steps && !path.held(start)) ++start;
        assert(start<path.steps);
        if(!height) {
            // Centre a lone spike near the apex, even when a later
            // obstacle prevents finding a complete route.
            assert(std::abs(offset/speed-start-46.f)<3.f);
        }
        for(int delay:{0,2,4}) {
            float y=0,v=0;
            for(int t=0;t<path.steps;++t) {
                if(t==start+delay) v=2.795f;
                v-=.05989f;
                y=std::max(0.f,y+v);
                float x=(t+1)*speed;
                if(height && x>offset-30) {
                    assert(y>=height-.1f);
                    break;
                }
                if(!height && std::abs(x-offset)<=18) assert(y>20);
            }
        }
    }

    // A four-tick callback gap must not put the next press inside it.
    m={};
    m.commandStride=4;
    model.wave.walls={solid(-1000,1000,-60,-15),{59,65,-5,5}};
    auto next=model.predict(m);
    assert(next.steps==320 && next.down.any());
    for(int i=1;i<4;++i) assert(!next.held(i));

    // No false jumps where ordinary ground tiles meet.
    model.wave.walls.clear();
    for(int i=-1;i<=30;++i)
        model.wave.walls.push_back(solid(i*30.f,i*30.f+30.f,-45,-15));
    assert(model.predict(m).down.none());
}

static void recordTests() {
    Macro best=*Macro::decode("ONEBOT1 240 400 0 2 105 205 341 378 392");
    auto saved=best.encode();
    assert(!improve(best,Macro{370,false,Kind::Tap,{20,25}}));
    assert(saved==best.encode());
    assert(improve(best,Macro{370,true,Kind::Tap,{20,25}}));
    assert(!improve(best,Macro{490,false,Kind::Tap,{20,25}}));
    Cursor c;
    std::vector<int> sent;
    for(int tick:{0,25,25,26}) c.advance(best.edges,tick,[&](bool){sent.push_back(tick);});
    assert((sent==std::vector<int>{25,26}));
    for(auto bad:{"","ONEBOT1 240 0 0 0","ONEBOT1 240 30 0 1 4 4","ONEBOT1 240 30 0 1 3 30",
                  "ONEBOT1 60 20 0 1","ONEBOT1 240 20 0 0 2 z"}) assert(!Macro::decode(bad));
}
// Run a deterministic controller that always makes the same mistake.
// As in the mod, record only transitions actually delivered to the game.
static Macro attempt(RetrySearch& search, Macro const& planned, int stride=1) {
    search.restart();
    Macro run{planned.ticks,false,planned.kind,{}};
    bool held=false;
    for(int t=0;t<planned.ticks;t+=stride) {
        auto next=std::upper_bound(planned.edges.begin(),planned.edges.end(),t)-planned.edges.begin();
        bool down=search.command(t,true).value_or(next%2!=0);
        if(held!=down) run.edges.push_back(t);
        held=down;
    }
    return run;
}

static void retryTests() {
    RetrySearch search;
    Macro original{283,false,Kind::Tap,{45,46,225,226}};
    search.start({});
    auto run=attempt(search,original);
    assert(run.edges==original.edges);
    assert(search.retry(run));
    auto earlier=attempt(search,original);
    assert(earlier.edges[0]==45 && earlier.edges[1]==46 && earlier.edges[2]<225);
    assert(search.retry(earlier));
    auto later=attempt(search,original);
    assert(later.edges[0]==45 && later.edges[1]==46 && later.edges[2]>225);
    assert(Macro::decode(later.encode()));
    assert(!search.retry({300,true,Kind::Tap,{45,46}}));

    // Load a partial recording and change the failed input immediately.
    // A restart without a death must not consume a new search variant.
    search.start(original);
    assert(attempt(search,original).edges==earlier.edges);
    assert(attempt(search,original).edges==earlier.edges);
    assert(search.attempts==2);
    // When the saved prefix is no longer viable, repair the earlier failure.
    Macro shortRun{90,false,Kind::Tap,{45,46}};
    assert(search.retry(shortRun));
    assert(attempt(search,shortRun).edges.front()!=45);
    assert(!improve(original,shortRun) && original.ticks==283);

    // No click was recorded. Only the two ticks on the platform are valid.
    search.start({});
    search.restart();
    for(int t=0;t<200;t++) assert(!search.command(t,t==165 || t==166));
    Macro empty{200,false,Kind::Tap,{}};
    assert(search.retry(empty));
    auto missing=attempt(search,empty);
    assert(missing.edges.front()==165 || missing.edges.front()==166);
    assert(search.retry(missing));
    auto other=attempt(search,empty);
    assert(other.edges.front()!=missing.edges.front());
    assert(!search.retry(other));

    // Even when every callback spans four ticks, don't retest an input
    // in the same gap or send two transitions at once.
    for(bool saved:{false,true}) for(int stride:{1,2,4,8}) {
        Macro coarse{281,false,Kind::Tap,{80,88,232,240}};
        search.start(saved ? coarse : Macro{});
        std::set<std::vector<int>> seen;
        if(saved) seen.insert(coarse.edges);
        for(int i=0;i<6;++i) {
            auto sampled=attempt(search,coarse,stride);
            assert(Macro::decode(sampled.encode()));
            assert(seen.insert(sampled.edges).second);
            for(int tick:sampled.edges) assert(tick%stride==0);
            assert(search.retry(sampled));
        }
    }
    Macro longHold{561,false,Kind::Tap,{272}};
    search.start(longHold);
    auto released=attempt(search,longHold,8);
    assert(released.edges.size()>1 && released.edges[0]==272 && released.edges[1]>320);
    for(auto kind:{Kind::Hold,Kind::Flight}) {
        Macro turn{200,false,kind,{130,171}};
        search.start(turn);
        auto changed=attempt(search,turn);
        assert(changed.edges[0]==130 && changed.edges[1]<171);
        assert(search.retry(changed));
        changed=attempt(search,turn);
        assert(changed.edges[0]==130 && changed.edges[1]>171);
    }
    // No progress: bound the entire retry loop, even if a one-tick
    // improvement would be enough to update the best macro on disk.
    search.start({});
    do {
        original.ticks=283+search.attempts%2;
        run=attempt(search,original);
        assert(search.attempts<=RetrySearch::maxStalled);
    } while(search.retry(run));
    assert(search.attempts>4);

    // Alternate between a desync in the prefix and reaching the same
    // obstacle again. Regaining lost ground is not new progress.
    search.start({});
    do {
        run=attempt(search,search.attempts%2 ? shortRun : original);
        assert(search.attempts<=RetrySearch::maxStalled);
    } while(search.retry(run));
}

static void learningLoopTests() {
    // The predictor sees only a floor. Two hazards become active after
    // take-off, so a fresh prediction alone always dies at the first one.
    // Check the whole loop, including a clean replay with no prediction.
    Predictor brain;
    RetrySearch search;
    Macro best;
    auto play=[&](bool replay) {
        Macro run;
        Cursor cursor;
        if(!replay) search.restart();
        float y=0,v=0;
        bool held=false;
        for(int t=0;t<500;++t) {
            bool down=held;
            if(replay) {
                cursor.advance(best.edges,t,[&](bool value){down=value;});
            } else if(auto scripted=search.command(t,y==0)) {
                down=*scripted;
            } else {
                Motion motion;
                motion.grounded=y==0;
                motion.held=held;
                motion.vy=v;
                brain.wave.walls={solid(-500,500,-60-y,-15-y)};
                down=brain.predict(motion).held(0);
            }
            if(down!=held) run.edges.push_back(t);
            held=down;
            if(y==0 && held) v=2.795f;
            v-=.05989f;
            y+=v;
            if(y<=0) y=v=0;
            run.ticks=t+1;
            if(((t>=119 && t<147) || (t>=364 && t<392)) && y<=20) return run;
        }
        run.complete=true;
        return run;
    };
    search.start({});
    for(int expected:{120,365,500}) {
        auto run=play(false);
        assert(run.ticks==expected && improve(best,run));
        assert(search.retry(run)==!run.complete);
    }
    assert(best.complete && best.edges.size()==4);
    best=*Macro::decode(best.encode());
    assert(play(true).encode()==best.encode());
}

static void approachTests() {
    RetrySearch search;
    Macro jump{283,false,Kind::Tap,{225,226}};
    search.start({});
    search.restart();
    for (int tick=0;tick<jump.ticks;++tick)
        assert(!search.command(tick,tick<=225,tick>=233 && tick<=239));
    assert(search.retry(jump));
    auto orb=attempt(search,jump);
    assert(orb.edges.size()==4 && orb.edges[0]==225 && orb.edges[1]==226);
    assert(orb.edges[2]>=233 && orb.edges[2]<=239);

    // A single jump reaches a wall but never clears it. The retry must
    // explore the preceding landing as well as shifts of the last click.
    search.start(jump);
    bool sawApproach=false;
    for(int i=0;i<12 && !sawApproach;++i) {
        auto run=attempt(search,jump);
        assert(Macro::decode(run.encode()));
        sawApproach=run.edges.size()>=2 && run.edges.front()<160 && run.edges[1]>225;
        assert(search.retry(run));
    }
    assert(sawApproach);

    // Both changes are necessary. A tap at the right tick still dies,
    // and holding the old takeoff misses the ledge. A short script must
    // not mark the longer hold as tried when control returns to prediction.
    for (bool saved:{false,true}) for (int offset:{0,51,400}) {
        Macro wall{283+offset,false,Kind::Tap,{45+offset,46+offset,225+offset,226+offset}};
        search.start(saved ? wall : Macro{});
        bool tapped=false, cleared=false;
        std::set<std::vector<int>> seen;
        for (int i=0;i<RetrySearch::maxStalled;++i) {
            auto run=attempt(search,wall);
            assert(seen.insert(run.edges).second);
            if (run.edges.size()>=3 && run.edges[2]==217+offset) {
                assert(run.edges[0]==45+offset && run.edges[1]==46+offset);
                if (run.edges.size()==3) {
                    auto replay=Macro::decode(run.encode());
                    assert(replay && tapped);
                    Cursor c;
                    for (int t=0;t<wall.ticks;++t) {
                        c.advance(replay->edges,t,[](bool){});
                        if (t>=217+offset) assert(c.held);
                    }
                    cleared=true;
                    break;
                }
                tapped=true;
            }
            if (!search.retry(run)) break;
        }
        assert(cleared);
    }
}

static void dashTests() {
    Predictor brain;
    Motion motion;
    motion.grounded=false;
    brain.wave.walls={{70,110,-6,20}};
    auto drop=brain.dash(motion,0);
    assert(drop.steps==128 && drop.held(0) && !drop.held(40) && drop.y[50]<-21);
    brain.stops={{50,0}};
    auto stop=brain.dash(motion,0);
    assert(stop.steps>0 && stop.steps<40 && stop.held(stop.steps-1));
    brain.stops.clear();
    auto above=brain.dash(motion,1.3f);
    assert(above.steps==128 && above.held(127));
}
static void catalogTests() {
    namespace fs=std::filesystem;
    namespace cat=onebot::catalog;
    auto dir=fs::temp_directory_path()/("onebot-test-"+std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    assert(fs::create_directory(dir));
    auto current=std::string("level-0-0123456789abcdef.onebot");
    auto other=std::string("level-123-0123456789abcdef.onebot");
    auto link=std::string("level-9-1123456789abcdef.onebot");
    auto bad=std::string("level-17-0123456789abcdef.onebot");
    std::string backup=current+".bak";
    std::string raw="ONEBOT1 240 120 0 0\n10\n24\n";
    for(auto const& name:{current,other,backup}) std::ofstream(dir/name)<<raw;
    std::ofstream(dir/bad)<<"broken file";
    std::error_code ec;
    fs::create_symlink(dir/other,dir/link,ec);
    auto entries=cat::list(dir,current,ec);
    assert(!ec && entries.size()==3 && entries[0].file==current);
    assert(!cat::identify("../"+current) && !cat::identify(backup));
    assert(!cat::inspect(dir,link));
    auto macro=cat::read(dir,entries.front());
    assert(macro && macro->ticks==120 && macro->edges.size()==2);
    assert(!cat::read(dir,*cat::inspect(dir,bad)));
    std::ofstream(dir/current,std::ios::app)<<"38\n";
    assert(!cat::erase(dir,entries.front()));
    entries=cat::list(dir,current,ec);
    assert(cat::erase(dir,entries.front()) && !cat::erase(dir,entries.front()));
    assert(!fs::exists(dir/current) && fs::exists(dir/other) && fs::exists(dir/backup));
    assert(cat::list(dir,current,ec).size()==2);
    fs::remove_all(dir);
}

static void timingTests() {
    // All four tick phases, plus different distances. Simulate a slightly
    // different launch velocity and gravity from the planner's defaults.
    for(int count:{1,2,3}) for(int gap=80;gap<=155;++gap) {
        Predictor model;
        Motion m;
        m.jump=2.78f; m.fall=.058f;
        Route route;
        float x=0,y=0,v=0;
        int age=8;
        while(x<gap+(count-1)*30+19) {
            if(age>=8 || age>=route.steps) {
                auto& w=model.wave.walls;
                w={solid(-500,500,-60-y,-15-y)};
                for(int j=0;j<count;++j) w.push_back({gap+j*30-3-x,gap+j*30+3-x,-5-y,5-y});
                m.grounded=y==0;
                if(!m.grounded) m.calibrated=true;
                m.vy=v;
                route=model.predict(m);
                age=0;
            }
            m.held=route.held(age++);
            if(y==0 && m.held) v=2.795f;
            v-=.05989f;
            x+=1.3f;
            y+=v;
            if(y<0) y=v=0;
            for(int j=0;j<count;++j)
                assert(std::abs(x-gap-j*30)>18 || y>20);
        }
    }
}

int main() {
    approachTests();
    retryTests();
    learningLoopTests();
    catalogTests();
    timingTests();
    lookaheadTests();
    takeoffTests();
    dashTests();
    trajectoryTests();
    groundTests();
    flightTests();
    recordTests();
    std::cout<<"Prediction and replay tests passed\n";
}
