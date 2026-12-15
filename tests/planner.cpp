#include "../src/planner.hpp"
#include "../src/predict.hpp"
#include "../src/catalog.hpp"
#include <chrono>
#include <cassert>
#include <iostream>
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
    assert(straight.steps==160 && straight.down.none());
    walls.push_back({74,80,-15,8});
    auto jump=model.predict(m);
    assert(jump.steps==160 && jump.y[58]>23 && jump.y[159]==0);
    // A wall that requires a taller robot jump than a cube can make.
    walls[1]={93,102,-15,77};
    assert(model.predict(m).steps<160);
    m.mode=Form::Robot;
    auto robot=model.predict(m);
    assert(robot.steps==160 && robot.down.count()>=24 && robot.y[75]>92);
    for(auto mode : {Form::Ball,Form::Spider}) {
        m.mode=mode;
        walls={solid(-500,500,-60,-15),solid(-500,500,105,150),
               {86,98,-15,12},{164,174,79,105}};
        auto route=model.predict(m);
        assert(route.steps==160 && route.y[70]>27 && route.y[130]<64);
        if(mode==Form::Spider) assert(route.y[70]==90 && route.y[130]==0);
    }
    m.mode=Form::Cube;
    walls={solid(-500,50,-60,-15),solid(125,500,-60,-15)};
    auto gap=model.predict(m);
    assert(gap.steps==160 && gap.down.any() && gap.y[150]==0);
    walls={solid(-500,500,-60,-15),solid(-500,500,32,55)};
    model.rings={{40,0,Effect::Yellow}};
    assert(model.predict(m).down.none());
    m.grounded=false;
    m.vy=-1;
    model.rings={{3,0,Effect::Yellow}};
    walls={{20,40,-160,-12}};
    auto boosted=model.predict(m);
    assert(boosted.steps==160 && boosted.held(0) && boosted.y[20]>20);
}
static void flightTests() {
    for(Form mode:{Form::Ship,Form::UFO}) {
        Predictor model;
        Motion m;
        m.grounded=false;
        m.mode=mode;
        model.wave.walls={{-30,200,65,140},{-30,200,-140,-65},{69,75,-65,2}};
        auto path=model.predict(m);
        assert(path.steps==96 && path.down.any() && path.y[55]>16);
        for(int t=1;t<=96;t++) assert(std::abs(path.y[t])<54);
    }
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
static void dashTests() {
    Predictor brain;
    Motion motion;
    motion.grounded=false;
    brain.wave.walls={{70,110,-6,20}};
    auto drop=brain.dash(motion,0);
    assert(drop.steps==64 && drop.held(0) && !drop.held(40) && drop.y[50]<-21);
    brain.stops={{50,0}};
    auto stop=brain.dash(motion,0);
    assert(stop.steps>0 && stop.steps<40 && stop.held(stop.steps-1));
    brain.stops.clear();
    auto above=brain.dash(motion,1.3f);
    assert(above.steps==64 && above.held(63));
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
    catalogTests();
    timingTests();
    dashTests();
    trajectoryTests();
    groundTests();
    flightTests();
    recordTests();
    std::cout<<"Prediction and replay tests passed\n";
}
