#include "learn.hpp"
#include "catalog.hpp"
#include <Geode/ui/Popup.hpp>
#include <unordered_set>
#include "predict.hpp"
#include "trajectory.hpp"
#include <Geode/Geode.hpp>
#include <Geode/modify/GJBaseGameLayer.hpp>
#include <Geode/modify/PauseLayer.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <Geode/ui/Notification.hpp>
#include <Geode/utils/file.hpp>
#include <cmath>

using namespace geode::prelude;

namespace {
using namespace onebot;
enum class Mode { Off, Learn, Replay };

void notice(std::string const& message, bool error = false) {
    Notification::create(message, error ? NotificationIcon::Warning : NotificationIcon::Info, 2.5f)->show();
}

std::string filename(GJGameLevel* level) {
    std::uint64_t hash = 14695981039346656037ull;
    for (unsigned char c : level->m_levelName + "|" + level->m_levelString)
        hash = (hash ^ c) * 1099511628211ull;
    return fmt::format("level-{}-{:016x}.onebot", level->m_levelID.value(), hash);
}

bool supported(PlayLayer* p) {
    return p && p->m_level && !p->m_isPlatformer && !p->m_isPracticeMode &&
           !p->m_startPosObject && !p->m_level->m_twoPlayerMode &&
           !(p->m_levelSettings && p->m_levelSettings->m_twoPlayerMode);
}

Kind form(PlayerObject* p) {
    if (p->m_isDashing) return Kind::Hold;
    if (p->m_isDart || p->m_isShip) return Kind::Flight;
    if (p->m_isRobot) return Kind::Hold;
    return Kind::Tap;
}

Form movement(PlayerObject* p) {
    if(p->m_isSwing || p->m_isSideways) return Form::None;
    if(p->m_isDart) return Form::Wave;
    if(p->m_isShip) return Form::Ship;
    if(p->m_isBird) return Form::UFO;
    if(p->m_isRobot) return Form::Robot;
    if(p->m_isBall) return Form::Ball;
    if(p->m_isSpider) return Form::Spider;
    return Form::Cube;
}

std::optional<Effect> effect(GameObjectType type) {
    using T=GameObjectType;
    switch(type) {
        case T::YellowJumpRing: case T::YellowJumpPad: return Effect::Yellow;
        case T::PinkJumpRing: case T::PinkJumpPad: return Effect::Pink;
        case T::RedJumpRing: case T::RedJumpPad: return Effect::Red;
        case T::GravityRing: case T::GravityPad: return Effect::Blue;
        case T::GreenRing: return Effect::Green;
        case T::DropRing: return Effect::Drop;
        case T::SpiderOrb: case T::SpiderPad: return Effect::Spider;
        case T::DashRing: return Effect::Dash;
        case T::GravityDashRing: return Effect::GravityDash;
        default: return {};
    }
}
bool pad(GameObjectType t) {
    using T=GameObjectType;
    return t==T::YellowJumpPad || t==T::PinkJumpPad || t==T::RedJumpPad ||
           t==T::GravityPad || t==T::SpiderPad;
}
bool active(GameObject* o) {
    return o && !o->m_isGroupDisabled && !o->m_isGroupDisabledTemp &&
           !o->m_isDisabled && !o->m_isNoTouch;
}

struct SceneIndex {
    struct Entry { float x; unsigned index; int id; };
    std::vector<Entry> entries;
    struct SpeedGate { float left,right,low,high,speed; };
    std::vector<SpeedGate> gates;
    std::vector<std::pair<float,float>> crossings;
    Predictor brain;
    Route route;
    Motion motion;
    int previousTick=-1, pathStart=-1, reuse=0, dashId=-1, dashEnd=-100;
    float previousX=0, previousY=0, baseX=0, baseY=0, dx=0, up=1;
    float floorY=90.f, ceilingY=std::numeric_limits<float>::infinity();
    bool dashing=false, dirty=false;
    Ref<CCDrawNode> line;
    void detach() {
        if(line) line->removeFromParentAndCleanup(true);
        line=nullptr;
    }
    void reset() {
        previousTick=pathStart=dashId=-1;
        dashEnd=-100;
        reuse=0;
        dx=0;
        up=1;
        motion={};
        route={};
        floorY=90.f;
        ceilingY=std::numeric_limits<float>::infinity();
        dashing=false;
        dirty=true;
    }
    void build(PlayLayer* layer) {
        entries.clear();
        auto objects=layer->m_objects;
        if(!objects) return;
        for(unsigned i=0;i<objects->count();++i) {
            auto o=static_cast<GameObject*>(objects->objectAtIndex(i));
            if(!o) continue;
            auto t=o->m_objectType;
            if(t!=GameObjectType::Solid && t!=GameObjectType::Hazard &&
               t!=GameObjectType::AnimatedHazard && t!=GameObjectType::Slope &&
               o->m_objectID!=1829 && !Predictor::portalSpeed(o->m_objectID) && !effect(t)) continue;
            float x=o->getPositionX();
            if(std::isfinite(x)) entries.push_back({x,i,o->m_uniqueID});
        }
        std::sort(entries.begin(),entries.end(),[](auto a,auto b){return a.x<b.x;});
        if(Mod::get()->getSettingValue<bool>("show-path") && layer->m_objectLayer) {
            line=CCDrawNode::create();
            if(line) layer->m_objectLayer->addChild(line,1000);
        }
    }

    void draw() {
        if(!line || !dirty) return;
        dirty=false;
        line->clear();
        ccColor4F color={.12f,1.f,.21f,.85f};
        float forward=dx<0?-1.f:1.f;
        for(int i=0;i<route.steps;) {
            int j=i+1;
            // Keep every corner of the wave, collapse straight sections.
            float slope=(route.y[j]-route.y[i])/(route.x[j]-route.x[i]);
            while(j<route.steps && std::abs(route.y[j+1]-route.y[i]-
                  slope*(route.x[j+1]-route.x[i]))<.35f) ++j;
            line->drawSegment({baseX+forward*route.x[i],baseY+up*route.y[i]},
                              {baseX+forward*route.x[j],baseY+up*route.y[j]},.9f,color);
            i=j;
        }
    }

    void collect(PlayLayer* layer, float x,float y,float forward) {
        auto p=layer->m_player1;
        auto& walls=brain.wave.walls;
        walls.clear();
        brain.rings.clear();
        brain.stops.clear();
        brain.portals.clear();
        gates.clear();
        bool flight=motion.mode==Form::Ship || motion.mode==Form::UFO;
        int span=p->m_isDashing ? Route::dashSteps : motion.mode==Form::Wave ?
            WaveForecast::horizon : flight ? Route::flightSteps : Route::maxSteps;
        float reach=std::max(motion.speed,2.4f)*span+140.f;
        float from=x-(forward<0?reach:160.f), to=x+(forward>0?reach:160.f);
        auto it=std::lower_bound(entries.begin(),entries.end(),from,
            [](Entry const& e,float v){return e.x<v;});
        auto objects=layer->m_objects;
        float half=motion.mini?9.f:15.f;
        bool supportedByBlock=false;
        for(;it!=entries.end() && it->x<=to;++it) {
            if(it->index>=objects->count()) continue;
            auto o=static_cast<GameObject*>(objects->objectAtIndex(it->index));
            if(!active(o) || o->m_uniqueID!=it->id) continue;
            if(float speed=Predictor::portalSpeed(o->m_objectID)) {
                if(!p->m_isDashing && motion.mode!=Form::Wave) {
                    auto const& rect=o->getObjectRect();
                    float entry=forward*(float(forward>0?rect.getMinX():rect.getMaxX())-x)-half;
                    float exitX=forward*(float(forward>0?rect.getMaxX():rect.getMinX())-x)+half;
                    float low=up*(float(rect.getMinY())-y), high=up*(float(rect.getMaxY())-y);
                    if(up<0) std::swap(low,high);
                    if(entry>0 && entry<=reach && exitX>=entry && low<=high) {
                        gates.push_back({entry,exitX,low-half,high+half,speed});
                        if(low<=half && high>=-half) brain.portals.emplace_back(entry,speed);
                    }
                }
                continue;
            }
            if(o->m_objectID==1829) {
                brain.stops.emplace_back(forward*(o->getPositionX()-x),up*(o->getPositionY()-y));
                continue;
            }
            auto type=o->m_objectType;
            if(auto e=effect(type)) {
                if(p->m_usedRings.contains(it->id)) continue;
                float rx=forward*(o->getPositionX()-x), ry=up*(o->getPositionY()-y);
                if(rx>=-28 && rx<reach-90 && std::abs(ry)<360 && brain.rings.size()<32)
                    brain.rings.push_back({rx,ry,*e,pad(type)});
                continue;
            }
            if(o->m_isPassable) continue;
            auto const& box=o->getObjectRect();
            float l=box.getMinX(),r=box.getMaxX(),b=box.getMinY(),h=box.getMaxY();
            bool slope=type==GameObjectType::Slope;
            float radius=slope ? 0.f : o->getObjectRadius();
            if(radius>0) {
                l=o->getPositionX()-radius; r=o->getPositionX()+radius;
                b=o->getPositionY()-radius; h=o->getPositionY()+radius;
            }
            if(forward<0) std::swap(l,r);
            if(up<0) std::swap(b,h);
            Barrier w{forward*(l-x),forward*(r-x),up*(b-y),up*(h-y)};
            if(w.right< -18 || w.left>reach-110 || w.high< -420 || w.low>420) continue;
            w.solid=type==GameObjectType::Solid || (slope && !o->m_slopeIsHazard);
            if(slope) {
                w.shape=o->slopeFloorTop()==(up>0) ? Barrier::Floor : Barrier::Ceiling;
                w.startY=up*(float(o->slopeYPos(l))-y);
                w.endY=up*(float(o->slopeYPos(r))-y);
            } else if(radius>0) w.shape=Barrier::Disc;
            if(w.solid && w.left<=half && w.right>=-half &&
                (slope || std::abs(w.high+half)<2.f)) supportedByBlock=true;
            walls.push_back(w);
        }
        // Classic ground is not always an indexed object. Derive fly bounds
        // from the active portal when GD exposes a plausible room height.
        float room=layer->m_gameState.m_lastModeHeight;
        float mid=layer->m_gameState.m_portalY;
        if(room>=120 && room<=600 && std::abs(y-mid)<room*.5f && motion.mode!=Form::Cube &&
           motion.mode!=Form::Robot) {
            floorY=std::max(90.f,mid-room*.5f);
            ceilingY=floorY+room;
        }
        if(motion.grounded && !supportedByBlock && !p->m_isOnSlope &&
           motion.mode!=Form::Ship && motion.mode!=Form::Wave) {
            if(up>0) floorY=y-half;
            else ceilingY=y+half;
        }
        auto boundary=[&](float v,bool lower) {
            if(!std::isfinite(v)) return;
            float edge=(v-y)*up;
            bool below=lower==(up>0);
            if((below && edge>0) || (!below && edge<0)) return;
            Barrier w{-1000,1000,below?edge-1000:edge,below?edge:edge+1000};
            w.solid=true;
            walls.push_back(w);
        };
        boundary(floorY,true);
        boundary(ceilingY,false);
    }

    void plan() {
        route=brain.predict(motion);
        if(gates.empty() || !route.steps) return;
        // A jump can miss a gate on the ground or enter a higher one.
        // Correct the schedule once against the chosen arc, not on every
        // branch of the search.
        crossings.clear();
        for(auto gate:gates) {
            for(int t=1;t<=route.steps && route.x[t]<=gate.right;++t) {
                if(route.x[t]<gate.left || route.y[t]<gate.low || route.y[t]>gate.high) continue;
                float entry=route.x[t-1]<gate.left ? gate.left : route.x[t];
                crossings.emplace_back(entry,gate.speed);
                break;
            }
        }
        std::sort(crossings.begin(),crossings.end());
        if(crossings!=brain.portals) {
            brain.portals.swap(crossings);
            route=brain.predict(motion);
        }
    }

    bool decide(PlayLayer* layer,int tick,bool held,std::optional<bool> scripted) {
        auto p=layer->m_player1;
        float x=p->getPositionX(), y=p->getPositionY();
        float forward=p->m_isGoingLeft?-1.f:1.f, sign=p->m_isUpsideDown?-1.f:1.f;
        int elapsed=tick-previousTick;
        bool continuous=previousTick>=0 && elapsed==1;
        // The game clock may advance several physics ticks between
        // callbacks. Do not lose the speed portal's effect on that tick.
        bool sampled=previousTick>=0 && elapsed>=1 && elapsed<=8;
        float vx=sampled?std::abs(x-previousX)/elapsed:0.f;
        float vy=continuous?(y-previousY)*sign:float(p->m_yVelocity)*.25f*sign;
        previousTick=tick; previousX=x; previousY=y;
        auto mode=movement(p);
        if(mode==Form::None || (p->m_controlsDisabled && !p->m_isDashing) || !layer->m_objects) {
            reuse=route.steps=0; dirty=true;
            return scripted.value_or(p->m_isDashing && held);
        }
        bool mini=p->m_vehicleSize<.85f;
        float gravity=float(p->m_gravityMod);
        if(!(gravity>.05f && gravity<8.f)) gravity=1;
        bool switched=mode!=motion.mode || motion.mini!=mini || sign!=up || forward*dx<0;
        if(switched) {
            motion={};
            floorY=90;
            ceilingY=std::numeric_limits<float>::infinity();
        }
        if(vx>.35f && vx<3.f) motion.speed=vx;
        motion.commandStride=sampled ? elapsed : 1;
        if(!std::isfinite(vy) || std::abs(vy)>6.f) vy=0;
        bool ground=p->m_isOnGround;
        bool landed=ground && !motion.grounded;
        // Adapt thrust and acceleration from consecutive *live* positions.
        if(continuous && !switched && !p->m_isDashing && !dashing && !ground) {
            float accel=(vy-motion.vy)/gravity;
            if(mode==Form::Cube && motion.grounded && held &&
               std::abs(vy+motion.fall*gravity-motion.jump)<.35f)
                motion.jump=vy+motion.fall*gravity;
            if(mode==Form::Cube && !motion.grounded && accel<-.03f && accel>-.09f) {
                motion.fall=.85f*motion.fall-.15f*accel;
                motion.calibrated=true;
            }
            if(mode==Form::Ship) {
                float a=held?accel:-accel;
                if(a>.008f && a<.09f) {
                    auto& power=held?motion.shipUp:motion.shipDown;
                    power=.75f*power+.25f*a;
                }
            }
        }
        if((switched || !continuous) && mini) motion.jump=2.1f;
        if(mode==Form::Robot && held && !ground)
            motion.thrust=motion.grounded?52:std::max(0,motion.thrust-1);
        else motion.thrust=0;
        bool gravityChanged=std::abs(motion.gravity-gravity)>.005f;
        if(gravityChanged) motion.calibrated=false;
        motion.mode=mode; motion.mini=mini; motion.held=held;
        motion.vy=ground?0:vy; motion.grounded=ground; motion.gravity=gravity;
        // Keep measuring physics throughout the prefix, but never let a
        // cached path undo an edited input or steer after a different arc.
        if(scripted) {
            if(p->m_isDashing && p->m_dashRing) dashId=p->m_dashRing->m_uniqueID;
            if(dashing && !p->m_isDashing) dashEnd=tick;
            dashing=p->m_isDashing;
            dx=forward*motion.speed; up=sign;
            pathStart=-1;
            reuse=0;
            return *scripted;
        }
        if(p->m_isDashing) {
            if(p->m_dashRing) dashId=p->m_dashRing->m_uniqueID;
            if(pathStart<0 || !dashing || !continuous || tick-pathStart>=4 || switched ||
               std::abs(dx-forward*motion.speed)>.045f ||
               std::abs(y-baseY-up*route.y[tick-pathStart])>.6f) {
                baseX=x; baseY=y; dx=forward*motion.speed; up=sign;
                pathStart=tick;
                collect(layer,x,y,forward);
                route=brain.dash(motion,vy);
                reuse=0; dirty=true;
            }
            dashing=true;
            int i=tick-pathStart;
            return held && (i>=route.steps || route.held(i));
        }
        if(dashing) {
            dashing=false; dashEnd=tick; reuse=0;
            return false;
        }
        if(auto rings=p->m_touchingRings) {
            for(unsigned i=0;i<rings->count();++i) {
                auto o=static_cast<GameObject*>(rings->objectAtIndex(i));
                if(!active(o) || p->m_usedRings.contains(o->m_uniqueID)) continue;
                auto type=o->m_objectType;
                if(type==GameObjectType::DashRing || type==GameObjectType::GravityDashRing) {
                    if(dashId==o->m_uniqueID && tick-dashEnd<30) continue;
                    reuse=0;
                    return !held;
                }
            }
        }
        int age=tick-pathStart;
        if(!continuous || switched || landed || gravityChanged || age<=0 || age>=reuse ||
           std::abs(dx-forward*motion.speed)>.045f ||
           std::abs(x-baseX-forward*route.x[age])>.6f ||
           std::abs(y-baseY-up*route.y[age])>.55f ||
           std::abs(vy-(route.y[age]-route.y[age-1]))>.18f) {
            dx=forward*motion.speed; up=sign;
            baseX=x; baseY=y; pathStart=tick; age=0;
            collect(layer,x,y,forward);
            plan();
            // Even when a plan is reused, check the measured velocity and
            // position every tick. Refresh more often around interactions.
            reuse=std::clamp(route.steps/4,1,brain.rings.empty() ? 8 : 4);
            dirty=true;
        }
        return route.steps ? route.held(age) : (mode==Form::Wave && held);
    }
};

struct Session {
    PlayLayer* owner=nullptr;
    PlayLayer* pauseAfterDeath=nullptr;
    Mode mode=Mode::Off;
    SceneIndex scene;
    Macro best, recording;
    RetrySearch search;
    Cursor cursor;
    std::string fileName;
    int tick=-1;
    bool running=false, injecting=false;

    void press(bool down) {
        injecting=true;
        owner->handleButton(down,1,true);
        injecting=false;
    }
    void release() {
        running=false;
        if(cursor.held && owner) press(false);
        cursor={};
    }
    void stop() {
        release();
        scene.detach();
        pauseAfterDeath=nullptr;
        mode=Mode::Off;
        owner=nullptr;
    }
    void restart() {
        if(!supported(owner)) { stop(); return; }
        tick=-1;
        recording={};
        cursor={};
        scene.reset();
        if(mode==Mode::Learn) search.restart();
        running=true;
    }
    bool start(PlayLayer* p,Mode request) {
        stop();
        if(!supported(p)) {
            notice("OneBot: use Classic from 0%, one player, no Practice",true);
            return false;
        }
        fileName=filename(p->m_level);
        auto path=Mod::get()->getSaveDir()/fileName;
        best={};
        if(path.exists()) {
            auto saved=Macro::decode(file::readString(path).unwrapOr(""));
            if(!saved) { notice("OneBot: cannot read macro",true); return false; }
            best=std::move(*saved);
        }
        if(request==Mode::Replay && !best.ticks) {
            notice("OneBot: no macro yet. Try Learn first",true);
            return false;
        }
        if(best.ticks) Mod::get()->setSavedValue("name-"+fileName,std::string(p->m_level->m_levelName.c_str()));
        if(request==Mode::Learn) {
            search.start(best);
            scene.build(p);
        }
        mode=request;
        owner=p;
        return true;
    }
    void step() {
        if(!running || owner->m_isPaused || !owner->m_player1 || owner->m_player1->m_isDead) return;
        if(!supported(owner)) { stop(); return; }
        double time=owner->m_gameState.m_levelTime;
        if(!std::isfinite(time) || time<0) return;
        if(time>=limit/240.0) { stop(); return; }
        int now=static_cast<int>(std::lround(time*240.0));
        if(now>=limit) { stop(); return; }
        if(now<=tick) return;
        tick=now;
        if(mode==Mode::Replay) {
            if(tick>=best.ticks) { stop(); notice("OneBot: replay finished"); return; }
            cursor.advance(best.edges,tick,[this](bool down){press(down);});
            return;
        }
        auto p=owner->m_player1;
        recording.kind=form(p);
        bool orb=false;
        if(auto rings=p->m_touchingRings) {
            for(unsigned i=0;i<rings->count();++i) {
                auto o=static_cast<GameObject*>(rings->objectAtIndex(i));
                if(active(o) && effect(o->m_objectType) && !p->m_usedRings.contains(o->m_uniqueID)) {
                    orb=true;
                    break;
                }
            }
        }
        auto scripted=search.command(tick,p->m_isOnGround || p->m_isBird,orb);
        bool down=scene.decide(owner,tick,cursor.held,scripted);
        if(down!=cursor.held) {
            if(down) log::info("Learn press {} at {:.1f},{:.1f} ground={} orb={} scripted={}",
                tick,p->getPositionX(),p->getPositionY(),bool(p->m_isOnGround),orb,scripted.has_value());
            cursor.held=down;
            recording.edges.push_back(tick);
            press(down);
        }
    }
    void finish(bool won, int obstacle=0) {
        if(!running) return;
        if(!won && mode==Mode::Learn && search.attempts==1) {
            for(auto const& w:scene.brain.wave.walls) {
                if(w.left>120 || w.right< -50 || w.low>180 || w.high< -160) continue;
                log::info("Nearby {} x {:.1f}..{:.1f} y {:.1f}..{:.1f}",w.solid?"solid":"hazard",
                    w.left+scene.baseX,w.right+scene.baseX,w.low+scene.baseY,w.high+scene.baseY);
            }
            for(auto r:scene.brain.rings) log::info("Ring {} at {:.1f},{:.1f}",int(r.effect),
                scene.baseX+r.x,scene.baseY+r.y);
        }
        log::info("{} attempt {} ended at tick {} pos {:.1f},{:.1f}, object {}, inputs {}, won {}",
            mode==Mode::Learn?"Learn":"Replay",search.attempts,tick,
            scene.previousX,scene.previousY,obstacle,recording.edges.size(),won);
        if(mode!=Mode::Learn || tick<0) { stop(); return; }
        auto layer=owner;
        release();
        recording.ticks=tick+1;
        recording.complete=won;
        if(improve(best,recording)) {
            auto path=Mod::get()->getSaveDir()/fileName;
            if(file::writeStringSafe(path,best.encode()).isErr()) {
                notice("OneBot: failed to save macro",true);
                stop();
                return;
            }
            Mod::get()->setSavedValue("name-"+fileName,std::string(layer->m_level->m_levelName.c_str()));
            if(won) notice("OneBot: complete macro saved");
        } else if(won) notice("OneBot: previous full macro kept");
        // Stay disarmed until GD resets the level. Duplicate death callbacks
        // cannot count as new attempts or send another input.
        if(!won && search.retry(recording)) return;
        stop();
        if(!won) pauseAfterDeath=layer;
    }
};
Session bot;

class MacroBrowser final : public geode::Popup {
    static constexpr int pageSize=4;
    struct Line {
        CCLabelBMFont* title;
        CCLabelBMFont* detail;
        geode::Button* erase;
    };
    std::array<Line,pageSize> lines{};
    CCLabelBMFont *counter=nullptr,*empty=nullptr;
    geode::Button *prev=nullptr,*next=nullptr;
    Ref<CCLabelBMFont> status;
    std::filesystem::path folder;
    std::vector<catalog::Entry> records;
    std::string current;
    int page=0;
    bool failed=false;

    CCLabelBMFont* label(float x,float y, bool center=false) {
        auto node=CCLabelBMFont::create(" ","bigFont.fnt");
        node->setAnchorPoint({center?.5f:0.f,.5f});
        node->setPosition({x,y});
        m_mainLayer->addChild(node,2);
        return node;
    }
    static void setText(CCLabelBMFont* node,std::string const& text,float scale,float width) {
        node->setString(text.c_str());
        node->setScale(std::min(scale,width/std::max(1.f,node->getContentSize().width)));
    }
    template<class Callback>
    geode::Button* action(char const* text,float x,float y,bool danger,Callback callback) {
        auto sprite=ButtonSprite::create(text,90,0,.72f,true,"bigFont.fnt",
            danger?"GJ_button_06.png":"GJ_button_01.png",34.f);
        auto button=geode::Button::createWithNode(sprite,std::move(callback));
        button->setScale(.61f);
        button->setPosition({x,y});
        m_mainLayer->addChild(button,3);
        return button;
    }
    static std::string clean(std::string name) {
        for(auto& c:name) if(c=='<' || c=='>' || static_cast<unsigned char>(c)<32) c=' ';
        return name;
    }
    static std::string titleOf(catalog::Entry const& e) {
        auto name=Mod::get()->getSavedValue<std::string>("name-"+e.file);
        if(name.empty() && e.level>0) {
            auto level=GameLevelManager::sharedState()->getSavedLevel(e.level);
            if(level && filename(level)==e.file) name=level->m_levelName.c_str();
        }
        if(name.empty()) name=e.level>0 ? fmt::format("Level {}",e.level) : "Local level";
        return clean(name);
    }
    void loadRecords() {
        std::error_code ec;
        records=catalog::list(folder,current,ec);
        failed=bool(ec);
        // Old local macros only stored a hash. Match in-memory level data once.
        std::unordered_set<std::string> unknown;
        for(auto const& e:records) if(e.level==0 &&
            Mod::get()->getSavedValue<std::string>("name-"+e.file).empty()) unknown.insert(e.file);
        if(!unknown.empty()) {
            auto locals=LocalLevelManager::sharedState()->m_localLevels;
            if(locals) for(unsigned i=0;i<locals->count() && !unknown.empty();++i) {
                auto level=static_cast<GJGameLevel*>(locals->objectAtIndex(i));
                if(!level || level->m_levelID.value()!=0) continue;
                auto key=filename(level);
                if(unknown.erase(key))
                    Mod::get()->setSavedValue("name-"+key,std::string(level->m_levelName.c_str()));
            }
        }
        refresh();
    }
    void refresh() {
        int count=int(records.size());
        int pages=std::max(1,(count+pageSize-1)/pageSize);
        page=std::clamp(page,0,pages-1);
        prev->setVisible(page>0);
        next->setVisible(page+1<pages);
        setText(counter,fmt::format("{} / {}    ({} total)",page+1,pages,count),.36f,185);
        empty->setVisible(count==0);
        setText(empty,failed?"Cannot read save folder":"No saved macros",.54f,290);
        for(int i=0;i<pageSize;++i) {
            auto& line=lines[i];
            int pos=page*pageSize+i;
            bool show=pos<count;
            line.title->setVisible(show);
            line.detail->setVisible(show);
            line.erase->setVisible(show);
            if(!show) continue;
            auto const& e=records[pos];
            auto macro=catalog::read(folder,e);
            bool here=e.file==current;
            setText(line.title,(here?"Current - ":"")+titleOf(e),.49f,245);
            line.title->setColor(here?ccColor3B{170,255,124}:ccColor3B{255,255,255});
            auto details=macro ? fmt::format("{}   {:.2f}s   {} clicks   {}",
                macro->complete?"Full":"Partial",macro->ticks/240.,(macro->edges.size()+1)/2,e.tag)
                : "Unreadable   "+e.tag;
            setText(line.detail,details,.32f,245);
        }
    }
    void confirm(int row) {
        int pos=page*pageSize+row;
        if(pos>=int(records.size())) return;
        auto e=records[pos];
        bool activeRun=bot.owner && bot.fileName==e.file;
        geode::createQuickPopup("Delete macro?",
            fmt::format("<cy>{}</c>\n{}\n{}This cannot be undone.",titleOf(e),e.tag,
                        activeRun?"This will also stop OneBot.\n":""),
            "Cancel","Delete",[self=Ref(this),e](auto,bool yes) {
                if(!yes || !self->getParent()) return;
                if(!catalog::erase(self->folder,e)) {
                    notice("OneBot: file changed or unavailable",true);
                } else {
                    if(bot.owner && bot.fileName==e.file) {
                        bot.stop();
                        if(self->status) self->status->setString("OneBot 0.8.0  OFF");
                    }
                    Mod::get()->setSavedValue("name-"+e.file,std::string{});
                    notice("OneBot: macro deleted");
                }
                self->loadRecords();
            },true,true);
    }
    bool setup(CCLabelBMFont* footer) {
        if(!Popup::init(365.f,250.f)) return false;
        this->setTitle("OneBot Macros");
        status=footer;
        folder=std::filesystem::path(Mod::get()->getSaveDir().native());
        if(auto p=PlayLayer::get();p && p->m_level) {
            current=filename(p->m_level);
            if(catalog::inspect(folder,current))
                Mod::get()->setSavedValue("name-"+current,std::string(p->m_level->m_levelName.c_str()));
        }
        for(int i=0;i<pageSize;++i) {
            float y=194.f-42.f*i;
            auto bg=CCLayerColor::create({0,0,0,60},333,39);
            bg->setPosition({16,y-19});
            m_mainLayer->addChild(bg,1);
            lines[i]={label(26,y+7),label(26,y-8),
                action("Delete",309,y,true,[this,i](auto){confirm(i);})};
            lines[i].detail->setColor({255,211,114});
        }
        prev=action("Prev",55,23,false,[this](auto){--page;refresh();});
        next=action("Next",310,23,false,[this](auto){++page;refresh();});
        counter=label(182.5f,23,true);
        empty=label(182.5f,130,true);
        loadRecords();
        return true;
    }
public:
    static void open(CCLabelBMFont* footer) {
        auto popup=new MacroBrowser();
        if(!popup->setup(footer)) {delete popup;return;}
        popup->autorelease();
        popup->show();
    }
};

}

class $modify(OneBotPlay, PlayLayer) {
    void postUpdate(float dt) {
        PlayLayer::postUpdate(dt);
        // GD ignores pause requests during the death animation. Wait for
        // a live frame after Auto-Retry instead of letting it loop unattended.
        if(bot.pauseAfterDeath==this && m_player1 && !m_player1->m_isDead) {
            bot.pauseAfterDeath=nullptr;
            if(!m_isPaused) pauseGame(false);
            notice("OneBot: no progress. Best macro kept",true);
        }
        if(bot.owner==this && bot.mode==Mode::Learn) bot.scene.draw();
    }
    void resetLevel() {
        if (bot.owner == this) bot.release();
        PlayLayer::resetLevel();
        if (bot.owner == this) bot.restart();
    }
    void destroyPlayer(PlayerObject* player, GameObject* cause) {
        int obstacle=(bot.owner==this && cause) ? cause->m_objectID : 0;
        PlayLayer::destroyPlayer(player, cause);
        if (bot.owner == this && player && player->m_isDead) bot.finish(false,obstacle);
    }
    void levelComplete() {
        if (bot.owner == this) bot.finish(true);
        PlayLayer::levelComplete();
    }
    void onExit() {
        if (bot.owner == this || bot.pauseAfterDeath == this) bot.stop();
        PlayLayer::onExit();
    }
};

class $modify(OneBotGame, GJBaseGameLayer) {
    void processCommands(float dt, bool half, bool last) {
        GJBaseGameLayer::processCommands(dt, half, last);
        if (bot.owner == static_cast<GJBaseGameLayer*>(this)) bot.step();
    }
    void handleButton(bool down, int button, bool p1) {
        if (bot.owner == static_cast<GJBaseGameLayer*>(this) && bot.running && !bot.injecting && button == 1 && p1) {
            if (!down) return; // ignore stale releases from the previous attempt
            bot.stop();
            notice("OneBot: manual control");
        }
        GJBaseGameLayer::handleButton(down, button, p1);
    }
};

class $modify(OneBotPause, PauseLayer) {
    void customSetup() {
        PauseLayer::customSetup();
        auto size = CCDirector::sharedDirector()->getWinSize();
        auto menu = CCMenu::create();
        menu->setID("controls"_spr);
        menu->setPosition({size.width * .5f, 20.f});
        auto add = [&](char const* text, float x, SEL_MenuHandler action, char const* texture) {
            auto sprite = ButtonSprite::create(text, 95, 0, .7f, true, "bigFont.fnt", texture, 32.f);
            sprite->setScale(.58f);
            auto btn = CCMenuItemSpriteExtra::create(sprite, this, action);
            btn->setPosition({x, 0.f});
            menu->addChild(btn);
        };
        add("Learn", -102.f, menu_selector(OneBotPause::learn), "GJ_button_01.png");
        add("Replay", -34.f, menu_selector(OneBotPause::replay), "GJ_button_05.png");
        add("Stop", 34.f, menu_selector(OneBotPause::halt), "GJ_button_06.png");
        add("Macros", 102.f, menu_selector(OneBotPause::macros), "GJ_button_04.png");
        std::string status = "OneBot 0.8.0  OFF";
        if (bot.owner && bot.owner == PlayLayer::get()) {
            status = bot.mode == Mode::Learn ?
                fmt::format("OneBot LEARN  Try {}",bot.search.attempts) : "OneBot REPLAY";
            status += fmt::format("  Best {:.2f}s", bot.best.ticks / 240.);
        }
        auto label = CCLabelBMFont::create(status.c_str(), "goldFont.fnt");
        label->setID("status"_spr);
        label->setScale(.34f);
        label->setPosition({0.f, -14.f});
        menu->addChild(label);
        addChild(menu, 100);
    }
    void macros(CCObject*) {
        MacroBrowser::open(static_cast<CCLabelBMFont*>(getChildByIDRecursive("status"_spr)));
    }
    void learn(CCObject* sender) {
        if (bot.start(PlayLayer::get(), Mode::Learn)) onRestart(sender);
    }
    void replay(CCObject* sender) {
        if (bot.start(PlayLayer::get(), Mode::Replay)) onRestart(sender);
    }
    void halt(CCObject* sender) {
        bot.stop();
        notice("OneBot: off");
        onResume(sender);
    }
};
