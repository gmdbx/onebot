#pragma once
#include "trajectory.hpp"
#include <bitset>
#include <limits>

namespace onebot {

enum class Form { Cube, Robot, Ball, Spider, Ship, UFO, Wave, None };
enum class Effect { Yellow, Pink, Red, Blue, Green, Drop, Spider, Dash, GravityDash };
struct Ring {
    float x,y;
    Effect effect;
    bool pad = false;
};
struct Motion {
    Form mode = Form::Cube;
    float speed = 1.3f, vy = 0, gravity = 1;
    bool mini = false, grounded = true, held = false;
    int thrust = 0;
    float shipUp = .037f, shipDown = .031f;
    float jump = 2.78f, fall = .058f;
};

struct Route {
    static constexpr int maxSteps = 160;
    std::bitset<maxSteps> down;
    std::array<float,maxSteps+1> y{};
    int steps = 0;
    bool held(int i) const { return i>=0 && i<steps && down[i]; }
};

// World space in a frame where forward is right, initial gravity is down.
// Rebuild the collision bands once, then share them across all branches.
class Predictor {
    static constexpr int H = Route::maxSteps, width = 32;
    struct Band { float low,high; bool solid, slope, core; };
    struct State {
        float y=0, v=0, sign=1;
        bool ground=false, held=false;
        int burn=0;
        std::uint32_t used=0;
        float cost=0;
        std::bitset<H> keys;
    };
    struct Column { std::vector<Band> bands; std::uint32_t rings=0; };
    std::array<Column,H+1> columns;
    std::array<State,width> current;
    std::array<State,2*width> options;
    Motion m;
    float half=15;
    int horizon=H;

    void prepare() {
        for(int i=0;i<=horizon;i++) {
            columns[i].bands.clear();
            columns[i].rings=0;
        }
        for(auto const& w:wave.walls) {
            if(!std::isfinite(w.left) || !std::isfinite(w.right)) continue;
            int first=int(std::clamp((w.left-half)/m.speed,0.f,float(horizon)));
            int last=int(std::clamp((w.right+half)/m.speed+1,0.f,float(horizon)));
            for(int t=first;t<=last;++t) {
                float lo,hi,x=t*m.speed;
                if(!w.band(x,half,lo,hi) || !std::isfinite(lo) || !std::isfinite(hi)) continue;
                bool core = x+half*.27f>w.left && x-half*.27f<w.right;
                bool slope = w.shape==Barrier::Floor || w.shape==Barrier::Ceiling;
                columns[t].bands.push_back({lo,hi,w.solid,slope,core});
            }
        }
        for(unsigned i=0;i<rings.size() && i<32;++i) {
            auto const& r=rings[i];
            for(int t=0;t<=horizon;++t)
                if(std::abs(t*m.speed-r.x)<=half+(r.pad?10:12))
                    columns[t].rings |= 1u<<i;
        }
    }

    bool teleport(State& a,int t) const {
        float distance=1e6f;
        for(auto b:columns[t].bands) {
            if(!b.solid || !b.core) continue;
            float gap=a.sign>0 ? b.low-half-a.y : a.y-b.high-half;
            if(gap>0 && gap<distance) distance=gap;
        }
        if(distance>600) return false;
        a.y+=distance*a.sign;
        a.sign=-a.sign;
        a.v=0;
        a.ground=true;
        return true;
    }

    bool step(State& a,int t,bool hold) const {
        bool press=hold && !a.held;
        if(hold!=a.held) a.cost+=hold ? .85f : .08f;
        a.held=hold;
        a.keys[t]=hold;
        float scale=m.mini?.77f:1.f;
        float g=m.fall*m.gravity;
        bool impulse=false;
        auto bits=columns[t].rings & ~a.used;
        for(unsigned j=0;bits;++j,bits>>=1) {
            if(!(bits&1)) continue;
            auto const& r=rings[j];
            if((!press && !r.pad) || std::abs(a.y-r.y)>half+(r.pad?5:12)) continue;
            a.used|=1u<<j;
            float boost=scale*(r.pad?3.7f:2.86f);
            switch(r.effect) {
                case Effect::Pink: boost*=.71f; break;
                case Effect::Red: boost*=1.24f; break;
                case Effect::Blue: a.sign*=-1; boost*=.38f; break;
                case Effect::Green: a.sign*=-1; break;
                case Effect::Drop: boost=-3.6f; break;
                case Effect::Spider:
                    if(!teleport(a,t)) return false;
                    boost=0;
                    break;
                case Effect::Dash: case Effect::GravityDash:
                    // The live dash controller takes over at actual contact.
                    boost=0;
                    break;
                default: break;
            }
            a.v=a.sign*boost;
            a.burn=0;
            impulse=true;
            break;
        }
        if(!impulse) {
            switch(m.mode) {
                case Form::Ship:
                    a.v=std::clamp(a.v+(hold?m.shipUp:-m.shipDown)*m.gravity,-2.8f,2.8f);
                    break;
                case Form::UFO:
                    if(press) a.v=2.16f*scale;
                    else a.v=std::max(-2.9f,a.v-g*.79f);
                    break;
                case Form::Ball:
                    if(press && a.ground) {
                        a.sign=-a.sign;
                        a.v=-a.sign*.65f;
                    }
                    a.v-=a.sign*g*.86f;
                    break;
                case Form::Spider:
                    if(press && a.ground && !teleport(a,t)) return false;
                    a.v-=a.sign*g;
                    break;
                case Form::Robot:
                    if(press && a.ground) a.burn=53;
                    if(!hold) a.burn=0;
                    if(a.burn>0) { a.v=a.sign*2.08f*scale; --a.burn; }
                    else a.v-=a.sign*g;
                    break;
                case Form::Cube:
                    if(hold && a.ground) a.v=a.sign*m.jump;
                    a.v-=a.sign*g;
                    break;
                default: return false;
            }
        }
        float old=a.y;
        a.v=std::clamp(a.v,-3.9f,3.9f);
        a.y+=a.v;
        bool wasOn=a.ground;
        a.ground=false;
        // Solve supporting faces before side hits, including adjacent tiles.
        for(auto b:columns[t+1].bands) {
            if(!b.solid) continue;
            float tol=b.slope && wasOn ? m.speed*2+1.f : .55f;
            float floor=b.high+half, roof=b.low-half;
            if((a.sign>0 || m.mode==Form::Ship) && a.v<=0 && old>=floor-tol &&
               a.y<=floor+(b.slope?tol:0.f)) {
                a.y=floor; a.v=0; a.ground=true;
            } else if((a.sign<0 || m.mode==Form::Ship) && a.v>=0 && old<=roof+tol &&
                      a.y>=roof-(b.slope?tol:0.f)) {
                a.y=roof; a.v=0; a.ground=true;
            }
        }
        float space=20.f;
        for(auto b:columns[t+1].bands) {
            float gap=std::max(b.low-a.y,a.y-b.high)-half;
            if(b.solid) {
                if(b.core && gap < -half*.72f) return false;
                if(gap<-.1f && b.core && (a.sign>0 ? a.y<b.low : a.y>b.high)) return false;
                if(m.mode==Form::Ship || m.mode==Form::UFO) space=std::min(space,std::max(0.f,gap));
            } else {
                if(gap<=0) return false;
                space=std::min(space,gap);
            }
        }
        if(a.sign>0 && a.y < -310.f) return false;
        float nearCost=20-space;
        a.cost+=nearCost*nearCost*.002f;
        if(m.mode==Form::Ship || m.mode==Form::UFO)
            a.cost+=std::abs(a.y)*.0015f+std::abs(a.v)*.025f;
        else if(!a.ground) a.cost+=.006f;
        return true;
    }

    static bool similar(State const& l, State const& r) {
        return l.sign==r.sign && l.ground==r.ground && l.held==r.held &&
               std::abs(l.y-r.y)<3.f && std::abs(l.v-r.v)<.14f &&
               std::abs(l.burn-r.burn)<6 && l.used==r.used;
    }
public:
    WaveForecast wave;
    std::vector<Ring> rings;
    std::vector<std::pair<float,float>> stops;

    // At a live dash use the measured direction. Check the straight hold
    // first, then compare release arcs only if an impact precedes the stop.
    Route dash(Motion const& state, float rise) const {
        Route best;
        constexpr int span=64;
        float size=state.mini?9.f:15.f;
        for(int release=span;release>=0;release-=2) {
            Route candidate;
            float v=0;
            for(int i=0;i<span;++i) {
                bool hold=i<release;
                float x=(i+1)*state.speed;
                if(!hold) v=std::max(-3.9f,v-state.fall*state.gravity);
                float y=candidate.y[i]+(hold?rise:v);
                bool stop=false, hit=false;
                if(hold) for(auto [sx,sy]:stops)
                    if(std::abs(sx-x)<=size+14 && std::abs(sy-y)<=size+14) stop=true;
                if(stop && release==span) {
                    candidate.down[i]=true;
                    candidate.y[i+1]=y;
                    candidate.steps=i+1;
                    return candidate;
                }
                for(auto const& w:wave.walls) {
                    float lo,hi;
                    if(!w.band(x,w.solid?size*.3f:size,lo,hi)) continue;
                    if(!hold && w.solid && candidate.y[i]>=hi+size-.2f && y<hi+size) {
                        y=hi+size;
                        v=0;
                    }
                    if(y+size>lo+.1f && y-size<hi-.1f) {hit=true;break;}
                }
                if(hit) break;
                candidate.down[i]=hold;
                candidate.y[i+1]=y;
                candidate.steps=i+1;
            }
            if(candidate.steps>best.steps) best=candidate;
            if(best.steps==span) break;
        }
        return best;
    }

    Route predict(Motion initial) {
        Route result;
        m=initial;
        if(!(m.speed>.35f && m.speed<=3.f) || !std::isfinite(m.vy) ||
           m.mode==Form::None) return result;
        if(m.mode==Form::Wave) {
            auto f=wave.predict(m.speed,m.mini,m.held);
            result.steps=f.steps;
            for(int i=0;i<f.steps;++i) {
                result.down[i]=f.held(i);
                result.y[i+1]=result.y[i]+(f.held(i)?1:-1)*m.speed*(m.mini?2:1);
            }
            return result;
        }
        half=m.mini?9.f:15.f;
        if(m.mode==Form::Ship) half*=.78f;
        horizon=(m.mode==Form::Ship || m.mode==Form::UFO) ? 96 : H;
        prepare();
        State start;
        start.ground=m.grounded;
        start.v=m.vy;
        start.held=m.held;
        start.burn=m.thrust;
        current[0]=start;
        int count=1;
        constexpr int interval=4;
        for(int t=0;t<horizon;t+=interval) {
            int n=0;
            for(int i=0;i<count;++i) {
                auto const& p=current[i];
                bool choose=m.mode==Form::Ship || m.mode==Form::UFO || p.ground ||
                            p.burn>0 || (columns[t].rings & ~p.used);
                for(int d=0;d<=(choose?1:0);++d) {
                    State a=p;
                    int j=t;
                    while(j<t+interval && step(a,j,d!=0)) ++j;
                    if(j==t+interval) options[n++]=a;
                    else if(j>result.steps) { result.steps=j; result.down=a.keys; }
                }
            }
            if(!n) break;
            std::sort(options.begin(),options.begin()+n,[](auto const& a,auto const& b){return a.cost<b.cost;});
            count=0;
            // Reserve a slot per predicted height before filling remaining
            // slots. Otherwise late, cheap jumps crowd out long robot holds.
            std::bitset<128> seen;
            std::bitset<2*width> chosen;
            for(int pass=0;pass<2 && count<width;++pass) {
                for(int i=0;i<n && count<width;++i) {
                    if(chosen[i]) continue;
                    int bin=int(std::clamp((options[i].y+options[i].v*6.f)/8.f+64,0.f,127.f));
                    if(!pass && seen[bin]) continue;
                    bool duplicate=false;
                    if(pass) for(int j=0;j<count;++j)
                        if(similar(options[i],current[j])) {duplicate=true;break;}
                    if(!duplicate) {
                        seen[bin]=true;
                        chosen[i]=true;
                        current[count++]=options[i];
                    }
                }
            }
            result.down=current[0].keys;
            result.steps=t+interval;
        }
        // Recreate only the winning curve for live feedback and rendering.
        for(int t=0;t<result.steps;++t) {
            step(start,t,result.down[t]);
            result.y[t+1]=start.y;
        }
        return result;
    }
};
}
