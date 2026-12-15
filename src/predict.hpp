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
    bool calibrated=false;
    int thrust = 0, commandStride = 1;
    float shipUp = .037f, shipDown = .031f;
    float jump = 2.795f, fall = .05989f;
};

struct Route {
    static constexpr int maxSteps=320, flightSteps=192, dashSteps=128;
    std::array<float,maxSteps+1> x{};
    std::bitset<maxSteps> down;
    std::array<float,maxSteps+1> y{};
    int steps = 0;
    bool held(int i) const { return i>=0 && i<steps && down[i]; }
};

// World space in a frame where forward is right, initial gravity is down.
// Rebuild the collision bands once, then share them across all branches.
class Predictor {
    static constexpr int H = Route::maxSteps, width = 32;
    struct Band { float low,high; bool solid, slope, core, entering; };
    struct State {
        float y=0, v=0, sign=1, launchY=0;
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

    std::array<float,H+1> travel{};
    void prepare() {
        // Classic, in-lane speed portals. Rebuild the tick positions in
        // travel order so every branch shares the same horizontal axis.
        float speed=m.speed;
        std::sort(portals.begin(),portals.end());
        auto portal=portals.begin();
        for(int t=1;t<=horizon;++t) {
            travel[t]=portals.empty() ? t*m.speed : travel[t-1]+speed;
            while(portal!=portals.end() && portal->first<=travel[t]) {
                speed=portal->second;
                ++portal;
            }
        }
        auto firstTick=[&](float x) {
            return int(std::lower_bound(travel.begin(),travel.begin()+horizon+1,x)-travel.begin());
        };
        for(int i=0;i<=horizon;i++) {
            columns[i].bands.clear();
            columns[i].rings=0;
        }
        for(auto const& w:wave.walls) {
            if(!std::isfinite(w.left) || !std::isfinite(w.right)) continue;
            int first=firstTick(w.left-half-.001f);
            int last=std::min(horizon,firstTick(w.right+half+.001f));
            for(int t=first;t<=last;++t) {
                float lo,hi,x=travel[t];
                if(!w.band(x,half,lo,hi) || !std::isfinite(lo) || !std::isfinite(hi)) continue;
                bool core = x+half*.27f>w.left && x-half*.27f<w.right;
                bool slope = w.shape==Barrier::Floor || w.shape==Barrier::Ceiling;
                bool entering=t>0 && travel[t-1]+half<w.left;
                columns[t].bands.push_back({lo,hi,w.solid,slope,core,entering});
            }
        }
        for(unsigned i=0;i<rings.size() && i<32;++i) {
            auto const& r=rings[i];
            float radius=half+(r.pad?10:12);
            for(int t=firstTick(r.x-radius);t<=horizon && travel[t]<=r.x+radius;++t)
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

    // A flat cost above 20 units made every safe-looking jump equally
    // good, including the last possible take-off. Keep rewarding room
    // on both sides of the arc, even for an isolated, low spike.
    static float cubeRisk(float gap) {
        float tight=std::max(0.f,20.f-gap);
        float margin=std::max(0.f,64.f-gap);
        return tight*tight*.002f+margin*margin*.00004f;
    }

    bool step(State& a,int t,bool hold) const {
        if(m.mode==Form::Cube && a.ground) a.launchY=a.y;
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
                    a.v=std::clamp(a.v+a.sign*(hold?m.shipUp:-m.shipDown)*m.gravity,-2.8f,2.8f);
                    break;
                case Form::UFO:
                    if(press) a.v=a.sign*2.16f*scale;
                    else a.v=a.sign*std::max(-2.9f,a.sign*a.v-g*.79f);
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
            float tol=b.slope && wasOn ? (travel[t+1]-travel[t])*2+1.f : .55f;
            float floor=b.high+half, roof=b.low-half;
            if((a.sign>0 || m.mode==Form::Ship) && a.v<=0 && old>=floor-tol &&
               a.y<=floor+(b.slope?tol:0.f)) {
                a.y=floor; a.v=0; a.ground=true;
            } else if((a.sign<0 || m.mode==Form::Ship) && a.v>=0 && old<=roof+tol &&
                      a.y>=roof-(b.slope?tol:0.f)) {
                a.y=roof; a.v=0; a.ground=true;
            }
        }
        float space=m.mode==Form::Cube?64.f:20.f;
        for(auto b:columns[t+1].bands) {
            float gap=std::max(b.low-a.y,a.y-b.high)-half;
            if(b.solid) {
                if(m.mode==Form::Cube && !b.slope) {
                    // Bands already include the full half-width. A cube
                    // cannot climb through a vertical face on the way up.
                    if(gap<-.1f) return false;
                    float lip=a.sign>0 ? b.high+half : b.low-half;
                    if(b.entering && (lip-a.launchY)*a.sign>.1f &&
                       (a.y-lip)*a.sign>=0 && (!a.ground || !wasOn)) {
                        // Favour clearing a raised lip even if input is
                        // late. Seams between flat tiles need no jump.
                        float reserve=gap-std::max(0.f,a.v*a.sign)*4.f;
                        float penalty=std::max(0.f,12.f-reserve);
                        a.cost+=penalty*penalty*.03f;
                    }
                }
                if(b.core && gap < -half*.72f) return false;
                if(gap<-.1f && b.core && (a.sign>0 ? a.y<b.low : a.y>b.high)) return false;
                if(m.mode==Form::Ship || m.mode==Form::UFO) space=std::min(space,std::max(0.f,gap));
            } else {
                if(gap<=0) return false;
                space=std::min(space,gap);
            }
        }
        if(a.sign*a.y < -310.f) return false;
        float nearCost=20-space;
        a.cost+=(m.mode==Form::Cube ? cubeRisk(space) : nearCost*nearCost*.002f);
        if(m.mode==Form::Ship || m.mode==Form::UFO)
            a.cost+=std::abs(a.y)*.0015f+std::abs(a.v)*.025f;
        else if(!a.ground && m.mode!=Form::Cube) a.cost+=.006f;
        return true;
    }

    bool similar(State const& l, State const& r) const {
        // Close velocities can still be different launch ticks. In
        // particular a new ball flip must not evict every older flip.
        bool flight=m.mode==Form::Ship || m.mode==Form::UFO;
        return l.sign==r.sign && l.ground==r.ground && l.held==r.held &&
               std::abs(l.y-r.y)<(flight?1.5f:.6f) &&
               std::abs(l.v-r.v)<(flight?.06f:.025f) &&
               std::abs(l.burn-r.burn)<2 && l.used==r.used;
    }

    // On ordinary cube terrain a jump has no mid-air choices. Try every
    // take-off tick, then merge paths only after they land on the same
    // surface at the same tick. This preserves even single-tick windows.
    struct Landings {
        std::array<State,4> choices;
        int size=0;
        void add(State const& s) {
            int worst=0;
            for(int i=0;i<size;++i) {
                if(std::abs(s.y-choices[i].y)<.1f) {
                    if(s.cost<choices[i].cost) choices[i]=s;
                    return;
                }
                if(choices[i].cost>choices[worst].cost) worst=i;
            }
            if(size<int(choices.size())) choices[size++]=s;
            else if(s.cost<choices[worst].cost) choices[worst]=s;
        }
    };
    std::array<Landings,H> landings;
    Route cubePath(State const& start,int buffer) {
        Route result;
        result.x=travel;
        for(auto& set:landings) set.size=0;
        landings[0].add(start);
        float score=std::numeric_limits<float>::infinity();
        auto consider=[&](State const& s,int length) {
            float cost=s.cost;
            if(!s.ground && s.v<0 && s.y< -35.f) cost+=(-35.f-s.y)*.04f;
            if(length>result.steps || (length==result.steps && cost<score)) {
                score=cost;
                result.steps=length;
                result.down=s.keys;
            }
        };
        // Avoid expanding jumps along flat, unobstructed ground.
        if(start.ground) {
            State walk=start;
            int t=0;
            while(t<horizon && step(walk,t,false) && walk.ground) {
                ++t;
                result.y[t]=walk.y;
            }
            if(t==horizon) { result.steps=t; return result; }
        }
        // A flat runway has just one possible jump arc. Integrate it once
        // and reuse its heights for every launch, still checking each
        // hazard tick. Fall back to the full solver for gaps, pads, slopes
        // or other platforms, including a change in supporting height.
        std::array<float,H+1> arc{}, velocity{}, danger{};
        int duration=0;
        bool runway=start.ground && rings.empty();
        for(int t=1;runway && t<=horizon;++t) {
            bool floor=false;
            danger[t]=-64;
            for(auto b:columns[t].bands) {
                if(b.solid) {
                    if(b.slope || b.high!=-half) { runway=false; break; }
                    floor=true;
                } else if(b.low<=half) danger[t]=std::max(danger[t],b.high+half);
                else { runway=false; break; }
            }
            runway=runway && floor;
        }
        if(buffer && !runway) return {};
        if(runway) {
            float v=m.jump;
            for(int j=1;j<=horizon;++j) {
                v=std::clamp(v-m.fall*m.gravity,-3.9f,3.9f);
                duration=j;
                if(arc[j-1]+v<=0) break;
                arc[j]=arc[j-1]+v;
                velocity[j]=v;
            }
        }
        for(int t=0;t<horizon;++t) {
            auto const& set=landings[t];
            for(int i=0;i<set.size;++i) {
                auto const& prior=set.choices[i];
                for(int jump=0;jump<=(prior.ground?1:0);++jump) {
                    // If the last callback covered multiple ticks, avoid
                    // planning a jump between now and the next callback.
                    if(jump && t>0 && t<m.commandStride) continue;
                    State a=prior;
                    int j=t;
                    bool hit=false;
                    if(runway && jump) {
                        a.keys[t]=true;
                        if(!a.held) a.cost+=.85f;
                        int end=std::min(t+duration,horizon);
                        while(j<end) {
                            int k=j+1-t;
                            float space=arc[k]-danger[j+1];
                            if(space<=0) {hit=true;break;}
                            a.cost+=cubeRisk(space);
                            if(k==2) a.cost+=.08f;
                            ++j;
                        }
                        a.y=arc[j-t];
                        a.v=velocity[j-t];
                        a.ground=a.y==0;
                        a.held=j==t+1;
                    } else {
                        do {
                            if(!step(a,j,jump && j==t)) {hit=true;break;}
                            ++j;
                        } while(j<horizon && !a.ground);
                    }
                    if(!hit && runway && jump) {
                        for(int rest=0;rest<buffer && j<horizon;++rest) {
                            if(!step(a,j,false)) { hit=true; break; }
                            ++j;
                        }
                    }
                    if(j==horizon) consider(a,j);
                    else if(!hit) landings[j].add(a);
                    else if(j>=result.steps) consider(a,j);
                }
            }
        }
        State a=start;
        for(int t=0;t<result.steps;++t) {
            step(a,t,result.down[t]);
            result.y[t+1]=a.y;
        }
        return result;
    }
public:
    WaveForecast wave;
    std::vector<Ring> rings;
    std::vector<std::pair<float,float>> stops;
    std::vector<std::pair<float,float>> portals;
    static float portalSpeed(int id) {
        switch(id) {
            case 200: return 251.16f/240;
            case 201: return 311.58f/240;
            case 202: return 387.42f/240;
            case 203: return 468.f/240;
            case 1334: return 576.f/240;
            default: return 0;
        }
    }

    // At a live dash use the measured direction. Check the straight hold
    // first, then compare release arcs only if an impact precedes the stop.
    Route dash(Motion const& state, float rise) const {
        Route best;
        constexpr int span=Route::dashSteps;
        float size=state.mini?9.f:15.f;
        int firstClear=-1;
        for(int release=span;release>=0;--release) {
            Route candidate;
            float v=0;
            for(int i=0;i<span;++i) {
                bool hold=i<release;
                float x=(i+1)*state.speed;
                candidate.x[i+1]=x;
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
            if(release==span) {
                if(best.steps==span) break;
                // All later releases hit the same obstacle while held.
                release=best.steps+1;
            } else if(candidate.steps==span) {
                // Prefer up to two extra ticks of clearance, but only
                // if those earlier releases also survive the whole arc.
                if(firstClear<0) firstClear=release;
                best=candidate;
            }
            if(firstClear>=0 && release<=firstClear-2) break;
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
                result.x[i+1]=(i+1)*m.speed;
                result.y[i+1]=result.y[i]+(f.held(i)?1:-1)*m.speed*(m.mini?2:1);
            }
            return result;
        }
        half=m.mini?9.f:15.f;
        if(m.mode==Form::Ship) half*=.78f;
        horizon=(m.mode==Form::Ship || m.mode==Form::UFO) ? Route::flightSteps : H;
        prepare();
        result.x=travel;
        State start;
        start.ground=m.grounded;
        start.v=m.vy;
        start.held=m.held;
        start.burn=m.thrust;
        if(m.mode==Form::Cube) {
            // A ring in view should not coarsen the take-off search. Keep
            // the no-extra-tap route if it already clears the entire scene.
            result=cubePath(start,0);
            // Before the first live gravity measurement, allow a jump
            // to take two extra ticks to land. Keep the unbuffered route
            // if tighter timing is essential to clear the whole section.
            if(!m.calibrated && start.ground && rings.empty() && result.steps==H &&
               result.down.count()>1) {
                for(int r:{2,1}) {
                    auto safe=cubePath(start,r);
                    if(safe.steps==H) return safe;
                    if(!safe.steps) break;
                }
            }
            if(rings.empty() || (result.steps==horizon && result.y[horizon]>-60)) return result;
        }
        current[0]=start;
        int count=1;
        // Resolve immediate decisions one physics tick at a time, then
        // thin out the input choices (never the collision checks).
        for(int t=0;t<horizon;) {
            int interval=t<12 ? 1 : (t<40 || m.mode==Form::Cube ? 2 : 4);
            interval=std::min(interval,horizon-t);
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
                    bool ship=m.mode==Form::Ship;
                    float projected=options[i].y+options[i].v*(ship?24.f:6.f);
                    int bin=int(std::clamp(projected/(ship?3.f:8.f)+64,0.f,127.f));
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
            if(t+interval>=result.steps) {
                result.down=current[0].keys;
                result.steps=t+interval;
            }
            t+=interval;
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
