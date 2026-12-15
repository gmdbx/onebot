#include "planner.hpp"
#include "lookahead.hpp"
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
    if (p->m_isDart || p->m_isShip) return Kind::Flight;
    if (p->m_isRobot) return Kind::Hold;
    return Kind::Tap;
}

bool isOrb(GameObjectType type) {
    using T = GameObjectType;
    switch (type) {
        case T::YellowJumpRing: case T::PinkJumpRing: case T::RedJumpRing:
        case T::GreenRing: case T::GravityRing: case T::DropRing:
        case T::DashRing: case T::GravityDashRing: case T::SpiderOrb:
        case T::CustomRing: case T::TeleportOrb: return true;
        default: return false;
    }
}

bool active(GameObject* o) {
    return o && !o->m_isGroupDisabled && !o->m_isGroupDisabledTemp &&
           !o->m_isDisabled && !o->m_isNoTouch;
}

// Index once. Use array indices, not retained pointers to level objects.
struct SceneIndex {
    struct Entry { float x; unsigned index; int id; };
    std::vector<Entry> entries;
    int previousTick = -1;
    float previousX = 0.f;
    float speed = 1.30f;
    WaveForecast forecast;
    FlightPlan path;
    int predicted = 0, pathStart = -100, reuse = 0;
    float expectedX = 0, expectedY = 0, lastDx = 0, lastDy = 0;
    void reset() {
        previousTick = -1;
        predicted = reuse = 0;
    }
    void build(PlayLayer* layer) {
        entries.clear();
        auto objects = layer->m_objects;
        if (!objects) return;
        for (unsigned i = 0; i < objects->count(); ++i) {
            auto o = static_cast<GameObject*>(objects->objectAtIndex(i));
            if (!o) continue;
            auto type = o->m_objectType;
            if (type != GameObjectType::Solid && type != GameObjectType::Hazard &&
                type != GameObjectType::AnimatedHazard && type != GameObjectType::Slope &&
                !isOrb(type)) continue;
            float x = o->getPositionX();
            if (std::isfinite(x)) entries.push_back({x, i, o->m_uniqueID});
        }
        std::sort(entries.begin(), entries.end(), [](auto a, auto b) { return a.x < b.x; });
    }

    void fly(PlayLayer* layer, Planner& planner, int tick, std::size_t sent) {
        auto p = layer->m_player1;
        const float x = p->getPositionX(), y = p->getPositionY();
        const bool mini = p->m_vehicleSize < .85f;
        const float forward = p->m_isGoingLeft ? -1.f : 1.f;
        const float up = p->m_isUpsideDown ? -1.f : 1.f;
        const float dx = forward*speed, dy = up*speed*(mini ? 2.f : 1.f);
        int age = tick-pathStart;
        if (age < 0 || age >= reuse || std::abs(lastDx-dx) > .05f ||
            std::abs(lastDy-dy) > .08f || std::abs(x-expectedX) > 1.f ||
            std::abs(y-expectedY) > 1.f) {
            forecast.walls.clear();
            float reach = speed*WaveForecast::horizon+100.f;
            auto it = std::lower_bound(entries.begin(),entries.end(),x-reach,
                [](Entry const& e, float v){return e.x<v;});
            auto objects = layer->m_objects;
            for (; it!=entries.end() && it->x<=x+reach; ++it) {
                if (it->index >= objects->count()) continue;
                auto o = static_cast<GameObject*>(objects->objectAtIndex(it->index));
                if (!active(o) || o->m_uniqueID!=it->id || o->m_isPassable ||
                    isOrb(o->m_objectType)) continue;
                auto const& box = o->getObjectRect();
                float l = box.getMinX(), r = box.getMaxX();
                float b = box.getMinY(), h = box.getMaxY();
                bool slope = o->m_objectType == GameObjectType::Slope;
                float radius = slope ? 0.f : o->getObjectRadius();
                if (radius > 0) {
                    l = o->getPositionX()-radius;
                    r = o->getPositionX()+radius;
                    b = o->getPositionY()-radius;
                    h = o->getPositionY()+radius;
                }
                if (forward < 0) std::swap(l,r);
                if (up < 0) std::swap(b,h);
                Barrier wall{forward*(l-x),forward*(r-x),up*(b-y),up*(h-y)};
                if (wall.right < -9 || wall.left > speed*WaveForecast::horizon+9 ||
                    wall.high < -std::abs(dy)*WaveForecast::horizon-24 ||
                    wall.low > std::abs(dy)*WaveForecast::horizon+24) continue;
                if (slope) {
                    wall.shape = o->slopeFloorTop() == (up > 0) ? Barrier::Floor : Barrier::Ceiling;
                    wall.startY = up*(float(o->slopeYPos(l))-y);
                    wall.endY = up*(float(o->slopeYPos(r))-y);
                } else if (radius > 0) wall.shape = Barrier::Disc;
                forecast.walls.push_back(wall);
            }
            path = forecast.predict(speed,mini,sent%2,planner.forecastMargin());
            ++predicted;
            pathStart = tick;
            age = 0;
            reuse = std::clamp(path.steps/3,1,8);
            lastDx = dx;
            lastDy = dy;
        }
        bool down = age < path.steps ? path.held(age) : bool(sent%2);
        if (age < path.steps) planner.fly(tick,sent,down);
        expectedX = x+dx;
        expectedY = y+(down ? dy : -dy);
    }

    void scan(PlayLayer* layer, Planner& planner, int tick, std::size_t sent) {
        auto p = layer->m_player1;
        float x = p->getPositionX(), y = p->getPositionY();
        if (previousTick >= 0 && tick > previousTick) {
            auto delta = std::abs(x - previousX) / (tick - previousTick);
            if (delta > .45f && delta < 3.f) speed = delta;
        } else speed = 1.30f;
        previousTick = tick;
        previousX = x;
        auto source = p->m_isDashing && p->m_dashRing ? p->m_dashRing->m_uniqueID : -1;
        planner.dashFrame(tick, p->m_isDashing, source, sent);
        bool cube = !p->m_isDashing && !p->m_isShip && !p->m_isDart && !p->m_isBird &&
                    !p->m_isBall && !p->m_isSpider && !p->m_isSwing && !p->m_isRobot;
        planner.observeGround(tick, cube, p->m_isOnGround, p->m_isDart && !p->m_isDashing);
        if (p->m_controlsDisabled && !p->m_isDashing) return;
        bool touching = false;
        auto contact = [&](GameObject* o) {
            if (!active(o) || !isOrb(o->m_objectType)) return;
            if (std::abs(o->getPositionX() - x) > 85.f ||
                std::abs(o->getPositionY() - y) > 85.f) return;
            if (p->m_isDashing && (std::abs(o->getPositionX() - x) > 25.f ||
                                    std::abs(o->getPositionY() - y) > 25.f)) return;
            touching = true;
            bool dash = o->m_objectType == GameObjectType::DashRing ||
                        o->m_objectType == GameObjectType::GravityDashRing;
            planner.touch(tick, o->m_uniqueID, dash, p->m_usedRings.contains(o->m_uniqueID));
        };
        // Actual contacts include moving orbs, even far from their initial positions.
        if (auto rings = p->m_touchingRings) {
            for (unsigned i = 0; i < rings->count(); ++i)
                contact(static_cast<GameObject*>(rings->objectAtIndex(i)));
        }
        auto objects = layer->m_objects;
        if (!objects || p->m_isSideways) return;
        bool ground = !p->m_isDashing && p->m_isOnGround && !p->m_isOnSlope && !p->m_isShip &&
                      !p->m_isDart && !p->m_isBird && !p->m_isBall &&
                      !p->m_isSpider && !p->m_isSwing && planner.canJump(tick);
        Lookahead view{speed, p->m_vehicleSize < .85f ? 9.f : 15.f};
        float reach = ground ? 220.f : 55.f;
        auto it = std::lower_bound(entries.begin(), entries.end(), x - reach,
            [](Entry const& e, float v) { return e.x < v; });
        for (; it != entries.end() && it->x <= x + reach; ++it) {
            if (it->index >= objects->count()) continue;
            auto o = static_cast<GameObject*>(objects->objectAtIndex(it->index));
            if (!active(o) || it->id != o->m_uniqueID) continue;
            if (isOrb(o->m_objectType)) {
                if (ground) view.orb((o->getPositionX() - x) * (p->m_isGoingLeft ? -1.f : 1.f),
                                     (o->getPositionY() - y) * (p->m_isUpsideDown ? -1.f : 1.f));
                // Some contacts exist only between two calls to processCommands.
                if (std::abs(o->getPositionX() - x) <= 17.f &&
                    std::abs(o->getPositionY() - y) <= 21.f) contact(o);
                continue;
            }
            if (!ground || o->m_isPassable || o->m_objectType == GameObjectType::Slope) continue;
            auto const& box = o->getObjectRect();
            float left = box.getMinX() - x, right = box.getMaxX() - x;
            float low = box.getMinY() - y, high = box.getMaxY() - y;
            if (p->m_isGoingLeft) { std::swap(left, right); left = -left; right = -right; }
            if (p->m_isUpsideDown) { std::swap(low, high); low = -low; high = -high; }
            view.obstacle(left, right, low, high, o->m_objectType == GameObjectType::Solid);
        }
        if (ground && !touching && view.jump()) planner.obstacle(tick, p->m_isRobot);
        if (!touching && p->m_isDart && planner.canForecast(tick,sent))
            fly(layer,planner,tick,sent);
        else reuse = 0;
    }
};

struct Session {
    PlayLayer* owner = nullptr;
    Mode mode = Mode::Off;
    Planner planner;
    SceneIndex scene;
    Cursor cursor;
    std::string fileName;
    int tick = -1;
    int skipped = 0, late = 0;
    std::vector<int> emitted;
    bool stalled = false;
    bool running = false;
    bool injecting = false;

    void press(bool down) {
        injecting = true;
        owner->handleButton(down, 1, true);
        injecting = false;
    }
    void release() {
        running = false;
        if (cursor.held) press(false);
        cursor = {};
    }
    void stop() {
        release();
        stalled = false;
        mode = Mode::Off;
        owner = nullptr;
    }
    void restart() {
        if (stalled) return;
        if (!supported(owner)) {
            stop();
            return;
        }
        tick = -1;
        skipped = late = 0;
        emitted.clear();
        cursor = {};
        scene.reset();
        if (mode == Mode::Learn) planner.plan(true);
        else planner.trial = planner.best.edges;
        running = true;
    }
    bool start(PlayLayer* p, Mode request) {
        if (request == Mode::Learn && mode == Mode::Learn && p == owner && supported(p)
            && filename(p->m_level) == fileName) {
            // Continue a paused search without throwing away tried timings.
            release();
            if (stalled) planner.stale = 0;
            stalled = false;
            return true;
        }
        stop();
        if (!supported(p)) {
            notice("OneBot: use Classic from 0%, one player, no Practice", true);
            return false;
        }
        fileName = filename(p->m_level);
        auto path = Mod::get()->getSaveDir() / fileName;
        planner = Planner(std::random_device{}());
        if (path.exists()) {
            auto saved = Macro::decode(file::readString(path).unwrapOr(""));
            if (!saved) {
                notice("OneBot: cannot read macro", true);
                return false;
            }
            planner.best = std::move(*saved);
        }
        if (request == Mode::Replay && !planner.best.ticks) {
            notice("OneBot: no macro yet. Try Learn first", true);
            return false;
        }
        if (request == Mode::Learn && planner.best.complete) {
            notice("OneBot: already solved. Use Replay");
            return false;
        }
        if (request == Mode::Learn) scene.build(p);
        mode = request;
        owner = p;
        return true;
    }
    void step() {
        if (!running || owner->m_isPaused || !owner->m_player1 || owner->m_player1->m_isDead) return;
        if (!supported(owner)) { stop(); return; }
        // Half steps may revisit the same 240 Hz tick. Consume each edge once.
        double time = owner->m_gameState.m_levelTime;
        if (!std::isfinite(time) || time < 0) return;
        if (time >= limit / 240.0) { stop(); return; }
        int now = static_cast<int>(std::lround(time * 240.0));
        if (now <= tick) return;
        if (tick >= 0) skipped += now - tick - 1;
        tick = now;
        if (mode == Mode::Replay && tick >= planner.best.ticks) {
            stop();
            notice("OneBot: replay finished");
            return;
        }
        if (mode == Mode::Learn) scene.scan(owner, planner, tick, cursor.next);
        cursor.advance(planner.trial, tick, [this](bool down) {
            if (planner.trial[cursor.next-1] != tick) ++late;
            emitted.push_back(tick);
            press(down);
        });
    }
    void finish(bool won, int objectId = -1) {
        if (!running) return;
        release();
        if (mode == Mode::Replay) { stop(); return; }
        // Save the inputs actually delivered to GD, even if the level clock jumped.
        planner.trial = emitted;
        auto at = [&](std::size_t n) { return emitted.size() >= n ? emitted[emitted.size()-n] : -1; };
        auto const& dash = planner.lastDash();
        if (auto player = owner->m_player1) {
            log::info("OneBot try {}: tick {} xy {:.1f},{:.1f} object {} ground {} "
                      "tail {} {} {} {} dash {} {} gaps {} late {} forecasts {}",
                      planner.attempts, tick, player->getPositionX(), player->getPositionY(),
                      objectId, planner.lastGround(), at(4), at(3), at(2), at(1),
                      dash.press, dash.end, skipped, late, scene.predicted);
        }
        if (owner->m_player1 && planner.finish(tick + 1, form(owner->m_player1), won)) {
            auto path = Mod::get()->getSaveDir() / fileName;
            if (file::writeStringSafe(path, planner.best.encode()).isErr()) {
                notice("OneBot: failed to save macro", true);
                stop();
                return;
            }
            log::info("OneBot saved {} at tick {}", fileName, tick);
            if (won) notice("OneBot: complete macro saved!");
        }
        if (won) stop();
        else if (planner.stale >= Planner::maxStale) {
            auto layer = owner;
            stalled = true;
            Loader::get()->queueInMainThread([layer] {
                if (PlayLayer::get() != layer || !layer || layer->m_isPaused) return;
                layer->pauseGame(false);
                notice("OneBot paused. Press Learn to continue", true);
            });
        }
    }
};
Session bot;
}

class $modify(OneBotPlay, PlayLayer) {
    void resetLevel() {
        if (bot.owner == this) bot.release();
        PlayLayer::resetLevel();
        if (bot.owner == this) bot.restart();
    }
    void destroyPlayer(PlayerObject* player, GameObject* cause) {
        int objectId = (bot.owner == this && cause) ? cause->m_objectID : -1;
        PlayLayer::destroyPlayer(player, cause);
        if (bot.owner == this && player && player->m_isDead) bot.finish(false, objectId);
    }
    void levelComplete() {
        if (bot.owner == this) bot.finish(true);
        PlayLayer::levelComplete();
    }
    void onExit() {
        if (bot.owner == this) bot.stop();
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
        add("Learn", -68.f, menu_selector(OneBotPause::learn), "GJ_button_01.png");
        add("Replay", 0.f, menu_selector(OneBotPause::replay), "GJ_button_05.png");
        add("Stop", 68.f, menu_selector(OneBotPause::halt), "GJ_button_06.png");
        std::string status = "OneBot 0.4.0  OFF";
        if (bot.owner && bot.owner == PlayLayer::get()) {
            status = bot.stalled ? "OneBot PAUSED" :
                     (bot.mode == Mode::Learn ? "OneBot LEARN" : "OneBot REPLAY");
            status += fmt::format("  Best {:.2f}s", bot.planner.best.ticks / 240.);
            if (bot.mode == Mode::Learn)
                status += fmt::format("  Try {}  Stuck {}/{}", bot.planner.attempts,
                                      bot.planner.stale, Planner::maxStale);
        }
        auto label = CCLabelBMFont::create(status.c_str(), "goldFont.fnt");
        label->setScale(.34f);
        label->setPosition({0.f, -14.f});
        menu->addChild(label);
        addChild(menu, 100);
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
