#include "planner.hpp"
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

struct Session {
    PlayLayer* owner = nullptr;
    Mode mode = Mode::Off;
    Planner planner;
    Cursor cursor;
    std::string fileName;
    int tick = -1;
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
        mode = Mode::Off;
        owner = nullptr;
    }
    void restart() {
        if (!supported(owner)) {
            stop();
            return;
        }
        tick = -1;
        cursor = {};
        if (mode == Mode::Learn) planner.plan();
        else planner.trial = planner.best.edges;
        running = true;
    }
    bool start(PlayLayer* p, Mode request) {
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
        tick = now;
        if (mode == Mode::Replay && tick >= planner.best.ticks) {
            stop();
            notice("OneBot: replay finished");
            return;
        }
        cursor.advance(planner.trial, tick, [this](bool down) { press(down); });
    }
    void finish(bool won) {
        if (!running) return;
        release();
        if (mode == Mode::Replay) { stop(); return; }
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
        PlayLayer::destroyPlayer(player, cause);
        if (bot.owner == this && player && player->m_isDead) bot.finish(false);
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
        std::string status = "OneBot";
        if (bot.owner && bot.owner == PlayLayer::get()) {
            status += bot.mode == Mode::Learn ? "  Learn" : "  Replay";
            status += fmt::format("  Best {:.2f}s", bot.planner.best.ticks / 240.);
        }
        auto label = CCLabelBMFont::create(status.c_str(), "goldFont.fnt");
        label->setScale(.42f);
        label->setPosition({0.f, 19.f});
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
