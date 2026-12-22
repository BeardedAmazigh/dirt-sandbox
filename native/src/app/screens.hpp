// The game's screens (Phase 6.8b), as the browser draws them: the pause menu (menu.ts: Esc while driving; resume,
// garage, reset, settings, audio, controls) and the welcome screen and garage (welcome.ts: the title over the live
// valley, the fleet on a rail of cards with pictures taken in the game, the chosen machine's story, figures and
// controls), and the short loading screen while those pictures are taken.
#pragma once

#include "app/hud.hpp"
#include "app/settings.hpp"

#include <imgui.h>

#include <span>
#include <string>
#include <vector>

namespace app::screens {

// ---- The pause menu (menu.ts GameMenu).
enum class Page { main, settings, audio, controls, multiplayer };
struct Menu {
    bool open = false;
    Page page = Page::main;
    std::string auto_level;  // menu.ts autoLevel: what GRAPHICS AUTO chose ("MEDIUM 80%"), shown on its button
    double auto_ui = 1;      // what INTERFACE SIZE AUTO chose for this window, shown on its button
    char name[25] = {};      // MULTIPLAYER: this player's name, the code to join
    char code[8] = {};
    /// Esc: back a page, then resume (menu.ts keydown).
    void escape() {
        if (page == Page::main) open = false;
        else page = Page::main;
    }
    void show() {
        open = true;
        page = Page::main;
    }
};
enum class Action { none, resume, garage, reset, quit, host, join, leave };
/// What the MULTIPLAYER page shows of a game in progress (docs/NATIVE_MULTIPLAYER.md).
struct NetView {
    bool active = false, host = false;
    std::string code, status;
    std::vector<std::string> players;  // "name Â· machine"
};
/// Draws the menu; `changed` is set when a setting changed (to apply and save).
Action draw_menu(const hud::Fonts& f, Menu& m, Settings& s, bool& changed, const std::string& machine, const NetView& net = {});

// ---- The welcome screen and garage (welcome.ts).
/// What the screen shows of a machine (ShowMachine), and its picture (0: not taken).
struct Card {
    hud::Info info;
    double mass_t = 0;
    ImTextureID picture = 0;
    ImVec2 uv0{0, 0}, uv1{1, 1};
};
struct Garage {
    bool open = false;
    bool started = false;  // driven once: Esc goes back to the machine being driven
    size_t selected = 0;
    bool scroll = true;    // bring the selected card into view
};
struct GarageResult {
    int select = -1;   // a card was clicked
    bool drive = false;
    bool layout = false;  // the keyboard choice changed (in the settings)
};
GarageResult draw_garage(const hud::Fonts& f, Garage& g, std::span<const Card> cards, Settings& s);

/// The loading screen (the pictures being taken behind it): `done` of `total`.
void draw_loading(const hud::Fonts& f, size_t done, size_t total);

}  // namespace app::screens
