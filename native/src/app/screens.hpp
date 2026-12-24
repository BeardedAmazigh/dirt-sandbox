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
enum class Page { main, settings, audio, controls, multiplayer, save, load };
/// A saved game as its slot shows it.
struct SaveSlot {
    bool used = false, broken = false;
    std::string what;  // when, the machine, the mission; why it cannot be loaded; "empty"
};
struct Menu {
    bool open = false;
    Page page = Page::main;
    std::string auto_level;  // menu.ts autoLevel: what GRAPHICS AUTO chose ("MEDIUM 80%"), shown on its button
    double auto_ui = 1;      // what INTERFACE SIZE AUTO chose for this window, shown on its button
    char name[25] = {};      // MULTIPLAYER: this player's name, the code to join
    char code[8] = {};
    std::vector<SaveSlot> slots;  // SAVE GAME and LOAD GAME: read when the page is opened
    int slot = 0;                 // the one chosen (Action::save, Action::load)
    int armed = -1;               // clicked once: a second click replaces it, or leaves the game being played
    bool playing = true;          // a game is being played (loading another leaves it)
    bool from_garage = false;     // LOAD GAME opened from the garage: back goes there
    std::string trouble;          // why the last save or load did not work
    /// Esc: back a page, then resume (menu.ts keydown).
    void escape() {
        armed = -1;
        trouble.clear();
        if (page == Page::main || from_garage) open = false;
        else page = Page::main;
    }
    void show(Page p = Page::main) {
        open = true;
        page = p;
        from_garage = p != Page::main;
        armed = -1;
        trouble.clear();
    }
};
enum class Action { none, resume, garage, reset, hangar, quit, host, join, leave, slots, save, load };  // slots: read them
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
    bool saves = false;    // there are saved games: LOAD A SAVED GAME is offered
};
struct GarageResult {
    int select = -1;   // a card was clicked
    bool drive = false;
    bool load = false;    // LOAD A SAVED GAME
    bool layout = false;  // the keyboard choice changed (in the settings)
};
GarageResult draw_garage(const hud::Fonts& f, Garage& g, std::span<const Card> cards, Settings& s);

}  // namespace app::screens
