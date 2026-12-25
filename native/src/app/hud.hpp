// The driving HUD (Phase 6.8a), as the browser's hud.ts and topbar.ts draw it: the machine panel (name, model,
// speed, load bar, gear, what has been moved), the controls help (H), the frame-rate line, the credits and the
// bar of machines along the top; and what goes with it in main.ts: each machine's gear and cruise control
// (applyGear) and putting the machine back on its wheels (resetMachine). Key letters follow the keyboard
// layout (keys.ts): the game reads key positions, the labels show what is printed on those keys.
#pragma once

#include "machines/driven.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

struct ImFont;

namespace app::hud {

/// What the panel shows about the machine being driven (hud.ts HudMachine), with its top speed.
struct Info {
    std::string name, model, travel_label, load_label = "BUCKET";
    std::string load_unit = "m\xC2\xB3", moved_unit = "m\xC2\xB3", moved_label = "MOVED";
    bool special = false, no_load = false;
    double speed = 0, load = 0, capacity = 1, moved = 0, top_speed = 0;
};
/// The browser's getters for each machine (excavator.ts, loader.ts, backhoe.ts, dozer.ts, grader.ts, truck.ts,
/// car.ts, crane.ts, recovery.ts, transporter.ts).
Info info_of(machines::Driven::Entry& e);

/// main.ts GEAR_SHARE: each gear's share of the machine's top speed.
inline constexpr std::array<double, 4> GEAR_SHARE{0.25, 0.5, 0.75, 1};
/// A machine's gear (1-4, top by default) and cruise control (main.ts gearOf).
struct Gear {
    int gear = int(GEAR_SHARE.size());
    bool cruise = false;
    double share() const { return GEAR_SHARE[size_t(gear - 1)]; }
};
/// main.ts applyGear: cruise drives on at the gear's speed until S; a chassis's governor holds it to the gear's
/// speed (speedLimit), every other machine takes the stick as a share of it.
void apply_gear(machines::Driven::Entry& e, Gear& g, machines::Input& c);
/// main.ts resetMachine: 1.5 m over the ground where it stands, upright on its heading, still.
void reset_machine(sim::World& world, machines::Driven::Entry& e);

/// One line of a machine's controls (hud.ts HELP): up to two keys (US letters, by position) and what they do;
/// no keys: a heading. `{K}` in the text is a key drawn inline.
struct HelpRow {
    const char* keys;
    const char* text;
};
std::span<const HelpRow> help_for(const std::string& name);
/// The keys every machine shares.
std::span<const HelpRow> common_help();
/// The letter printed on the key at this US position on the player's keyboard (keys.ts keyLabel).
std::string key_label(char us);
/// The menu's keyboard choice: "auto" (the system's layout), "qwerty" or "azerty".
void set_layout(const std::string& l);

struct Fonts {
    ImFont* regular = nullptr;
    ImFont* bold = nullptr;
    ImFont* black = nullptr;  // the heaviest weight (the titles' 900)
};
/// The browser's type is the system's UI face (Inter is not shipped): Segoe UI on Windows. ImGui's own if absent.
Fonts load_fonts();

/// Everything the HUD shows this frame.
struct Frame {
    Info info;
    Gear gear;
    double fps = 0;
    uint32_t grains = 0;
    std::string sim;   // "soil GPU · water GPU"
    bool muted = false;
    bool help = true;  // the controls panel (H)
    bool stats = true; // the frame-rate line (settings)
    /// The machine bar: each machine's name and model, and which is driven.
    struct Pick {
        std::string name, model;
        bool special = false;
        unsigned long long picture = 0;  // ImTextureID of its picture (0: its model code instead)
        int count = 1, taken = 0;        // how many there are; how many of them other players drive
        float v0 = 0, v1 = 1;            // the picture's rows in the atlas
    };
    std::vector<Pick> fleet;
    size_t active = 0;
};
/// Draws the HUD into the current ImGui frame; returns the machine clicked in the bar, or -1.
int draw(const Fonts& f, const Frame& fr);

}  // namespace app::hud
