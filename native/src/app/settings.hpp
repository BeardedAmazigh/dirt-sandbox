// The player's settings (menu.ts Settings), kept between runs in a small text file in the user's settings
// folder (SDL_GetPrefPath; the browser keeps them in localStorage). Only those the native engine acts on:
// the GRAPHICS level (app/quality.hpp), shadows, the grass and flowers, the frame-rate line, the camera's speed and inversion, the contour lines and their spacing, the
// keyboard labels (keys.ts), and the volumes (applied by the audio, 6.8c).
#pragma once

#include <SDL3/SDL.h>

#include <charconv>
#include <cmath>
#include <fstream>
#include <string>

namespace app {

struct Settings {
    std::string quality = "auto";  // GRAPHICS: auto, low, medium, high (menu.ts quality)
    bool shadows = true;
    bool grass = true;          // the grass and flowers drawn
    bool stats = true;          // the frame-rate and simulation line
    double sensitivity = 1;     // camera orbit speed (x)
    bool invert_y = false;      // dragging up looks down
    double master = 0.8, machines = 1, ambience = 0.8;  // volumes 0..1
    bool muted = false;
    bool contours = true;
    double contour_step = 1;    // m
    std::string layout = "auto";  // key labels: auto, qwerty, azerty
    std::string player_name;      // the name others see in multiplayer
    std::string room;             // the last room's vehicles: how many of each, a digit each (fleet.hpp Counts)
    bool ui_auto = true;          // INTERFACE SIZE: AUTO follows the window's height (ui_scale_auto)
    bool fullscreen = false;      // FULL SCREEN: borderless, at the desktop's resolution
    double ui_scale = 1;          // the size chosen by hand (0.75 .. 2.5), when not AUTO

    /// INTERFACE SIZE AUTO: the menus and panels are laid out for a 1080-pixel-high window; a taller one gets
    /// them bigger in proportion (1440p: 1.35, 2160p: 2), a smaller one keeps them at 1. Rounded to 5%.
    static double ui_scale_auto(double window_px_h) {
        const double k = window_px_h / 1080;
        return k <= 1 ? 1 : std::fmin(3, std::round(k * 20) / 20);
    }

    /// The file, in the user's settings folder; empty if SDL cannot name one.
    static std::string path() { return folder("settings.txt"); }
    /// A file of the player's (the settings, the saved games), or nothing when there is no such folder.
    static std::string folder(const std::string& file) {
        char* p = SDL_GetPrefPath("DirtSandbox", "DirtSandbox");
        if (!p) return {};
        std::string s = std::string(p) + file;
        SDL_free(p);
        return s;
    }

    /// loadSettings: the defaults, with what the file holds over them (unknown or bad lines are skipped).
    static Settings load(const std::string& file = path()) {
        Settings s;
        if (file.empty()) return s;
        std::ifstream f(file);
        std::string line;
        while (std::getline(f, line)) {
            const auto eq = line.find('=');
            if (eq == std::string::npos) continue;
            const std::string k = line.substr(0, eq), v = line.substr(eq + 1);
            auto num = [&](double& out, double lo, double hi) {
                double d = 0;
                const auto r = std::from_chars(v.data(), v.data() + v.size(), d);
                if (r.ec == std::errc{} && d >= lo && d <= hi) out = d;
            };
            auto flag = [&](bool& out) {
                if (v == "1" || v == "0") out = v == "1";
            };
            if (k == "quality" && (v == "auto" || v == "low" || v == "medium" || v == "high")) s.quality = v;
            else if (k == "shadows") flag(s.shadows);
            else if (k == "grass") flag(s.grass);
            else if (k == "stats") flag(s.stats);
            else if (k == "sensitivity") num(s.sensitivity, 0.3, 2.5);
            else if (k == "invertY") flag(s.invert_y);
            else if (k == "master") num(s.master, 0, 1);
            else if (k == "machines") num(s.machines, 0, 1);
            else if (k == "ambience") num(s.ambience, 0, 1);
            else if (k == "muted") flag(s.muted);
            else if (k == "contours") flag(s.contours);
            else if (k == "contourStep") {
                double d = s.contour_step;
                num(d, 0.5, 2);
                if (d == 0.5 || d == 1 || d == 2) s.contour_step = d;
            } else if (k == "layout" && (v == "auto" || v == "qwerty" || v == "azerty")) s.layout = v;
            else if (k == "playerName" && v.size() <= 24) s.player_name = v;
            else if (k == "room") s.room = v;
            else if (k == "uiAuto") flag(s.ui_auto);
            else if (k == "fullscreen") flag(s.fullscreen);
            else if (k == "uiScale") num(s.ui_scale, 0.75, 2.5);
        }
        return s;
    }

    /// saveSettings (a failure to write is ignored, as the browser ignores blocked storage).
    void save(const std::string& file = path()) const {
        if (file.empty()) return;
        std::ofstream f(file, std::ios::trunc);
        auto b = [](bool v) { return v ? "1" : "0"; };
        f << "quality=" << quality << "\nshadows=" << b(shadows) << "\ngrass=" << b(grass) << "\nstats=" << b(stats) << "\nsensitivity=" << sensitivity << "\ninvertY=" << b(invert_y)
          << "\nmaster=" << master << "\nmachines=" << machines << "\nambience=" << ambience << "\nmuted=" << b(muted)
          << "\ncontours=" << b(contours) << "\ncontourStep=" << contour_step << "\nlayout=" << layout << "\nplayerName=" << player_name
          << "\nroom=" << room << "\nuiAuto=" << b(ui_auto) << "\nuiScale=" << ui_scale << "\nfullscreen=" << b(fullscreen) << "\n";
    }
};

}  // namespace app
