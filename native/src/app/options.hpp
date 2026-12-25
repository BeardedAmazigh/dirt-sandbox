// Command line of dirt_native.
#pragma once

#include "machines/fleet.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace app {

struct Options {
    bool warp = false;          // --warp: the software adapter
    bool browser_map = false;   // --browser-map: the browser's map (no highland lake), e.g. to benchmark against it
    bool debug = false;         // --debug: the D3D12 debug layer
    bool vsync = true;          // --no-vsync
    uint32_t width = 1280, height = 720;
    bool fullscreen = false;    // --fullscreen: start in full screen, whatever is saved
    bool windowed = false;      // --windowed: start in a window, whatever is saved
    bool diag = false;          // --diag: the Phase 2 diagnostic scene instead of the game's world
    bool cpu_grains = false;    // --cpu-grains: the world's grains on the CPU solver (default: the GPU's)
    uint32_t grains = 1470;     // --grains N (the Phase 2 scene's grain column)
    uint32_t smoke_frames = 0;  // --smoke N: run N frames, write the report, exit (0 when all checks pass)
    std::string report;         // --report FILE (JSON)
    uint32_t warmup = 60;       // --warmup N: frames left out of the run's measurements (loading, first uploads)
    std::string trace;          // --trace FILE: one CSV row per measured frame
    bool host = false;          // --host [CODE]: open a multiplayer game (docs/NATIVE_MULTIPLAYER.md)
    std::string join;           // --join CODE: join one
    std::string host_code;      // the code --host asks for (else a fresh one)
    std::optional<machines::Counts> fleet;  // --fleet NAME=N,...: so many of these vehicles and none of the others (a room's; default: one of each)
    bool room = false;          // --room: with --garage, the CREATE A ROOM page open over it (for its picture)
    std::string relay;          // --relay URL: another relay than the default
    std::string name;           // --name NAME: this player's name
    std::optional<std::pair<double, double>> look;  // --look X Z: the camera's target there (default: the trench)
    bool mission = false;       // --mission: the mission in a smoke run too (it is on in play on the highland map)
    bool map_open = false;      // --map: the full map open from the start (for its picture in a smoke run)
    double fell = 0;            // --fell R: with --look, every other tree within R m of there goes over at once, to fade out soon after
    double look_dist = 0;       // --look-dist D: with --look, the camera D m away (a landscape view: no machines asked for)
    std::optional<double> look_yaw, look_pitch;  // --look-from: degrees
    std::string machine;        // --machine NAME: the machine the player starts with (Driven's names, "trencher"...)
    bool sorting = false;       // --sorting: the rock handler drives itself with its sorting grapple on
    bool drive = false;         // --drive: the first machine drives itself (full throttle, a gentle turn), the camera on it
    bool garage = false;        // --garage: in a smoke run, the loading screen and the garage as at a normal start
    std::string graphics;       // --graphics auto|low|medium|high: this GRAPHICS level, whatever is saved
    double ui_scale = 0;        // --ui-scale S: this INTERFACE SIZE (0.75 .. 2.5), whatever is saved; 0: the saved one
    int adapter = -1;           // --adapter N: that graphics adapter (dirt_native --gpu-info lists them)
    std::string gpu_info;       // --gpu-info FILE: write what every graphics adapter can do, and exit
    std::vector<std::string> bench;   // --bench all|dig,water,...: the browser's benchmark scenarios (docs/NATIVE_PHASE7.md)
    std::string load;           // --load FILE: a saved game (docs/NATIVE_SAVES.md) instead of a new one
    std::string save_load;      // --save-load FILE: in a smoke run, save there at the end, load it back and run again
    std::string notice;         // said once the game is on screen (a save that could not be loaded)
    bool maximized = false;     // the window as it was before a load
    std::optional<std::pair<int, int>> window_at;
    double bench_scale = 1;           // --bench-scale S: each scenario S times as long (CI: short runs to check the scripts)
    std::string bench_out = "bench_native.json";  // --bench-out FILE
};

/// Parses argv; on a bad argument returns nullopt and sets `error`.
std::optional<Options> parse(int argc, char** argv, std::string& error);
const char* usage();

}  // namespace app
