// dirt_native: the Phase 2 application. See docs/NATIVE_PHASE2.md.
#include "app/app.hpp"
#include "gpu/d3d12.hpp"
#include "gpu/requirements.hpp"

#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>

#include <cstdio>
#include <format>
#include <fstream>
#include <string>

namespace {
std::string json_text(const std::string& v) {
    std::string o;
    for (char c : v) {
        if (c == '"' || c == '\\') o += '\\';
        if (c == '\n') { o += "\\n"; continue; }
        if (static_cast<unsigned char>(c) >= 0x20) o += c;
    }
    return o;
}

/// --gpu-info: every adapter the system lists (high-performance first), what it can do, whether the game runs
/// on it and what it would say; and which one the game picks. To stdout and FILE.
int gpu_info(const std::string& file) {
    const auto list = gpu::list_adapters();
    int pick = -1;
    std::string o = "{\n  \"adapters\": [";
    for (size_t i = 0; i < list.size(); ++i) {
        const auto& in = list[i].info;
        const auto c = gpu::caps_of(in, list[i].device);
        const auto v = gpu::req::check(c);
        if (pick < 0 && v.ok() && !in.software) pick = int(i);
        auto list_of = [](const std::vector<std::string>& xs) {
            std::string r = "[";
            for (size_t k = 0; k < xs.size(); ++k) r += (k ? ", \"" : "\"") + json_text(xs[k]) + "\"";
            return r + "]";
        };
        o += std::format(
            "{}\n    {{\"index\": {}, \"name\": \"{}\", \"vendor\": \"{}\", \"vendor_id\": \"{:04x}\", \"device_id\": \"{:04x}\", "
            "\"software\": {}, \"integrated\": {}, \"uma\": {}, \"d3d12_12_0\": {}, \"feature_level\": \"{}\", \"shader_model\": \"{}\", "
            "\"wave_lanes\": [{}, {}], \"dedicated_vram_mb\": {}, \"shared_memory_mb\": {}, \"budget_mb\": {}, \"runs_the_game\": {}, "
            "\"problems\": {}, \"notes\": {}}}",
            i ? "," : "", i, json_text(in.name), gpu::req::vendor_name(in.vendor_id), in.vendor_id, in.device_id, in.software,
            gpu::req::integrated(c), in.uma, list[i].device, list[i].device ? gpu::req::level_name(c.feature_level) : "-",
            list[i].device ? gpu::req::model_name(c.shader_model) : "-", in.wave_lanes_min, in.wave_lanes_max, in.dedicated_vram >> 20,
            in.shared_memory >> 20, in.budget >> 20, v.ok(), list_of(v.blocking), list_of(v.warnings));
    }
    o += std::format("\n  ],\n  \"game_picks\": {}\n}}\n", pick);
    std::fputs(o.c_str(), stdout);
    if (!file.empty() && file != "-") {
        std::ofstream f(file, std::ios::binary);
        f << o;
        if (!f) { std::fprintf(stderr, "could not write %s\n", file.c_str()); return 1; }
    }
    return list.empty() ? 1 : 0;
}
}  // namespace

int main(int argc, char** argv) {
    std::string error;
    auto opt = app::parse(argc, argv, error);
    if (!opt) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 2;
    }
    if (!opt->gpu_info.empty()) return gpu_info(opt->gpu_info);
    for (;;) {
        auto a = app::App::create(*opt);
        if (!a && !opt->load.empty() && !opt->smoke_frames) {  // a new game rather than none
            opt->notice = "The saved game could not be loaded: " + a.error();
            opt->load.clear();
            continue;
        }
        if (!a) {
            std::fprintf(stderr, "dirt_native: %s\n", a.error().c_str());
            if (!opt->report.empty()) {
                std::string m;
                for (char c : a.error()) {
                    if (c == '"' || c == '\\') m += '\\';
                    if (static_cast<unsigned char>(c) >= 0x20) m += c;
                }
                std::ofstream(opt->report) << "{\n  \"ok\": false,\n  \"failures\": [\"start: " << m << "\"]\n}\n";
            }
            if (!opt->smoke_frames)
                SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "Dirt Sandbox", a.error().c_str(), nullptr);
            return 1;
        }
        const int code = (*a)->run();
        // LOAD GAME: this game is taken down and another made, from the save.
        if (!(*a)->reload()) return code;
        *opt = *(*a)->reload();
    }
}
