// dirt_native: the Phase 2 application. See docs/NATIVE_PHASE2.md.
#include "app/app.hpp"

#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>

#include <cstdio>
#include <fstream>

int main(int argc, char** argv) {
    std::string error;
    auto opt = app::parse(argc, argv, error);
    if (!opt) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 2;
    }
    auto a = app::App::create(*opt);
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
    return (*a)->run();
}
