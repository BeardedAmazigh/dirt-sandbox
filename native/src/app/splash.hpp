// The loading screen: the splash artwork filling the window, with a live label, bar, percentage and icons over it
// (docs/NATIVE_PHASE7.md 7.6). Drawn over everything else, so the game can already be there under it as it fades.
#pragma once

#include "app/hud.hpp"
#include "app/loading.hpp"

#include <imgui.h>

namespace app {
struct SplashArt {
    ImTextureID background = 0, icons = 0;  // 0: not there (the name is written instead)
    float aspect = 16.0f / 9;               // the background's
};
void draw_splash(const hud::Fonts& F, const SplashArt& art, const SplashFade& fade, const char* label);
}  // namespace app
