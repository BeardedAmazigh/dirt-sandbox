#include "app/splash.hpp"

#include "app/ui_draw.hpp"

#include <algorithm>
#include <cmath>
#include <format>

namespace app {
namespace {
ImU32 with_alpha(int r, int g, int b, double a) { return IM_COL32(r, g, b, int(std::lround(std::clamp(a, 0.0, 1.0) * 255))); }

/// A bar with round ends, its colour running from `top` to `bottom`.
void pill(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 top, ImU32 bottom) {
    const float r = std::min((b.y - a.y) / 2, (b.x - a.x) / 2);
    const int v0 = dl->VtxBuffer.Size;
    dl->AddRectFilled(a, b, IM_COL32_WHITE, r);
    auto mix = [&](int shift, float t) {
        const float x = float((top >> shift) & 255), y = float((bottom >> shift) & 255);
        return ImU32(std::lround(x + (y - x) * t));
    };
    for (int i = v0; i < dl->VtxBuffer.Size; ++i) {
        auto& v = dl->VtxBuffer[i];
        const float t = std::clamp((v.pos.y - a.y) / std::max(b.y - a.y, 1.0f), 0.0f, 1.0f);
        const ImU32 edge = (v.col >> IM_COL32_A_SHIFT) & 255;  // 0 on the anti-aliased rim
        const ImU32 alpha = mix(IM_COL32_A_SHIFT, t) * edge / 255;
        v.col = IM_COL32(mix(IM_COL32_R_SHIFT, t), mix(IM_COL32_G_SHIFT, t), mix(IM_COL32_B_SHIFT, t), alpha);
    }
}
}  // namespace

void draw_splash(const hud::Fonts& F, const SplashArt& art, const SplashFade& fade, const char* label) {
    const double cover = fade.cover(), in = fade.fade_in();
    if (cover <= 0) return;
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    dl->AddRectFilled({0, 0}, view, with_alpha(12, 12, 12, cover));
    // The artwork covers the window. A wider window cuts its foot (the logo stays whole); a narrower one, its sides.
    // As it goes it draws in a little, as if the camera moved on into the site.
    if (art.background) {
        float u0 = 0, u1 = 1, v0 = 0, v1 = 1;
        const float va = view.x / std::max(view.y, 1.0f);
        if (va > art.aspect) v1 = art.aspect / va;
        else {
            const float half = va / art.aspect / 2, mid = std::clamp(0.495f, half, 1 - half);
            u0 = mid - half;
            u1 = mid + half;
        }
        const float z = float(1 - cover) * 0.04f, du = (u1 - u0) * z / 2, dv = (v1 - v0) * z / 2;
        dl->AddImage(art.background, {0, 0}, view, {u0 + du, v0 + dv}, {u1 - du, v1 - dv}, with_alpha(255, 255, 255, cover * in));
    } else {
        const float size = view.y * 0.08f;
        const char* words[2] = {"DIRT", "SANDBOX"};
        for (int k = 0; k < 2; ++k) {
            const float w = hud::spaced(nullptr, F.black, size, {}, 0, words[k], 0.08f);
            hud::spaced(dl, F.black, size, {(view.x - w) / 2, view.y * 0.32f + k * size * 0.95f},
                        k ? with_alpha(232, 176, 74, cover * in) : with_alpha(243, 234, 214, cover * in), words[k], 0.08f);
        }
    }

    // The label, the bar and the icons where the artwork has them (a 1672 x 941 picture), a share of the height; they
    // leave before the picture does.
    const double a = in * std::clamp(cover * 2 - 1, 0.0, 1.0);
    if (a <= 0) return;
    const float s = std::min(view.y / 941.0f, view.x / 760.0f), cx = view.x / 2, foot = view.y;
    auto y = [&](float art_y) { return foot - (941 - art_y) * s; };
    {
        const float size = 23 * s, w = hud::spaced(nullptr, F.regular, size, {}, 0, label);
        const ImVec2 p{std::round(cx - w / 2), std::round(y(754))};
        hud::spaced(dl, F.regular, size, {p.x, p.y + 1.5f * s}, with_alpha(0, 0, 0, a * 0.7), label);
        hud::spaced(dl, F.regular, size, p, with_alpha(247, 243, 234, a), label);
    }
    const ImVec2 b0{cx - 333 * s, y(791)}, b1{cx + 333 * s, y(820)};
    dl->AddRectFilled({b0.x - 1.5f * s, b0.y - 1.5f * s}, {b1.x + 1.5f * s, b1.y + 1.5f * s}, with_alpha(120, 116, 108, a * 0.55), 16 * s);
    dl->AddRectFilled(b0, b1, with_alpha(20, 19, 18, a * 0.94), 14.5f * s);
    const float pad = 4 * s, full = b1.x - b0.x - 2 * pad, thick = b1.y - b0.y - 2 * pad;
    if (fade.shown > 0.001) {
        const float w = std::max(thick, full * float(fade.shown));
        const ImVec2 f0{b0.x + pad, b0.y + pad}, f1{b0.x + pad + w, b1.y - pad};
        pill(dl, f0, f1, with_alpha(255, 210, 74, a), with_alpha(240, 164, 22, a));
        // A soft light running along it while it works.
        const float t = float(std::fmod(fade.age / 1.8, 1.0)), at = f0.x + (w + 120 * s) * t - 60 * s;
        const float l = std::clamp(at - 60 * s, f0.x + thick / 2, f1.x - thick / 2), r = std::clamp(at + 60 * s, f0.x + thick / 2, f1.x - thick / 2);
        const float m = std::clamp(at, l, r);
        const ImU32 none = with_alpha(255, 244, 200, 0), light = with_alpha(255, 244, 200, a * 0.45);
        if (fade.shown < 1 && r > l) {
            dl->AddRectFilledMultiColor({l, f0.y}, {m, f1.y}, none, light, light, none);
            dl->AddRectFilledMultiColor({m, f0.y}, {r, f1.y}, light, none, none, light);
        }
    }
    {
        const std::string pc = std::format("{}%", int(fade.shown * 100 + 1e-6));
        const float size = 18 * s, w = F.bold->CalcTextSizeA(size, FLT_MAX, 0, pc.c_str()).x;
        const ImVec2 p{b1.x - 13 * s - w, (b0.y + b1.y) / 2 - size * 0.66f};
        const bool over = b0.x + pad + full * float(fade.shown) > p.x;  // the bar has reached it: dark on yellow
        dl->AddText(F.bold, size, p, over ? with_alpha(38, 28, 10, a) : with_alpha(247, 243, 234, a), pc.c_str());
    }
    // The five icons: each lights up as the bar passes its fifth.
    if (art.icons) {
        constexpr float at[5] = {615, 724, 835.5f, 947.5f, 1054}, line[4] = {669, 779, 892, 1003};
        for (const float x : line)
            dl->AddLine({cx + (x - 836) * s, y(848)}, {cx + (x - 836) * s, y(887)}, with_alpha(200, 196, 188, a * 0.35), std::max(1.0f, s));
        for (int k = 0; k < 5; ++k) {
            const double lit = std::clamp((fade.shown - (k + 0.6) / 5) * 12, 0.0, 1.0);
            auto mix = [&](int from, int to) { return int(from + (to - from) * lit); };
            const float x = cx + (at[k] - 836) * s;
            dl->AddImage(art.icons, {x - 40 * s, y(838)}, {x + 40 * s, y(895)}, {k / 5.0f, 0}, {(k + 1) / 5.0f, 1},
                         with_alpha(mix(176, 255), mix(172, 200), mix(165, 60), a * (0.75 + 0.25 * lit)));
        }
    }
}
}  // namespace app
