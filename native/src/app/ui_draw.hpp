// Drawing helpers shared by the HUD, the menu and the garage (the browser's CSS: colours, letter-spaced
// type, key caps).
#pragma once

#include "app/hud.hpp"

#include <imgui.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <format>
#include <string>

namespace app::hud {


inline ImU32 rgba(int r, int g, int b, float a = 1) { return IM_COL32(r, g, b, int(std::lround(a * 255))); }
inline const ImU32 PAPER = rgba(243, 234, 214), GOLD = rgba(232, 176, 74), GREY = rgba(143, 150, 155), UNIT = rgba(185, 178, 162),
            INK = rgba(34, 39, 42), DARK = rgba(29, 26, 20), PANEL = rgba(28, 32, 35, 0.86f), EDGE = rgba(255, 255, 255, 0.08f);

/// Text with letter-spacing (CSS letter-spacing, in em), its top at `p`; returns the width.
inline float spaced(ImDrawList* dl, ImFont* font, float size, ImVec2 p, ImU32 col, const char* s, float em = 0) {
    float x = p.x;
    for (const char* c = s; *c;) {
        const uint8_t b = uint8_t(*c);
        int n = b < 0x80 ? 1 : b >= 0xF0 ? 4 : b >= 0xE0 ? 3 : 2;  // one UTF-8 character
        for (int k = 1; k < n; ++k)
            if (!c[k]) { n = k; break; }
        const ImVec2 sz = font->CalcTextSizeA(size, FLT_MAX, 0, c, c + n);
        if (dl) dl->AddText(font, size, {x, p.y}, col, c, c + n);
        x += sz.x + (c[n] ? em * size : 0);
        c += n;
    }
    return x - p.x;
}
inline float ascent(ImFont* f, float size) { return f->GetFontBaked(size)->Ascent; }

/// A key cap (kbd): bold 11 px on paper, at least 16 px wide, 5 px padding, 18 px high; `p` its top left.
inline float kbd(ImDrawList* dl, const Fonts& F, ImVec2 p, const std::string& label) {
    const float tw = F.bold->CalcTextSizeA(11, FLT_MAX, 0, label.c_str()).x;
    const float w = std::max(26.0f, tw + 10), h = 18;
    if (dl) {
        dl->AddRectFilled(p, {p.x + w, p.y + h}, PAPER, 4);
        dl->AddText(F.bold, 11, {p.x + (w - tw) / 2, p.y + (h - 11 * 1.33f) / 2 + 0.5f}, INK, label.c_str());
    }
    return w;
}

/// A line of text with {K} keys inline; returns its width. `base`: the baseline.
inline float rich(ImDrawList* dl, const Fonts& F, float size, float x, float base, ImU32 col, const std::string& s) {
    float x0 = x;
    size_t i = 0;
    while (i < s.size()) {
        const size_t open = s.find('{', i);
        const std::string plain = s.substr(i, open == std::string::npos ? std::string::npos : open - i);
        if (!plain.empty()) x += spaced(dl, F.regular, size, {x, base - ascent(F.regular, size)}, col, plain.c_str());
        if (open == std::string::npos) break;
        const size_t close = s.find('}', open);
        std::string key = s.substr(open + 1, close - open - 1);
        if (key.size() == 1) key = key_label(key[0]);
        x += 2;
        x += kbd(dl, F, {x, base - 13}, key) + 2;
        i = close + 1;
    }
    return x - x0;
}

/// A fixed, undecorated window for a HUD block, its corner `pivot` at `pos`; the block draws itself with `body`
/// (given the draw list and its content origin, returning its size).
template <class Body>
void block(const char* id, ImVec2 pos, ImVec2 pivot, ImU32 bg, float round, ImVec2 pad, bool border, Body&& body) {
    ImGui::SetNextWindowPos(pos, ImGuiCond_Always, pivot);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, pad);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, round);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, border ? 1.0f : 0.0f);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, bg);
    ImGui::PushStyleColor(ImGuiCol_Border, EDGE);
    constexpr ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings |
                                       ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
    if (ImGui::Begin(id, nullptr, flags)) {
        const ImVec2 o = ImGui::GetCursorScreenPos();
        const ImVec2 size = body(ImGui::GetWindowDrawList(), o);
        ImGui::Dummy(size);
    }
    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(3);
}

/// toFixed(n)
inline std::string fixed(double v, int n) { return std::format("{:.{}f}", v, n); }


}  // namespace app::hud
