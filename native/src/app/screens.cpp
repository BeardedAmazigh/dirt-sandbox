#include "app/screens.hpp"

#include "app/ui_draw.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <format>
#include <map>

namespace app::screens {

using namespace app::hud;

namespace {

const ImU32 SOFT = rgba(201, 193, 174), BLURB = rgba(228, 220, 203), BROWN = rgba(156, 111, 34);

/// keys.ts layoutName: the layout the system's labels show, by name.
std::string system_layout() {
    auto at = [](SDL_Scancode sc) {
        const char* n = SDL_GetKeyName(SDL_GetKeyFromScancode(sc, SDL_KMOD_NONE, false));
        return std::string(n ? n : "");
    };
    const auto q = at(SDL_SCANCODE_Q), y = at(SDL_SCANCODE_Y);
    return q == "A" ? "AZERTY" : y == "Z" ? "QWERTZ" : "QWERTY";
}

constexpr ImGuiWindowFlags kFixed = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                    ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoFocusOnAppearing;

/// A styled window: padding, rounding, background and border; End with end_box().
bool begin_box(const char* id, ImVec2 pad, float round, ImU32 bg, bool border, ImGuiWindowFlags extra = 0) {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, pad);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, round);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, border ? 1.0f : 0.0f);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, bg);
    ImGui::PushStyleColor(ImGuiCol_Border, EDGE);
    return ImGui::Begin(id, nullptr, kFixed | extra);
}
void end_box() {
    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(3);
}

/// Text wrapped to `width`, its top at `p`; returns its height.
float wrapped(ImDrawList* dl, ImFont* f, float size, ImVec2 p, ImU32 col, const char* s, float width) {
    const ImVec2 sz = f->CalcTextSizeA(size, FLT_MAX, width, s);
    if (dl) dl->AddText(f, size, p, col, s, nullptr, width);
    return sz.y;
}

// ---- menu.ts widgets, each placed at the window's cursor.

/// .head: the title (26 px, 900, 0.12em; a gold second word) and the sub line on the right.
void head(const Fonts& F, const char* title, const char* gold, const std::string& sub) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x;
    const float base = o.y + ascent(F.black, 26);
    float x = o.x + spaced(dl, F.black, 26, o, PAPER, title, 0.12f);
    if (gold) spaced(dl, F.black, 26, {x + 26 * 0.3f, o.y}, GOLD, gold, 0.12f);
    const float sw = spaced(nullptr, F.regular, 10, {}, 0, sub.c_str(), 0.24f);
    spaced(dl, F.regular, 10, {o.x + w - sw, base - ascent(F.regular, 10)}, GREY, sub.c_str(), 0.24f);
    ImGui::Dummy({w, 26 * 1.25f + 18});
}

/// .item: a full-width button with its label and a small note on the right.
bool item(const Fonts& F, const char* id, const char* label, const std::string& note, bool primary = false) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x, h = 46;
    const bool click = ImGui::InvisibleButton(id, {w, h});
    const bool hover = ImGui::IsItemHovered();
    if (primary) {
        dl->AddRectFilled({o.x, o.y + 3}, {o.x + w, o.y + h + 3}, BROWN, 9);
        dl->AddRectFilled(o, {o.x + w, o.y + h}, hover ? rgba(242, 192, 98) : GOLD, 9);
    } else {
        dl->AddRectFilled(o, {o.x + w, o.y + h}, hover ? rgba(232, 176, 74, 0.14f) : rgba(255, 255, 255, 0.04f), 9);
        dl->AddRect(o, {o.x + w, o.y + h}, hover ? rgba(232, 176, 74, 0.5f) : rgba(255, 255, 255, 0.07f), 9);
    }
    const float mid = o.y + h / 2;
    spaced(dl, F.bold, 14, {o.x + 16, mid - 14 * 0.68f}, primary ? DARK : PAPER, label, 0.16f);
    const float nw = spaced(nullptr, F.regular, 12, {}, 0, note.c_str(), 0.04f);
    spaced(dl, F.regular, 12, {o.x + w - 16 - nw, mid - 12 * 0.68f}, primary ? rgba(90, 67, 24) : GREY, note.c_str(), 0.04f);
    ImGui::Dummy({w, 8});
    return click;
}

/// .row: a setting's name (170 px) and its control; returns the control's left edge, the cursor on the row.
float row_begin(const Fonts& F, const char* label, float& y0) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    y0 = o.y;
    spaced(dl, F.bold, 12, {o.x, o.y + 9 + 6 - 12 * 0.68f + 1}, SOFT, label, 0.14f);
    ImGui::SetCursorScreenPos({o.x + 170 + 12, o.y + 9});
    return o.x + 182;
}
void row_end(float y0) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float x0 = ImGui::GetWindowPos().x + ImGui::GetStyle().WindowPadding.x;
    const float w = ImGui::GetContentRegionAvail().x;
    const float y = std::max(ImGui::GetCursorScreenPos().y, y0 + 9 + 26) + 9;
    (void)w;
    dl->AddLine({x0, y}, {ImGui::GetWindowPos().x + ImGui::GetWindowSize().x - ImGui::GetStyle().WindowPadding.x, y},
                rgba(255, 255, 255, 0.05f));
    ImGui::SetCursorScreenPos({x0, y + 1});
    ImGui::Dummy({0, 0});
}

/// .seg: a row of choices; returns the one clicked, or -1.
int seg(const Fonts& F, const char* id, std::span<const std::string> opts, int cur, bool disabled = false) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    int clicked = -1;
    ImGui::PushID(id);
    for (int i = 0; i < int(opts.size()); ++i) {
        if (i) ImGui::SameLine(0, 4);
        const ImVec2 o = ImGui::GetCursorScreenPos();
        const float tw = spaced(nullptr, F.bold, 11, {}, 0, opts[size_t(i)].c_str(), 0.14f);
        const ImVec2 sz{tw + 20, 26};
        ImGui::PushID(i);
        const bool c = ImGui::InvisibleButton("##s", sz) && !disabled;
        const bool hover = ImGui::IsItemHovered() && !disabled;
        ImGui::PopID();
        if (c) clicked = i;
        const bool on = i == cur;
        const float a = disabled ? 0.35f : 1.0f;
        dl->AddRectFilled(o, {o.x + sz.x, o.y + sz.y}, on ? rgba(232, 176, 74, a) : rgba(255, 255, 255, hover ? 0.1f : 0.05f * a), 6);
        if (!on) dl->AddRect(o, {o.x + sz.x, o.y + sz.y}, rgba(255, 255, 255, 0.08f * a), 6);
        spaced(dl, F.bold, 11, {o.x + 10, o.y + 13 - 11 * 0.68f}, on ? rgba(29, 26, 20, a) : rgba(185, 178, 162, a), opts[size_t(i)].c_str(), 0.14f);
    }
    ImGui::PopID();
    return clicked;
}
bool on_off(const Fonts& F, const char* id, bool& v) {
    static const std::string opts[] = {"ON", "OFF"};
    const int c = seg(F, id, opts, v ? 0 : 1);
    if (c < 0) return false;
    v = c == 0;
    return true;
}

/// .slider: a range and its value as text.
bool slider(const Fonts& F, const char* id, double& v, double lo, double hi, double step, bool percent) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float w = ImGui::GetContentRegionAvail().x - 52;
    ImGui::PushStyleColor(ImGuiCol_FrameBg, rgba(58, 64, 69));
    ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, rgba(68, 74, 79));
    ImGui::PushStyleColor(ImGuiCol_FrameBgActive, rgba(68, 74, 79));
    ImGui::PushStyleColor(ImGuiCol_SliderGrab, GOLD);
    ImGui::PushStyleColor(ImGuiCol_SliderGrabActive, rgba(242, 192, 98));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4);
    ImGui::PushStyleVar(ImGuiStyleVar_GrabRounding, 4);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {4, 3});
    ImGui::SetNextItemWidth(w);
    float f = float(v);
    bool changed = ImGui::SliderFloat(id, &f, float(lo), float(hi), "", ImGuiSliderFlags_AlwaysClamp);
    ImGui::PopStyleVar(3);
    ImGui::PopStyleColor(5);
    if (changed) v = std::clamp(std::round(double(f) / step) * step, lo, hi);
    const ImVec2 r = ImGui::GetItemRectMax();
    const std::string t = percent ? std::format("{}%", int(std::lround(v * 100))) : std::format("{:.1f}\xC3\x97", v);
    spaced(dl, F.regular, 11, {r.x + 8, r.y - 10 - 11 * 0.3f}, GREY, t.c_str());
    return changed;
}

/// .back: ◂ BACK.
bool back(const Fonts& F) {
    ImGui::Dummy({0, 12});
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const char* t = "\xE2\x97\x82 BACK";
    const float tw = spaced(nullptr, F.bold, 12, {}, 0, t, 0.18f);
    const bool c = ImGui::InvisibleButton("##back", {tw, 24});
    spaced(dl, F.bold, 12, {o.x, o.y + 6}, ImGui::IsItemHovered() ? GOLD : GREY, t, 0.18f);
    return c;
}

/// .note: small grey text, wrapped, {K} keys inline (one line each: notes are short).
void note(const Fonts& F, const char* s) {
    ImGui::Dummy({0, 10});
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x;
    std::string text(s);
    if (text.find('{') == std::string::npos) {
        const float h = wrapped(dl, F.regular, 11, o, GREY, s, w);
        ImGui::Dummy({w, h});
    } else {
        rich(dl, F, 11, o.x, o.y + 13, GREY, text);
        ImGui::Dummy({w, 18});
    }
}

/// A grid of key rows (.keys / .grid): key, key, what they do; headings across.
float key_grid(ImDrawList* dl, const Fonts& F, ImVec2 o, std::span<const HelpRow> rows, float size, float gap_y, float width = 0) {
    float c0 = 0, c1 = 0;
    auto caps = [&](const HelpRow& r) {
        std::vector<std::string> k;
        if (!r.keys || r.keys[0] == '\x01') return k;
        for (const char* c = r.keys; *c; ++c) k.push_back(key_label(*c));
        return k;
    };
    for (const auto& r : rows) {
        const auto k = caps(r);
        if (k.size() > 0) c0 = std::max(c0, kbd(nullptr, F, {}, k[0]));
        if (k.size() > 1) c1 = std::max(c1, kbd(nullptr, F, {}, k[1]));
        if (r.keys && r.keys[0] == '\x01') c0 = std::max(c0, F.regular->CalcTextSizeA(11, FLT_MAX, 0, "drag").x);
    }
    float y = o.y, w = width;
    for (const auto& r : rows) {
        if (!r.keys) {
            std::string up(r.text);
            std::transform(up.begin(), up.end(), up.begin(), [](unsigned char c) { return char(std::toupper(c)); });
            y += 4;
            spaced(dl, F.regular, 10, {o.x, y}, GOLD, up.c_str(), 0.12f);
            y += 14 + gap_y;
            continue;
        }
        const float base = y + 13;
        if (r.keys[0] == '\x01') spaced(dl, F.regular, 11, {o.x, base - ascent(F.regular, 11)}, GOLD, "drag");
        const auto k = caps(r);
        if (k.size() > 0) kbd(dl, F, {o.x, y}, k[0]);
        if (k.size() > 1) kbd(dl, F, {o.x + c0 + 6, y}, k[1]);
        const float tx = o.x + c0 + 6 + c1 + 6;
        w = std::max(w, tx - o.x + rich(dl, F, size, tx, base, BLURB, r.text));
        y += 18 + gap_y;
    }
    return y - o.y;
}

}  // namespace

namespace {
/// CREATE A ROOM: how many of each vehicle, two columns of them; then the room.
Action draw_room(const Fonts& F, Menu& m) {
    Action act = Action::none;
    using machines::MOST_IN_ALL, machines::MOST_OF_TYPE;
    int all = machines::in_all(m.room);
    head(F, "CREATE", "A ROOM", std::format("{} OF {} VEHICLES", all, MOST_IN_ALL));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const auto before = m.room;
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x, gap = 14, cw = (w - gap) / 2, rh = 38;
    const int n = int(m.room.size()), rows = (n + 1) / 2;
    for (int i = 0; i < n; ++i) {
        uint8_t& count = m.room[size_t(i)];
        const auto& type = machines::TYPE_NAMES[i];
        const auto& v = m.vehicles[size_t(i)];
        const ImVec2 a{o.x + float(i / rows) * (cw + gap), o.y + float(i % rows) * rh}, b{a.x + cw, a.y + rh - 4};
        const bool in = count > 0;
        dl->AddRectFilled(a, b, in ? rgba(232, 176, 74, 0.09f) : rgba(255, 255, 255, 0.03f), 7);
        dl->AddRect(a, b, in ? rgba(232, 176, 74, 0.34f) : rgba(255, 255, 255, 0.06f), 7);
        const ImVec2 p0{a.x + 4, a.y + 3}, p1{p0.x + 45, b.y - 3};
        if (v.picture) dl->AddImageRounded(ImTextureRef(v.picture), p0, p1, v.uv0, v.uv1, IM_COL32(255, 255, 255, in ? 255 : 90), 5);
        else dl->AddRectFilled(p0, p1, rgba(58, 64, 69, in ? 1.0f : 0.5f), 5);
        const float mid = (a.y + b.y) / 2;
        // Its name takes it in or out; the buttons count.
        ImGui::PushID(i);
        ImGui::SetCursorScreenPos(a);
        if (ImGui::InvisibleButton("##t", {cw - 92, rh - 4})) {
            if (in) count = 0;
            else if (all < MOST_IN_ALL) count = 1;
        }
        const bool over = ImGui::IsItemHovered();
        spaced(dl, F.bold, 12, {p1.x + 10, mid - 14}, over ? GOLD : in ? PAPER : GREY, type.name, 0.06f);
        spaced(dl, F.regular, 10, {p1.x + 10, mid + 2}, GREY, in ? type.model : "not in this room", 0.12f);
        auto step = [&](const char* id, float x, bool can, const char* sign) {
            ImGui::SetCursorScreenPos({x, mid - 12});
            const bool c = ImGui::InvisibleButton(id, {26, 24}) && can;
            const bool hover = can && ImGui::IsItemHovered();
            dl->AddRectFilled({x, mid - 12}, {x + 26, mid + 12}, hover ? rgba(232, 176, 74, 0.3f) : rgba(255, 255, 255, can ? 0.09f : 0.03f), 5);
            const float s = 5;
            const ImU32 ink = can ? PAPER : rgba(120, 122, 118, 0.5f);
            dl->AddLine({x + 13 - s, mid}, {x + 13 + s, mid}, ink, 2);
            if (*sign == '+') dl->AddLine({x + 13, mid - s}, {x + 13, mid + s}, ink, 2);
            return c;
        };
        if (step("##less", b.x - 86, count > 0, "-")) --count;
        if (step("##more", b.x - 31, count < MOST_OF_TYPE && all < MOST_IN_ALL, "+")) ++count;
        const std::string num = std::to_string(int(count));
        const float tw = F.bold->CalcTextSizeA(16, FLT_MAX, 0, num.c_str()).x;
        dl->AddText(F.bold, 16, {b.x - 45.5f - tw / 2, mid - 10}, in ? GOLD : GREY, num.c_str());
        ImGui::PopID();
        all = machines::in_all(m.room);
    }
    ImGui::SetCursorScreenPos({o.x, o.y + float(rows) * rh + 4});
    static const std::string sets[] = {"ONE OF EACH", "NONE"};
    if (const int c = seg(F, "sets", sets, -1); c >= 0) {
        if (c == 0) m.room = machines::one_of_each();
        else m.room.fill(0);
        all = machines::in_all(m.room);
    }
    if (m.room != before) m.armed = -1;
    ImGui::Dummy({0, 6});
    const int seats = std::min(7, all);
    const bool sure = m.armed == 0;
    std::string say = all == 0 ? std::string("choose a vehicle first") : seats == 7 ? std::string("up to 7 players, a vehicle each") : std::format("vehicles for {} player{}", seats, seats == 1 ? "" : "s");
    if (sure) say = "click again: a new world is made, the game being played is left";
    if (item(F, "##create", sure ? "LEAVE THIS GAME?" : "CREATE THE ROOM", say, all > 0) && all > 0) {
        if (m.playing && !sure) m.armed = 0;
        else act = Action::host;
    }
    if (m.playing && item(F, "##here", "OPEN THIS GAME INSTEAD", "the world as it stands, with its own vehicles")) act = Action::open_here;
    if (back(F)) m.escape();
    return act;
}
}  // namespace

// ------------------------------------------------------------------------------------------------- the pause menu

Action draw_menu(const Fonts& F, Menu& m, Settings& s, bool& changed, const std::string& machine, const NetView& net) {
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    Action act = Action::none;
    // The dimmed backdrop (clicking it resumes).
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize(view);
    // Only the menu takes the focus each frame: focusing the backdrop too would move the focus off the menu and
    // back every frame, and ImGui drops a button press when the focus leaves its window (no click would land).
    // The backdrop never comes to the front, so the menu stays over it when the backdrop is clicked.
    if (begin_box("##backdrop", {0, 0}, 0, rgba(18, 20, 22, 0.72f), false, ImGuiWindowFlags_NoBringToFrontOnFocus)) {
        if (ImGui::IsWindowHovered() && ImGui::IsMouseClicked(0)) act = Action::resume;
    }
    end_box();

    const float w = std::min(m.page == Page::room ? 820.0f : 560.0f, view.x - 40);
    ImGui::SetNextWindowPos({view.x / 2, view.y / 2}, ImGuiCond_Always, {0.5f, 0.5f});
    ImGui::SetNextWindowSizeConstraints({w, 0}, {w, view.y - 60});
    ImGui::SetNextWindowFocus();
    if (begin_box("##menu", {30, 26}, 14, rgba(28, 32, 35, 0.94f), true, ImGuiWindowFlags_AlwaysAutoResize)) {
        auto pct = [](double v) { return std::format("{}%", int(std::lround(v * 100))); };
        if (m.page == Page::main) {
            head(F, "DIRT", "SANDBOX", "PAUSED");
            if (item(F, "##resume", "RESUME", "Esc", true)) act = Action::resume;
            if (item(F, "##garage", "GARAGE", "pick another machine")) act = Action::garage;
            if (item(F, "##reset", "RESET MACHINE", "back on its wheels where it stands")) act = Action::reset;
            if (item(F, "##hangar", "BACK TO THE HANGAR", "as new at its own door, or in a free bay")) act = Action::hangar;
            if (!net.active) {  // single player (in a room the world is everyone's)
                auto open_slots = [&](Page p) {
                    m.page = p;
                    m.armed = -1;
                    m.trouble.clear();
                    act = Action::slots;
                };
                if (item(F, "##save", "SAVE GAME", "the ground, the water and every machine")) open_slots(Page::save);
                if (item(F, "##load", "LOAD GAME", "go back to a saved game")) open_slots(Page::load);
            }
            if (item(F, "##settings", "SETTINGS", "graphics \xC2\xB7 camera \xC2\xB7 keyboard")) m.page = Page::settings;
            if (item(F, "##audio", "AUDIO", s.muted ? std::string("muted") : "volume " + pct(s.master))) m.page = Page::audio;
            if (item(F, "##multi", "MULTIPLAYER", net.active ? (net.host ? "your room " : "room ") + net.code : std::string("up to 7 players, one machine each")))
                m.page = Page::multiplayer;
            if (!net.active && m.others) {
                const bool sure = m.armed == 0;
                if (item(F, "##fresh", sure ? "LEAVE THIS WORLD?" : "NEW GAME", sure ? "click again: what was done here is left" : "alone, with every vehicle", sure)) {
                    if (sure) act = Action::fresh;
                    m.armed = sure ? -1 : 0;
                }
            }
            if (item(F, "##controls", "CONTROLS", "keys and mouse")) m.page = Page::controls;
            if (item(F, "##quit", "QUIT", "back to the desktop")) act = Action::quit;
        } else if (m.page == Page::save || m.page == Page::load) {
            const bool saving = m.page == Page::save;
            head(F, saving ? "SAVE" : "LOAD", "GAME", "ON THIS COMPUTER");
            for (int i = 0; i < int(m.slots.size()); ++i) {
                const SaveSlot& sl = m.slots[size_t(i)];
                const bool ask = m.armed == i;
                const std::string label = ask ? std::string(saving ? "REPLACE IT?" : "LOAD IT?") : std::format("SLOT {}", i + 1);
                const std::string say = !ask ? sl.what : saving ? std::string("click again to save over it") : std::string("click again: the game being played is left");
                if (!item(F, std::format("##slot{}", i).c_str(), label.c_str(), say, ask)) continue;
                if (!saving && (!sl.used || sl.broken)) continue;
                if (!ask && (saving ? sl.used : m.playing)) m.armed = i;
                else {
                    m.slot = i;
                    m.armed = -1;
                    act = saving ? Action::save : Action::load;
                }
            }
            if (!m.trouble.empty()) note(F, m.trouble.c_str());
            else note(F, saving ? "A load hanging on a crane's hook is set free, and everything starts again at rest."
                                : "What you did since you last saved is lost when another game is loaded.");
            if (back(F)) m.escape();
        } else if (m.page == Page::settings) {
            head(F, "SETTINGS", nullptr, "SAVED ON THIS COMPUTER");
            float y0;
            row_begin(F, "GRAPHICS", y0);
            {
                const std::string opts[] = {s.quality == "auto" && !m.auto_level.empty() ? "AUTO \xC2\xB7 " + m.auto_level : std::string("AUTO"),
                                            "LOW", "MEDIUM", "HIGH"};
                const int cur = s.quality == "low" ? 1 : s.quality == "medium" ? 2 : s.quality == "high" ? 3 : 0;
                if (const int c = seg(F, "quality", opts, cur); c >= 0) {
                    static const char* q[] = {"auto", "low", "medium", "high"};
                    s.quality = q[c];
                    changed = true;
                }
            }
            row_end(y0);
            row_begin(F, "DISPLAY", y0);
            {
                static const std::string opts[] = {"WINDOW", "FULL SCREEN \xC2\xB7 F11"};
                if (const int c = seg(F, "display", opts, s.fullscreen ? 1 : 0); c >= 0 && (c == 1) != s.fullscreen) {
                    s.fullscreen = c == 1;
                    changed = true;
                }
            }
            row_end(y0);
            row_begin(F, "INTERFACE SIZE", y0);
            {
                const std::string opts[] = {"AUTO \xC2\xB7 " + pct(m.auto_ui), s.ui_auto ? std::string("BY HAND") : "BY HAND \xC2\xB7 " + pct(s.ui_scale)};
                if (const int c = seg(F, "uisize", opts, s.ui_auto ? 0 : 1); c >= 0) {
                    if (c == 1 && s.ui_auto) s.ui_scale = m.auto_ui;  // start from what AUTO showed
                    s.ui_auto = c == 0;
                    changed = true;
                }
            }
            row_end(y0);
            if (!s.ui_auto) {
                row_begin(F, "SIZE", y0);
                // Applied when the slider is let go, so the menu does not resize under the pointer.
                static double held = 0;
                static bool dragging = false;
                if (!dragging) held = s.ui_scale;
                slider(F, "##uiscale", held, 0.75, 2.5, 0.05, true);
                dragging = ImGui::IsItemActive();
                if (!dragging && held != s.ui_scale) {
                    s.ui_scale = held;
                    changed = true;
                }
                row_end(y0);
            }
            row_begin(F, "SHADOWS", y0);
            changed |= on_off(F, "shadows", s.shadows);
            row_end(y0);
            row_begin(F, "GRASS & FLOWERS", y0);
            changed |= on_off(F, "grass", s.grass);
            row_end(y0);
            row_begin(F, "FPS / SIM LINE", y0);
            changed |= on_off(F, "stats", s.stats);
            row_end(y0);
            row_begin(F, "CONTOUR LINES", y0);
            changed |= on_off(F, "contours", s.contours);
            row_end(y0);
            row_begin(F, "CONTOUR SPACING", y0);
            {
                static const std::string opts[] = {"0.5 M", "1 M", "2 M"};
                const int cur = s.contour_step == 0.5 ? 0 : s.contour_step == 2 ? 2 : 1;
                if (const int c = seg(F, "step", opts, cur, !s.contours); c >= 0) {
                    s.contour_step = c == 0 ? 0.5 : c == 1 ? 1 : 2;
                    changed = true;
                }
            }
            row_end(y0);
            row_begin(F, "CAMERA SPEED", y0);
            changed |= slider(F, "##sens", s.sensitivity, 0.3, 2.5, 0.1, false);
            row_end(y0);
            row_begin(F, "INVERT CAMERA", y0);
            changed |= on_off(F, "invert", s.invert_y);
            row_end(y0);
            row_begin(F, "KEYBOARD", y0);
            {
                const std::string opts[] = {s.layout == "auto" ? "AUTO \xC2\xB7 " + system_layout() : std::string("AUTO"), "QWERTY", "AZERTY"};
                const int cur = s.layout == "qwerty" ? 1 : s.layout == "azerty" ? 2 : 0;
                if (const int c = seg(F, "layout", opts, cur); c >= 0) {
                    s.layout = c == 1 ? "qwerty" : c == 2 ? "azerty" : "auto";
                    changed = true;
                }
            }
            row_end(y0);
            note(F, "Contour lines follow the ground as you dig, with a bolder line every five; {X} turns them on and off.");
            if (back(F)) m.page = Page::main;
        } else if (m.page == Page::audio) {
            head(F, "AUDIO", nullptr, s.muted ? "MUTED" : "");
            float y0;
            row_begin(F, "SOUND", y0);
            {
                static const std::string opts[] = {"ON", "MUTED"};
                if (const int c = seg(F, "muted", opts, s.muted ? 1 : 0); c >= 0) {
                    s.muted = c == 1;
                    changed = true;
                }
            }
            row_end(y0);
            row_begin(F, "MASTER", y0);
            changed |= slider(F, "##master", s.master, 0, 1, 0.05, true);
            row_end(y0);
            row_begin(F, "MACHINES", y0);
            changed |= slider(F, "##machines", s.machines, 0, 1, 0.05, true);
            row_end(y0);
            row_begin(F, "RIVER & MEADOW", y0);
            changed |= slider(F, "##ambience", s.ambience, 0, 1, 0.05, true);
            row_end(y0);
            note(F, "{M} mutes and unmutes at any time.");
            if (back(F)) m.page = Page::main;
        } else if (m.page == Page::multiplayer) {
            head(F, "MULTIPLAYER", nullptr, net.active ? net.status : "UP TO 7 PLAYERS");
            ImDrawList* dl = ImGui::GetWindowDrawList();
            if (!m.trouble.empty()) {  // why the room ended, or could not be joined
                const ImVec2 o = ImGui::GetCursorScreenPos();
                const float tw = ImGui::GetContentRegionAvail().x, th = wrapped(nullptr, F.bold, 14, o, GOLD, m.trouble.c_str(), tw - 28);
                dl->AddRectFilled(o, {o.x + tw, o.y + th + 20}, rgba(232, 176, 74, 0.12f), 8);
                wrapped(dl, F.bold, 14, {o.x + 14, o.y + 10}, GOLD, m.trouble.c_str(), tw - 28);
                ImGui::Dummy({tw, th + 26});
            }
            auto field = [&](const char* label, const char* id, char* buf, size_t n, ImGuiInputTextFlags flags) {
                float y0;
                row_begin(F, label, y0);
                ImGui::PushStyleColor(ImGuiCol_FrameBg, rgba(58, 64, 69));
                ImGui::PushStyleColor(ImGuiCol_Text, PAPER);
                ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {8, 5});
                ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
                const bool enter = ImGui::InputText(id, buf, n, flags | ImGuiInputTextFlags_EnterReturnsTrue);
                ImGui::PopStyleVar(2);
                ImGui::PopStyleColor(2);
                row_end(y0);
                return enter;
            };
            if (!net.active) {
                if (!m.name[0] && !s.player_name.empty()) std::snprintf(m.name, sizeof m.name, "%s", s.player_name.c_str());
                field("YOUR NAME", "##name", m.name, sizeof m.name, 0);
                if (s.player_name != m.name) {
                    s.player_name = m.name;
                    changed = true;
                }
                ImGui::Dummy({0, 6});
                if (item(F, "##host", "CREATE A ROOM", "choose its vehicles \xC2\xB7 friends join with your code", true)) {
                    m.page = Page::room;
                    m.armed = -1;
                }
                ImGui::Dummy({0, 4});
                const bool enter = field("JOIN WITH A CODE", "##code", m.code, sizeof m.code, ImGuiInputTextFlags_CharsUppercase | ImGuiInputTextFlags_CharsNoBlank);
                const bool ready = std::strlen(m.code) == 6;
                if ((item(F, "##join", "JOIN", ready ? std::string("room ") + m.code : std::string("type the 6-letter code above")) || enter) && ready) act = Action::join;
                note(F, "One player creates the room: the game runs on their computer and the others join with the code it shows. "
                        "Each player drives one vehicle; dig the canal together.");
            } else {
                const ImVec2 o = ImGui::GetCursorScreenPos();
                spaced(dl, F.regular, 11, o, GREY, net.host ? "YOUR ROOM CODE" : "ROOM", 0.24f);
                spaced(dl, F.black, 34, {o.x, o.y + 16}, GOLD, net.code.c_str(), 0.3f);
                ImGui::Dummy({0, 16 + 34 * 1.25f + 8});
                for (const auto& p : net.players) {
                    const ImVec2 q = ImGui::GetCursorScreenPos();
                    spaced(dl, F.bold, 13, q, PAPER, p.c_str(), 0.04f);
                    ImGui::Dummy({0, 22});
                }
                ImGui::Dummy({0, 6});
                if (net.host) {
                    if (item(F, "##copy", "COPY THE CODE", "to send it to your friends")) ImGui::SetClipboardText(net.code.c_str());
                }
                note(F, (std::string("Vehicles: ") + net.vehicles).c_str());
                ImGui::Dummy({0, 8});
                if (item(F, "##leave", net.host ? "END THE GAME" : "LEAVE THE GAME", net.host ? "everyone goes back to their own game" : "back to your own game")) act = Action::leave;
            }
            if (back(F)) m.escape();
        } else if (m.page == Page::room) {
            act = draw_room(F, m);
        } else {
            head(F, "CONTROLS", nullptr, machine);
            ImDrawList* dl = ImGui::GetWindowDrawList();
            auto h4 = [&](const char* t) {
                ImGui::Dummy({0, 4});
                const ImVec2 o = ImGui::GetCursorScreenPos();
                spaced(dl, F.bold, 11, o, GOLD, t, 0.24f);
                ImGui::Dummy({0, 15 + 8});
            };
            h4("THIS MACHINE");
            {
                const ImVec2 o = ImGui::GetCursorScreenPos();
                ImGui::Dummy({0, key_grid(dl, F, o, help_for(machine), 13, 6)});
            }
            h4("EVERY MACHINE");
            {
                static constexpr HelpRow every[] = {{"14", "gear 1\xE2\x80\x93" "4 (slow \xE2\x80\xA6 full speed)"},
                                                    {"F", "cruise control on / off ({S} stops)"},
                                                    {"V", "switch machine (or {Tab}, or click its name at the top)"},
                                                    {"R", "reset machine ({Shift}+{R}: back to the hangar)"},
                                                    {"H", "show / hide the key help"},
                                                    {"M", "mute"},
                                                    {"X", "contour lines on / off"},
                                                    {"\x02", "full screen on / off (or {Alt}+{Enter})"},
                                                    {"\x01", "orbit the camera \xC2\xB7 wheel to zoom"}};
                const ImVec2 o = ImGui::GetCursorScreenPos();
                ImGui::Dummy({0, key_grid(dl, F, o, every, 13, 6)});
                const ImVec2 e = ImGui::GetCursorScreenPos();
                rich(dl, F, 13, e.x, e.y + 13, BLURB, "{Esc} this menu");
                ImGui::Dummy({0, 24});
            }
            note(F, "Reversing steers like a car on every machine: S + D backs round to the right.");
            if (back(F)) m.page = Page::main;
        }
    }
    end_box();
    // The slots keep it open: a save or a load that did not work says why there.
    if (act != Action::none && act != Action::slots && act != Action::save && act != Action::load) m.open = false;
    return act;
}

// ------------------------------------------------------------------------------------------------- the garage

namespace {
struct About {
    const char* kind;
    const char* blurb;
};
const std::map<std::string, About>& about() {
    static const std::map<std::string, About> a{
        {"EXCAVATOR", {"DIG", "A crawler excavator. Swing the house round, reach out with boom and stick and carve the ground away a bucket at a time: dig pits and ponds, build heaps, load the trucks."}},
        {"WHEEL LOADER", {"LOAD", "Quick on four big tyres. Drive into loose dirt to fill the bucket, lift it high and tip it into a truck or onto a heap."}},
        {"BACKHOE LOADER", {"DIG \xC2\xB7 LOAD", "Two machines in one: a loader bucket at the front, a digging arm at the back. Turn the seat to change ends, and put the stabilisers down before you dig."}},
        {"BULLDOZER", {"PUSH", "The heavyweight. Drop the blade and shove whole banks of earth across the site. Its steel tracks grip hard on slopes and press ruts into the ground they cross."}},
        {"CRAWLER DOZER", {"PUSH", "A small, nimble dozer on narrow tracks, for tidy grading, trimming banks and tight corners."}},
        {"HEAVY BULLDOZER", {"PUSH \xC2\xB7 RIP", "Seventy-two tonnes. Its U-shaped blade carries more than twice the bulldozer's load without spilling it off the ends. Break hard ground with the three-toothed ripper at the back first, then push it away."}},
        {"HEAVY EXCAVATOR", {"DIG \xC2\xB7 HEAVY", "Ninety tonnes on wide tracks. Its bucket takes nearly twice the crawler excavator's and its arm pushes three times as hard, but it swings, digs and travels slower: for deep pits and for filling the big truck."}},
        {"ROCK BREAKER", {"BREAK \xC2\xB7 ROCK", "A hydraulic hammer on a tracked excavator. Set its chisel on hard grey rock that no bucket can dig, start it and lean on it: cliffs, boulders and outcrops come apart in pieces, ready for the loader and the trucks."}},
        {"ROCK HANDLER", {"GRAB \xC2\xB7 ROCK", "Fifty tonnes on tracks with a grapple in place of the bucket. The rock grapple closes on boulders and other big loads, turns them and sets them down; change it for the sorting grapple to pick up rubble and small rocks by the handful."}},
        {"CHAIN TRENCHER", {"TRENCH", "A digging chain on a long boom. Lower it into the ground and back away: it cuts a narrow trench up to 1.9 m deep and lays the earth in a row on either side. The deeper it digs, the slower it goes."}},
        {"MOTOR GRADER", {"GRADE", "A long blade slung under the frame, to cut and level roads. Angle it, bank it, slide it sideways, and rip hard ground with the ripper at the back."}},
        {"DUMP TRUCK", {"HAUL", "A six-wheeled tipper. Get it loaded, drive the dirt to where it is needed and raise the body to dump it."}},
        {"HAUL TRUCK", {"HAUL", "A bigger tipper for heavier loads and longer runs across the valley."}},
        {"TRUCK CRANE", {"LIFT", "A crane on a truck. Drive to the job, set the outriggers down, raise the boom and lift rocks, logs, pipes and yard kit on its hook."}},
        {"MOBILE CRANE", {"LIFT", "The heavy lifter: a long boom and 45 t of counterweight. Set the outriggers down and it lifts the other machines, even the bulldozer, with the boom raised steep."}},
        {"RECOVERY CRANE", {"LIFT \xC2\xB7 RECOVER", "A crane on heavy tracks, with a house that turns right round and a stout boom with two hooks. It goes where trucks cannot, hooks onto stuck or toppled machines and lifts them out, level, from both hooks."}},
        {"TRANSPORTER", {"HAUL \xC2\xB7 MACHINES", "An eight-wheel-drive tractor with a six-axle low trailer. Lower the ramps, drive a machine up onto the timber deck, raise them and take it across the valley."}},
        {"SITE CAR", {"DRIVE", "A tough four-by-four for getting round the valley fast, over fields, through fords and up the tracks."}},
        {"CREW WAGON", {"DRIVE", "An old crew truck with a long bed. Slow, sturdy and happy off the road."}},
        {"WALKER MK II", {"DIG \xC2\xB7 SPECIAL", "The four-track industrial excavator. Four crawler modules, each on its own arm, spring and damper, keep a hundred tonnes on the ground over heaps, ruts and ledges, and its huge bucket moves hillsides."}},
    };
    return a;
}

/// The brand: DIRT over a gold SANDBOX (44 px, 900, 0.08em, a dark drop under it); returns its height.
float brand(ImDrawList* dl, const Fonts& F, ImVec2 o, float size) {
    for (int pass = 0; pass < 2; ++pass) {
        const ImVec2 d = pass == 0 ? ImVec2{0, 3} : ImVec2{0, 0};
        spaced(dl, F.black, size, {o.x + d.x, o.y + d.y}, pass == 0 ? DARK : PAPER, "DIRT", 0.08f);
        spaced(dl, F.black, size, {o.x + d.x, o.y + size * 0.95f + d.y}, pass == 0 ? DARK : GOLD, "SANDBOX", 0.08f);
    }
    return size * 0.95f * 2 + size * 0.3f;
}
}  // namespace

GarageResult draw_garage(const Fonts& F, Garage& g, std::span<const Card> cards, Settings& s) {
    GarageResult res;
    if (cards.empty()) return res;
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    g.selected = std::min(g.selected, cards.size() - 1);
    const Card& sel = cards[g.selected];
    const Info& m = sel.info;
    ImDrawList* bg = ImGui::GetBackgroundDrawList();

    // The shade: darker to the left and at the bottom, clear over the valley.
    const ImU32 c82 = rgba(18, 20, 22, 0.82f), c55 = rgba(18, 20, 22, 0.55f), c0 = rgba(18, 20, 22, 0), c35 = rgba(18, 20, 22, 0.35f),
                c85 = rgba(18, 20, 22, 0.85f);
    bg->AddRectFilledMultiColor({0, 0}, {view.x * 0.26f, view.y}, c82, c55, c55, c82);
    bg->AddRectFilledMultiColor({view.x * 0.26f, 0}, {view.x * 0.48f, view.y}, c55, c0, c0, c55);
    bg->AddRectFilledMultiColor({0, view.y * 0.6f}, {view.x, view.y * 0.76f}, c0, c0, c35, c35);
    bg->AddRectFilledMultiColor({0, view.y * 0.76f}, {view.x, view.y}, c35, c35, c85, c85);

    // The brand and its line.
    const bool small = view.y <= 760;
    const float bh = brand(bg, F, {44, 34}, small ? 36 : 44);
    wrapped(bg, F.regular, 13, {44, 34 + bh - 4}, SOFT,
            "A valley of soil, rock and water that behaves like the real thing. Pick a machine and shape the land.", 340);

    // The chosen machine (.detail): its kind, name, model, story, figures, and DRIVE.
    const float dw = view.x <= 760 ? view.x - 64 : 390;
    ImGui::SetNextWindowPos({44, small ? 160.0f : 190.0f});
    ImGui::SetNextWindowSize({dw, 0});
    if (begin_box("##detail", {0, 0}, 0, 0, false, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const auto it = about().find(m.name);
        const About a = it != about().end() ? it->second : About{"", ""};
        ImVec2 o = ImGui::GetCursorScreenPos();
        float y = o.y;
        if (*a.kind) {
            const float tw = spaced(nullptr, F.bold, 10, {}, 0, a.kind, 0.22f);
            dl->AddRectFilled({o.x, y}, {o.x + tw + 16, y + 19}, GOLD, 3);
            spaced(dl, F.bold, 10, {o.x + 8, y + 3}, DARK, a.kind, 0.22f);
            y += 19;
        }
        y += 10;
        spaced(dl, F.black, 32, {o.x, y}, PAPER, m.name.c_str(), 0.04f);
        y += 32 * 1.15f;
        spaced(dl, F.regular, 12, {o.x, y + 4}, GREY, m.model.c_str(), 0.3f);
        y += 4 + 16 + 12;
        y += wrapped(dl, F.regular, 14, {o.x, y}, BLURB, a.blurb, dw);
        y += 16;
        // The figures: weight, top speed, what it runs on, and its bucket or blade.
        struct Spec { std::string label, value, unit; };
        std::vector<Spec> specs{{"WEIGHT", fixed(sel.mass_t, 1), "t"},
                                {"TOP SPEED", fixed(m.top_speed * 3.6, m.top_speed * 3.6 < 10 ? 1 : 0), "km/h"},
                                {"RUNS ON", m.travel_label == "BRAKED" ? "WHEELS" : m.travel_label, ""}};
        if (!m.no_load && m.load_unit != "t") specs.push_back({m.load_label, fixed(m.capacity, 1), m.load_unit});
        const float tile = (dw - 8 * float(specs.size() - 1)) / float(specs.size());
        for (size_t i = 0; i < specs.size(); ++i) {
            const float x = o.x + float(i) * (tile + 8);
            dl->AddRectFilled({x, y}, {x + tile, y + 50}, PANEL, 8);
            dl->AddRect({x, y}, {x + tile, y + 50}, EDGE, 8);
            spaced(dl, F.regular, 9, {x + 10, y + 8}, GREY, specs[i].label.c_str(), 0.22f);
            const float vw = spaced(dl, F.bold, 17, {x + 10, y + 21}, PAPER, specs[i].value.c_str());
            if (!specs[i].unit.empty())
                spaced(dl, F.regular, 11, {x + 10 + vw + 3, y + 21 + ascent(F.bold, 17) - ascent(F.regular, 11)}, UNIT, specs[i].unit.c_str());
        }
        y += 50 + 18;
        // DRIVE ▸ and the keys that do the same.
        ImGui::SetCursorScreenPos({o.x, y});
        const char* drive = "DRIVE \xE2\x96\xB8";
        const float tw = spaced(nullptr, F.black, 15, {}, 0, drive, 0.18f);
        const ImVec2 bs{tw + 52, 15 * 1.33f + 24};
        if (ImGui::InvisibleButton("##drive", bs)) res.drive = true;
        const bool hover = ImGui::IsItemHovered(), held = ImGui::IsItemActive();
        const float dy = held ? 2.0f : 0.0f;
        dl->AddRectFilled({o.x, y + 4}, {o.x + bs.x, y + bs.y + 4}, BROWN, 8);
        dl->AddRectFilled({o.x, y + dy}, {o.x + bs.x, y + bs.y + dy}, hover ? rgba(242, 192, 98) : GOLD, 8);
        spaced(dl, F.black, 15, {o.x + 26, y + 12 + dy}, DARK, drive, 0.18f);
        rich(dl, F, 11, o.x + bs.x + 14, y + bs.y / 2 + 4, GREY, "{Enter} drive \xC2\xB7 {\xE2\x97\x82}{\xE2\x96\xB8} browse");
        ImGui::SetCursorScreenPos({o.x, y + bs.y + 16});
        static const std::string more[] = {"MULTIPLAYER", "LOAD A SAVED GAME"};
        const int c = seg(F, "more", std::span(more, g.saves ? 2 : 1), -1);
        res.multiplayer = c == 0;
        res.load = c == 1;
        ImGui::SetCursorScreenPos({o.x, y + bs.y + 46.0f});
        ImGui::Dummy({dw, 0});
    }
    end_box();

    // The machine's controls (.ctl), top right, when there is room.
    if (view.y > 640 && view.x > 1100) {
        const auto rows = help_for(m.name);
        hud::block("##ctl", {view.x - 18, 62}, {1, 0}, PANEL, 8, {12, 10}, true, [&](ImDrawList* dl, ImVec2 o) {
            spaced(dl, F.bold, 10, o, GOLD, "CONTROLS", 0.28f);
            const float gh = key_grid(dl, F, {o.x, o.y + 13 + 6}, rows, 12, 5);
            float widest = 0;  // at most 300 px with the padding
            for (const auto& r : rows)
                if (r.keys) widest = std::max(widest, F.regular->CalcTextSizeA(12, FLT_MAX, 0, r.text).x);
            return ImVec2{std::min(276.0f, widest + 70), 13 + 6 + gh};
        });
    }

    // The keyboard choice (.top .layout), top right.
    {
        const std::string opts[] = {s.layout == "auto" ? "AUTO \xC2\xB7 " + system_layout() : std::string("AUTO"), "QWERTY", "AZERTY"};
        const int cur = s.layout == "qwerty" ? 1 : s.layout == "azerty" ? 2 : 0;
        ImGui::SetNextWindowPos({view.x - 18, 16}, ImGuiCond_Always, {1, 0});
        if (begin_box("##keys", {6, 4}, 6, PANEL, true, ImGuiWindowFlags_AlwaysAutoResize)) {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const ImVec2 o = ImGui::GetCursorScreenPos();
            const float lw = spaced(dl, F.bold, 10, {o.x + 4, o.y + 13 - 10 * 0.68f}, GREY, "KEYS", 0.18f);
            ImGui::SetCursorScreenPos({o.x + 4 + lw + 8, o.y});
            if (const int c = seg(F, "lay", opts, cur); c >= 0) {
                s.layout = c == 1 ? "qwerty" : c == 2 ? "azerty" : "auto";
                res.layout = true;
            }
        }
        end_box();
    }

    // The fleet (.rail): every machine on a card, the chosen one raised and outlined.
    {
        const float card_w = 156, pic_h = 96, card_h = pic_h + 7 + 15 + 13 + 8, pad_x = 44;
        const float rail_h = 6 + card_h + 10 + 14;  // with room for the scroll bar
        const float y_rail = view.y - 26 - rail_h;
        // The head: THE FLEET and the count.
        const float hy = y_rail - 8 - 14;
        const float tw = spaced(bg, F.bold, 11, {pad_x, hy}, GOLD, "THE FLEET", 0.32f);
        spaced(bg, F.regular, 11, {pad_x + tw + 14, hy}, GREY,
               std::format("{} machines \xC2\xB7 drag to look around \xC2\xB7 the menu (Esc) brings you back here", cards.size()).c_str(), 0.1f);
        ImGui::SetNextWindowPos({0, y_rail});
        ImGui::SetNextWindowSize({view.x, rail_h});
        ImGui::PushStyleColor(ImGuiCol_ScrollbarBg, rgba(0, 0, 0, 0));
        ImGui::PushStyleColor(ImGuiCol_ScrollbarGrab, rgba(232, 176, 74, 0.2f));
        ImGui::PushStyleColor(ImGuiCol_ScrollbarGrabHovered, rgba(232, 176, 74, 0.4f));
        ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, 6);
        if (begin_box("##rail", {pad_x, 6}, 0, 0, false, ImGuiWindowFlags_HorizontalScrollbar)) {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const ImVec2 o = ImGui::GetCursorScreenPos();
            for (size_t i = 0; i < cards.size(); ++i) {
                const Card& c = cards[i];
                const float x = o.x + float(i) * (card_w + 10);
                ImGui::SetCursorScreenPos({x, o.y});
                ImGui::PushID(int(i));
                if (ImGui::InvisibleButton("##card", {card_w, card_h})) res.select = int(i);
                const bool hover = ImGui::IsItemHovered();
                if (hover && ImGui::IsMouseDoubleClicked(0)) res.drive = true;
                ImGui::PopID();
                const bool on = i == g.selected;
                const float lift = on ? 4.0f : hover ? 3.0f : 0.0f;
                const ImVec2 a{x, o.y + 4 - lift}, b{x + card_w, a.y + card_h};
                if (on) dl->AddRectFilled({a.x - 2, a.y - 2}, {b.x + 2, b.y + 2}, GOLD, 12);
                dl->AddRectFilled(a, b, rgba(28, 32, 35, 0.9f), 10);
                // The picture (sky until it is taken).
                const ImVec2 p1{b.x, a.y + pic_h};
                if (c.picture) dl->AddImageRounded(ImTextureRef(c.picture), a, p1, c.uv0, c.uv1, IM_COL32_WHITE, 10, ImDrawFlags_RoundCornersTop);
                else dl->AddRectFilledMultiColor(a, p1, rgba(169, 200, 221), rgba(169, 200, 221), rgba(216, 230, 238), rgba(216, 230, 238));
                dl->AddRect(a, b, on ? GOLD : hover ? rgba(232, 176, 74, 0.5f) : EDGE, 10);
                // .cn: the name; .ck: model · kind (and SPECIAL).
                dl->PushClipRect({a.x + 9, a.y}, {b.x - 9, b.y}, true);
                spaced(dl, F.bold, 11, {a.x + 9, p1.y + 7}, PAPER, c.info.name.c_str(), 0.08f);
                dl->PopClipRect();
                const auto it = about().find(c.info.name);
                std::string kind = it != about().end() ? it->second.kind : "";
                if (const auto k = kind.find(" \xC2\xB7 SPECIAL"); k != std::string::npos) kind.erase(k);
                const std::string ck = c.info.model + " \xC2\xB7 " + kind;
                const float kw = spaced(dl, F.regular, 9, {a.x + 9, p1.y + 7 + 15 + 1}, GREY, ck.c_str(), 0.2f);
                if (c.info.special) {
                    const float sx = a.x + 9 + kw + 4, sw = spaced(nullptr, F.regular, 9, {}, 0, "SPECIAL", 0.2f);
                    dl->AddRectFilled({sx, p1.y + 7 + 15}, {sx + sw + 8, p1.y + 7 + 15 + 13}, GOLD, 2);
                    spaced(dl, F.regular, 9, {sx + 4, p1.y + 7 + 15 + 1}, DARK, "SPECIAL", 0.2f);
                }
            }
            ImGui::SetCursorScreenPos(o);
            ImGui::Dummy({float(cards.size()) * (card_w + 10) - 10 + pad_x, card_h + 4});
            if (g.scroll) {
                const float centre = float(g.selected) * (card_w + 10) + card_w / 2;
                ImGui::SetScrollX(std::max(0.0f, centre - (view.x - 2 * pad_x) / 2));
                g.scroll = false;
            }
        }
        end_box();
        ImGui::PopStyleVar();
        ImGui::PopStyleColor(3);
    }
    if (res.select >= 0) {
        g.selected = size_t(res.select);
        g.scroll = true;
    }
    return res;
}

}  // namespace app::screens
