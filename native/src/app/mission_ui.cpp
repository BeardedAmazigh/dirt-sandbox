#include "app/mission_ui.hpp"

#include <algorithm>
#include <cmath>
#include <format>

#include <imgui.h>

namespace app {

namespace {
ImU32 rgba(int r, int g, int b, float a = 1) { return IM_COL32(r, g, b, int(a * 255)); }
const ImU32 PANEL = rgba(28, 32, 35, 0.92f), GOLD = rgba(232, 176, 74), GREY = rgba(160, 166, 170), WHITE = rgba(236, 238, 236);
const ImU32 WATER = rgba(96, 178, 226), GREEN = rgba(120, 200, 110), RED = rgba(226, 96, 80);

constexpr ImGuiWindowFlags kFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings |
                                    ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav;

void text(ImDrawList* dl, ImFont* f, float size, ImVec2 p, ImU32 c, const std::string& s, float wrap = 0) {
    dl->AddText(f, size, p, c, s.c_str(), nullptr, wrap);
}
float width(ImFont* f, float size, const std::string& s) { return f->CalcTextSizeA(size, 1e9f, 0, s.c_str()).x; }
float height(ImFont* f, float size, const std::string& s, float wrap) { return f->CalcTextSizeA(size, 1e9f, wrap, s.c_str()).y; }

// A world point on screen, or false if behind the camera.
bool project(const render::Camera& c, double x, double y, double z, ImVec2& out) {
    const auto p = c.view_proj().apply({x, y, z});
    if (p[3] <= 0.1) return false;
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    out = {float((p[0] / p[3] + 1) * 0.5 * view.x), float((1 - p[1] / p[3]) * 0.5 * view.y)};
    return true;
}

// A beacon: a diamond with a label and distance, pinned to the screen's edge when off screen.
void beacon(ImDrawList* dl, const hud::Fonts& f, const render::Camera& c, double x, double y, double z, ImU32 col, const std::string& label,
            double dist) {
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    ImVec2 p;
    bool on = project(c, x, y, z, p);
    if (!on) {  // behind: point the way along the screen's bottom edge
        const double side = (x - c.eye.x) * c.right.x + (z - c.eye.z) * c.right.z;
        p = {side < 0 ? 40.f : view.x - 40.f, view.y * 0.5f};
    }
    p.x = std::clamp(p.x, 40.f, view.x - 40.f);
    p.y = std::clamp(p.y, 90.f, view.y - 60.f);
    const float s = 9;
    dl->AddQuadFilled({p.x, p.y - s}, {p.x + s, p.y}, {p.x, p.y + s}, {p.x - s, p.y}, col);
    dl->AddQuad({p.x, p.y - s}, {p.x + s, p.y}, {p.x, p.y + s}, {p.x - s, p.y}, rgba(16, 16, 14), 2);
    const std::string t = std::format("{}  {:.0f} m", label, dist);
    const float w = width(f.bold, 13, t);
    dl->AddRectFilled({p.x - w / 2 - 6, p.y - s - 22}, {p.x + w / 2 + 6, p.y - s - 4}, rgba(20, 22, 18, 0.8f), 4);
    text(dl, f.bold, 13, {p.x - w / 2, p.y - s - 20}, col, t);
}

const char* kBriefing =
    "The lake up on the hill to the north-west sits more than 3 m above the river. Dig a canal from the lake's shore "
    "down to the river so that its water runs all the way.";
const char* kSteps[] = {
    "Open a cut in the lake's rim, then dig the canal down towards the river.",
    "Keep the canal's floor below the lake's surface and sloping down all the way: water does not run uphill.",
    "Follow the yellow stakes (the easiest line), or find your own way.",
    "The mission is won when the lake's water reaches the river and keeps flowing for 10 seconds.",
};
}  // namespace

void MissionUi::push(const mission::Event& e) {
    const bool big = e.kind == mission::Event::reached || e.kind == mission::Event::won || e.kind == mission::Event::canal;
    feed_.push_front({e.text, 0, big});
    while (feed_.size() > 5) feed_.pop_back();
    if (e.kind == mission::Event::won) win_card = true;
}

bool MissionUi::enter() {
    if (briefing) {
        briefing = false;
        started_ = true;
        return true;
    }
    if (win_card) {
        win_card = false;
        return true;
    }
    return false;
}

void MissionUi::draw(const hud::Fonts& f, const Frame& fr, double dt) {
    if (!fr.m) return;
    const auto& m = *fr.m;
    clock_ += dt;
    for (auto& msg : feed_) msg.age += dt;
    while (!feed_.empty() && feed_.back().age > 8) feed_.pop_back();
    const ImVec2 view = ImGui::GetIO().DisplaySize;

    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize(view);
    ImGui::Begin("##mission", nullptr, kFlags | ImGuiWindowFlags_NoInputs);
    ImDrawList* dl = ImGui::GetWindowDrawList();

    // ---- Markers in the 3D view (not under the cards).
    if (!card_open()) {
        const auto [lx, lz] = m.lake_centre();
        const auto [tx, tz] = m.target();
        auto dist = [&](double x, double z) { return std::hypot(x - fr.you_x, z - fr.you_z); };
        // The route's stakes within 90 m: small posts standing on the starting ground.
        if (!m.won())
            for (const auto& [x, z] : m.route()) {
                const double d = dist(x, z);
                if (d > 90 || d < 3) continue;
                const double y = mapgen::surface_at(x, z);
                ImVec2 a, b;
                if (!project(fr.camera, x, y, z, a) || !project(fr.camera, x, y + 1.6, z, b)) continue;
                const float alpha = float(std::clamp(1.2 - d / 90, 0.25, 1.0));
                dl->AddLine(a, b, rgba(30, 26, 18, alpha), 4);
                dl->AddLine(a, b, rgba(232, 176, 74, alpha), 2);
                dl->AddCircleFilled(b, 3, rgba(232, 176, 74, alpha));
            }
        if (!m.won()) {
            beacon(dl, f, fr.camera, lx, m.lake_level() + 6, lz, WATER, "LAKE", dist(lx, lz));
            beacon(dl, f, fr.camera, tx, mapgen::surface_at(tx, tz) + 4, tz, GREEN, "RIVER", dist(tx, tz));
            if (m.canal()) {
                const auto [wx, wz] = m.front();
                beacon(dl, f, fr.camera, wx, m.lake_level() + 2, wz, rgba(170, 220, 250), "WATER FRONT", dist(wx, wz));
            }
        }
    }

    // ---- The objective tracker: top left.
    {
        const ImVec2 o{18, 66};  // under the machine bar
        const float w = 340;
        float y = o.y + 12;
        const float x = o.x + 14;
        std::vector<std::pair<std::string, ImU32>> lines;
        std::string status;
        ImU32 status_c = WHITE;
        if (m.won()) { status = "Complete! The lake flows into the river."; status_c = GREEN; }
        else if (m.joined()) { status = std::format("Water reached the river: hold it {:.0f} s", std::max(0.0, mission::kHold - m.held())); status_c = WATER; }
        else if (m.canal()) status = "Water is in the canal: keep digging towards the river";
        else status = "Cut a canal from the lake down to the river";
        const float st_h = height(f.regular, 14, status, w - 28);
        const float team_h = fr.team.empty() ? 0.f : 10 + 16 + 18 * float(fr.team.size());
        const float h = 12 + 16 + 8 + st_h + 10 + 14 + 10 + 18 + 18 + 12 + team_h;
        dl->AddRectFilled(o, {o.x + w, o.y + h}, PANEL, 10);
        text(dl, f.bold, 11, {x, y}, GOLD, "MISSION 1  \xC2\xB7  BRING THE LAKE TO THE RIVER");
        y += 16 + 8;
        text(dl, f.regular, 14, {x, y}, status_c, status, w - 28);
        y += st_h + 10;
        // Progress bar.
        const float bw = w - 28, p = float(m.won() ? 1.0 : m.joined() ? 1.0 : m.best());
        dl->AddRectFilled({x, y}, {x + bw, y + 14}, rgba(58, 64, 69), 4);
        if (p > 0) dl->AddRectFilled({x, y}, {x + std::max(8.f, bw * p), y + 14}, m.joined() || m.won() ? GREEN : WATER, 4);
        if (m.joined() && !m.won()) {  // the hold count, over the bar
            const float hp = float(std::clamp(m.held() / mission::kHold, 0.0, 1.0));
            dl->AddRectFilled({x, y + 10}, {x + bw * hp, y + 14}, GOLD, 2);
        }
        const std::string pct = std::format("{:.0f} %", p * 100);
        text(dl, f.bold, 12, {x + bw - width(f.bold, 12, pct) - 4, y}, WHITE, pct);
        y += 14 + 10;
        // The slope helper: the ground under you against the lake's surface.
        const double above = fr.ground_y - m.lake_level();
        std::string slope;
        ImU32 sc = GREY;
        if (above > 0.05) { slope = std::format("Ground here: {:.1f} m above the lake's surface", above); sc = rgba(230, 200, 140); }
        else { slope = std::format("Ground here: {:.1f} m below the lake's surface: water can run here", -above); sc = GREEN; }
        text(dl, f.regular, 13, {x, y}, sc, slope);
        y += 18;
        const int s = int(m.elapsed());
        text(dl, f.regular, 13, {x, y}, GREY,
             std::format("River {:.0f} m away  \xC2\xB7  time {}:{:02d}", m.river_distance(fr.you_x, fr.you_z), s / 60, s % 60));
        if (!fr.team.empty()) {  // who moved what (multiplayer)
            y += 18 + 10;
            text(dl, f.bold, 11, {x, y}, GOLD, "THE TEAM  \xC2\xB7  EARTH MOVED");
            y += 16;
            for (const auto& [name, moved] : fr.team) {
                text(dl, f.regular, 13, {x, y}, WHITE, name);
                const std::string v = std::format("{:.1f} m\xC2\xB3", moved);
                text(dl, f.bold, 13, {x + w - 28 - width(f.bold, 13, v), y}, WHITE, v);
                y += 18;
            }
        }
    }

    // ---- The message feed: under the machine bar, centred.
    {
        float y = 112;
        for (const auto& msg : feed_) {
            const float a = float(std::clamp((8 - msg.age) / 1.5, 0.0, 1.0));
            const float size = msg.big ? 20.f : 15.f;
            const float w = width(f.bold, size, msg.text);
            dl->AddRectFilled({view.x / 2 - w / 2 - 14, y}, {view.x / 2 + w / 2 + 14, y + size + 14}, rgba(20, 24, 26, 0.82f * a), 8);
            text(dl, f.bold, size, {view.x / 2 - w / 2, y + 7}, msg.big ? rgba(170, 220, 250, a) : rgba(236, 238, 236, a), msg.text);
            y += size + 20;
        }
    }

    // ---- A contextual tip: bottom centre, above the help line.
    if (!card_open() && !m.won() && !fr.help_open) {
        std::string tip;
        const bool digger = fr.machine.find("EXCAVATOR") != std::string::npos || fr.machine.find("DOZER") != std::string::npos || fr.machine.find("TRENCHER") != std::string::npos ||
                            fr.machine.find("LOADER") != std::string::npos || fr.machine.find("GRADER") != std::string::npos;
        const double to_route = [&] {
            double best = 1e9;
            for (const auto& [x, z] : m.route()) best = std::min(best, std::hypot(x - fr.you_x, z - fr.you_z));
            return best;
        }();
        if (!digger) tip = "Tip: excavators, dozers and loaders do the digging. Switch machine with V or the bar at the top.";
        else if (to_route > 40 && !m.canal()) tip = "Tip: follow the LAKE marker, or open the map (P) to see the suggested line of the canal.";
        else if (!m.canal() && fr.ground_y - m.lake_level() > 0.05) tip = "Tip: dig here until the floor is below the lake's surface, then open the rim to let the water in.";
        else if (m.canal()) tip = "Tip: deepen any high spot where the water stops. The WATER FRONT marker shows how far it has got.";
        if (!tip.empty()) {
            const float w = width(f.regular, 14, tip);
            const float yy = view.y - 70;
            dl->AddRectFilled({view.x / 2 - w / 2 - 12, yy}, {view.x / 2 + w / 2 + 12, yy + 26}, rgba(20, 24, 26, 0.7f), 6);
            text(dl, f.regular, 14, {view.x / 2 - w / 2, yy + 5}, rgba(240, 230, 200), tip);
        }
    }
    ImGui::End();

    // ---- The briefing and the win card (they take clicks).
    auto card = [&](const char* id, float w, auto&& body) {
        ImGui::SetNextWindowPos({0, 0});
        ImGui::SetNextWindowSize(view);
        ImGui::Begin(id, nullptr, kFlags);
        ImDrawList* cdl = ImGui::GetWindowDrawList();
        cdl->AddRectFilled({0, 0}, view, rgba(0, 0, 0, 0.35f));
        const ImVec2 o{std::round((view.x - w) / 2), std::round(view.y * 0.18f)};
        const float h = body(cdl, o, true);  // measure
        cdl->AddRectFilled(o, {o.x + w, o.y + h}, PANEL, 12);
        cdl->AddRect(o, {o.x + w, o.y + h}, rgba(232, 176, 74, 0.5f), 12, 0, 1.5f);
        body(cdl, o, false);
        // The button.
        const char* label = briefing ? "LET'S DIG  (Enter)" : "KEEP PLAYING  (Enter)";
        const float bw = width(f.bold, 15, label) + 40;
        const ImVec2 b0{o.x + w / 2 - bw / 2, o.y + h - 56}, b1{b0.x + bw, b0.y + 38};
        ImGui::SetCursorScreenPos(b0);
        const bool clicked = ImGui::InvisibleButton("##go", {bw, 38});
        cdl->AddRectFilled(b0, b1, ImGui::IsItemHovered() ? rgba(246, 196, 96) : GOLD, 8);
        cdl->AddText(f.bold, 15, {b0.x + 20, b0.y + 10}, rgba(28, 30, 32), label);
        ImGui::End();
        if (clicked) enter();
    };
    if (briefing) {
        card("##briefing", 560, [&](ImDrawList* cdl, ImVec2 o, bool measure) {
            float y = o.y + 22;
            const float x = o.x + 28, wrap = 560 - 56;  // a width, as ImGui takes it
            if (!measure) text(cdl, f.bold, 12, {x, y}, GOLD, "MISSION 1");
            y += 20;
            if (!measure) text(cdl, f.black ? f.black : f.bold, 26, {x, y}, WHITE, "Bring the lake to the river");
            y += 40;
            if (!measure) text(cdl, f.regular, 15, {x, y}, rgba(220, 222, 220), kBriefing, wrap);
            y += height(f.regular, 15, kBriefing, 560 - 56) + 16;
            for (const char* s : kSteps) {
                if (!measure) {
                    cdl->AddCircleFilled({x + 5, y + 9}, 3.5f, GOLD);
                    text(cdl, f.regular, 14, {x + 18, y}, rgba(220, 222, 220), s, wrap - 18);
                }
                y += height(f.regular, 14, s, 560 - 56 - 18) + 8;
            }
            y += 6;
            if (!measure) text(cdl, f.regular, 13, {x, y}, GREY, "P  map    \xC2\xB7    H  controls    \xC2\xB7    V  switch machine");
            y += 22 + 16;
            return y + 38 + 18 - o.y;
        });
    } else if (win_card) {
        if (won_at_ < 0) won_at_ = m.elapsed();
        card("##won", 480, [&](ImDrawList* cdl, ImVec2 o, bool measure) {
            float y = o.y + 22;
            const float x = o.x + 28;
            if (!measure) text(cdl, f.bold, 12, {x, y}, GREEN, "MISSION COMPLETE");
            y += 20;
            if (!measure) text(cdl, f.black ? f.black : f.bold, 26, {x, y}, WHITE, "The lake flows into the river!");
            y += 42;
            const int s = int(won_at_);
            const std::string t = std::format("Time: {}:{:02d}", s / 60, s % 60);
            if (!measure) text(cdl, f.regular, 16, {x, y}, rgba(220, 222, 220), t);
            y += 26;
            for (const auto& [name, moved] : fr.team) {  // multiplayer: everyone's share
                if (!measure) {
                    text(cdl, f.regular, 15, {x, y}, WHITE, name);
                    const std::string v = std::format("{:.1f} m\xC2\xB3 moved", moved);
                    text(cdl, f.bold, 15, {x + 480 - 56 - width(f.bold, 15, v), y}, WHITE, v);
                }
                y += 22;
            }
            if (!fr.team.empty()) y += 6;
            if (!measure) text(cdl, f.regular, 14, {x, y}, GREY, fr.team.empty() ? "Well dug. The site is yours: keep building." : "Well dug, all of you. The site is yours: keep building.");
            y += 22 + 16;
            return y + 38 + 18 - o.y;
        });
    }
}

}  // namespace app
