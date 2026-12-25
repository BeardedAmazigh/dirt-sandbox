#include "app/hud.hpp"
#include "app/ui_draw.hpp"

#include <SDL3/SDL.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <map>

namespace app::hud {

using machines::Driven;

Info info_of(Driven::Entry& e) {
    Info i;
    i.speed = e.machine->speed();
    if (auto* x = e.excavator) {
        // excavator.ts: the spec's name, model and travel label; the walker is special and walks.
        i.name = x->spec.name;
        i.model = x->spec.model;
        i.travel_label = x->legs ? "LEGS" : "TRACKS";
        i.special = bool(x->legs);
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        if (x->spec.hammer) {
            i.load_label = "HAMMER";
            i.load_unit = "/s";
            i.capacity = x->spec.hammer->blows;
            i.load = x->hammering ? i.capacity : 0;
        }
        if (x->grip) {
            const bool sorting = x->rig.rig.at(x->rig.grapple->tools[1].root).visible;  // (as a guest sees it too)
            i.model += sorting ? " \xC2\xB7 SORTING GRAPPLE" : " \xC2\xB7 ROCK GRAPPLE";
            i.load_label = "GRAPPLE";
            i.load_unit = "t";
            i.load = x->grip->load() / 1000;
            i.capacity = x->lift_capacity() / 1000;
        }
        i.moved = x->moved;
        i.top_speed = x->legs ? machines::Legs::top_speed() * x->legs->forward_scale : machines::excavator_detail::TRAVEL.max_speed * x->spec.travel_scale;
    } else if (auto* x = e.loader) {
        i.name = "WHEEL LOADER";
        i.model = "WL-19";
        i.travel_label = "WHEELS";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.backhoe) {
        const bool loader = x->seat == machines::BackhoeLoader::Seat::loader;
        i.name = "BACKHOE LOADER";
        i.model = "BL-8";
        i.travel_label = loader ? "WHEELS" : "BRAKED";
        i.load_label = loader ? "LOADER" : "BACKHOE";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.dozer) {
        i.name = x->spec.name;
        i.model = x->spec.model;
        i.travel_label = "TRACKS";
        i.load_label = "BLADE";
        i.load = x->load;
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.trencher) {
        i.name = "CHAIN TRENCHER";
        i.model = "CT-19";
        i.travel_label = "TRACKS";
        i.load_label = "DEPTH";
        i.load_unit = "m";
        i.load = x->depth;
        i.capacity = machines::Trencher::DEPTH;
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.grader) {
        i.name = "MOTOR GRADER";
        i.model = "MG-14";
        i.travel_label = "WHEELS";
        i.load_label = "BLADE";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.recovery) {
        i.name = "RECOVERY CRANE";
        i.model = "RC-30";
        i.travel_label = "TRACKS";
        i.load_label = "HOOK";
        i.load_unit = i.moved_unit = "t";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved();
        i.top_speed = x->top_speed();
    } else if (auto* x = e.crane) {
        const bool mc = e.name == "crane MC-60";
        i.name = mc ? "MOBILE CRANE" : "TRUCK CRANE";
        i.model = mc ? "MC-60" : "TC-16";
        i.travel_label = "WHEELS";
        i.load_label = "HOOK";
        i.load_unit = i.moved_unit = "t";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved();
        i.top_speed = x->top_speed();
    } else if (auto* x = e.transporter) {
        i.name = "TRANSPORTER";
        i.model = "TL-60";
        i.travel_label = "WHEELS";
        i.load_label = "DECK";
        i.load_unit = i.moved_unit = "t";
        i.moved_label = "HAULED";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved();
        i.top_speed = x->top_speed();
    } else if (auto* x = dynamic_cast<machines::DumpTruck*>(e.machine.get())) {
        i.name = x->tspec.name;
        i.model = x->tspec.model;
        i.travel_label = "WHEELS";
        i.load_label = "BODY";
        i.load = x->load();
        i.capacity = x->tspec.capacity;
        i.moved = x->bed.poured;
        i.top_speed = x->top_speed();
    } else if (auto* x = dynamic_cast<machines::Car*>(e.machine.get())) {
        i.name = x->spec.name;
        i.model = x->spec.model;
        i.travel_label = "WHEELS";
        i.no_load = true;
        i.moved_label = "DRIVEN";
        i.moved_unit = "m";
        i.capacity = 1;
        i.moved = x->odometer;
        i.top_speed = x->top_speed();
    } else if (e.chassis) {
        i.name = e.name;
        i.travel_label = "WHEELS";
        i.top_speed = e.chassis->top_speed();
    }
    return i;
}

void apply_gear(Driven::Entry& e, Gear& g, machines::Input& c) {
    if (g.cruise) {
        if (c.throttle < -0.05) g.cruise = false;
        else c.throttle = 1;
    }
    const double share = g.share();
    if (e.chassis) e.chassis->speed_limit = share;
    else c.throttle *= share;
}

void reset_machine(sim::World& world, Driven::Entry& e) {
    auto& m = *e.machine;
    auto& phys = world.physics();
    const auto t = m.translation();
    const double y = world.terrain().height_at(t[0], t[2]) + 1.5;
    // new Euler().setFromQuaternion(root.quaternion, 'YXZ').y
    const auto q = machines::world_quat(m.root);
    const double m11 = 1 - 2 * (q.y * q.y + q.z * q.z), m13 = 2 * (q.x * q.z + q.w * q.y);
    const double m23 = 2 * (q.y * q.z - q.w * q.x), m31 = 2 * (q.x * q.z - q.w * q.y), m33 = 1 - 2 * (q.x * q.x + q.y * q.y);
    const double yaw = std::abs(std::clamp(m23, -1.0, 1.0)) < 0.9999999 ? std::atan2(m13, m33) : std::atan2(-m31, m11);
    const float pose[7] = {float(t[0]), float(y), float(t[2]), 0, float(std::sin(yaw / 2)), 0, float(std::cos(yaw / 2))};
    const float zero[6] = {0, 0, 0, 0, 0, 0};
    (void)phys.set_poses(std::span(&m.body, 1), pose, true);
    (void)phys.set_velocities(std::span(&m.body, 1), zero, true);
    if (e.transporter) e.transporter->bring_trailer();
    Driven::reset_contacts(e);
}

// ---------------------------------------------------------------------------------------------- help (hud.ts HELP)

namespace {
constexpr HelpRow EXCAVATOR[] = {{"WS", "drive"},           {"AD", "turn"},           {"QE", "swing house"},
                                 {"IK", "boom up / down"},  {"JL", "stick in / out"}, {"UO", "bucket curl / dump"}};
constexpr HelpRow WALKER[] = {{"WS", "walk forward / back"}, {"AD", "turn on the spot"}, {"QE", "swing house"},
                              {"IK", "boom up / down"},      {"JL", "stick in / out"},   {"UO", "bucket curl / dump"}};
constexpr HelpRow LOADER[] = {{"WS", "drive forward / reverse"}, {"AD", "steer"}, {"IK", "lift arm up / down"}, {"UO", "bucket curl / dump"}};
constexpr HelpRow BACKHOE[] = {{"C", "turn the seat: loader / backhoe"},
                               {"TG", "stabilisers down / up"},
                               {nullptr, "Facing the loader"},
                               {"WS", "drive forward / reverse"},
                               {"AD", "steer"},
                               {"IK", "loader arm up / down"},
                               {"UO", "bucket roll back / dump"},
                               {nullptr, "Facing the backhoe"},
                               {"QE", "swing left / right"},
                               {"IK", "boom up / down"},
                               {"JL", "dipper in / out"},
                               {"UO", "bucket curl / dump"}};
constexpr HelpRow GRADER[] = {{"WS", "drive forward / reverse"},
                              {"AD", "steer"},
                              {"IK", "blade up / down"},
                              {"UO", "bank blade (left / right end up)"},
                              {"JL", "turn the circle (blade angle)"},
                              {"QE", "side-shift blade left / right"},
                              {"TG", "front blade up / down"},
                              {"BN", "ripper up / down"}};
constexpr HelpRow DOZER[] = {{"WS", "drive forward / reverse"},
                             {"AD", "turn"},
                             {"IK", "blade up / down"},
                             {"UO", "blade pitch back / forward"},
                             {"QE", "tilt blade (left / right end up)"}};
constexpr HelpRow HEAVY_DOZER[] = {{"WS", "drive forward / reverse"},
                                   {"AD", "turn"},
                                   {"IK", "blade up / down"},
                                   {"UO", "blade pitch back / forward"},
                                   {"QE", "tilt blade (left / right end up)"},
                                   {"BN", "ripper up / down"},
                                   {"JL", "ripper teeth back / forward"}};
constexpr HelpRow BREAKER[] = {{"WS", "drive forward / reverse"},
                               {"AD", "turn"},
                               {"QE", "swing the house"},
                               {"IK", "boom up / down"},
                               {"JL", "stick in / out"},
                               {"UO", "tilt the breaker"},
                               {"TG", "start / stop the hammer"}};
constexpr HelpRow HANDLER[] = {{"WS", "drive forward / reverse"},
                               {"AD", "turn"},
                               {"QE", "swing the house"},
                               {"IK", "boom up / down"},
                               {"JL", "stick in / out"},
                               {"TG", "close / open the grapple"},
                               {"BN", "turn the grapple"},
                               {"UO", "tilt the grapple"},
                               {"C", "rock grapple / sorting grapple"}};
constexpr HelpRow TRENCHER[] = {{"K", "lower the boom (the chain starts)"},
                                {"S", "dig: back away from the boom"},
                                {"I", "raise the boom out of the trench"},
                                {"WS", "drive towards the boom / away"},
                                {"AD", "turn"},
                                {"JL", "crumber shoe in / out"},
                                {"UO", "crumber arm up / down"}};
constexpr HelpRow TRUCK[] = {{"WS", "drive forward / reverse (brake)"}, {"AD", "steer"}, {"IK", "tip body up / lower"}};
constexpr HelpRow CAR[] = {{"WS", "drive forward / reverse (brake)"}, {"AD", "steer"}};
constexpr HelpRow CRANE[] = {{"WS", "drive forward / reverse (brake)"},
                             {"AD", "steer"},
                             {"TG", "outriggers out and down / up and in"},
                             {"QE", "slew house (boom raised)"},
                             {"IK", "boom up / down"},
                             {"JL", "hoist up / lower hook"},
                             {"UO", "hook on the load / release"}};
constexpr HelpRow RECOVERY[] = {{"WS", "drive forward / reverse"}, {"AD", "turn"},
                                {"QE", "slew house"},              {"IK", "boom up / down"},
                                {"JL", "hoist up / lower both hooks"}, {"UO", "hook on the load / release"}};
constexpr HelpRow TRANSPORTER[] = {{"WS", "drive forward / reverse"}, {"AD", "steer"}, {"K", "lower the ramps"}, {"I", "raise the ramps"}};
// The keys every machine shares (hud.ts, below the machine's own).
constexpr HelpRow COMMON[] = {{"14", "gear 1\xE2\x80\x93" "4 (slow \xE2\x80\xA6 full speed)"},
                              {"F", "cruise control on / off ({S} stops)"},
                              {"V", "switch machine (or click its name at the top)"},
                              {"R", "reset machine ({Shift}+{R}: back to the hangar)"},
                              {"M", "mute"},
                              {"X", "contour lines on / off"},
                              {"\x02", "full screen on / off (or {Alt}+{Enter})"},
                              {"P", "map (the minimap is at the bottom right)"},
                              {"\x01", "orbit camera \xC2\xB7 wheel zoom"}};
}  // namespace

std::span<const HelpRow> common_help() { return COMMON; }

std::span<const HelpRow> help_for(const std::string& name) {
    static const std::map<std::string, std::span<const HelpRow>> help{
        {"EXCAVATOR", EXCAVATOR},     {"HEAVY EXCAVATOR", EXCAVATOR}, {"WALKING EXCAVATOR", WALKER}, {"WHEEL LOADER", LOADER}, {"BACKHOE LOADER", BACKHOE},
        {"MOTOR GRADER", GRADER},     {"BULLDOZER", DOZER}, {"HEAVY BULLDOZER", HEAVY_DOZER},          {"CRAWLER DOZER", DOZER}, {"DUMP TRUCK", TRUCK},
        {"HAUL TRUCK", TRUCK},        {"SITE CAR", CAR},             {"CREW WAGON", CAR},      {"TRUCK CRANE", CRANE},
        {"MOBILE CRANE", CRANE},      {"RECOVERY CRANE", RECOVERY},  {"TRANSPORTER", TRANSPORTER},
        {"CHAIN TRENCHER", TRENCHER}, {"ROCK BREAKER", BREAKER}, {"ROCK HANDLER", HANDLER}};
    const auto it = help.find(name);
    return it == help.end() ? std::span<const HelpRow>{} : it->second;
}

namespace {
std::string layout_ = "auto";
}
void set_layout(const std::string& l) { layout_ = l; }

std::string key_label(char us) {
    if (us == '\x02') return "F11";
    // keys.ts: a layout the player picked wins over what the system says.
    if (layout_ == "qwerty") return std::string(1, us);
    if (layout_ == "azerty") {
        switch (us) {
            case 'Q': return "A";
            case 'A': return "Q";
            case 'W': return "Z";
            case 'Z': return "W";
            case 'M': return ",";
            default: return std::string(1, us);
        }
    }
    SDL_Scancode sc = SDL_SCANCODE_UNKNOWN;
    if (us >= 'A' && us <= 'Z') sc = SDL_Scancode(SDL_SCANCODE_A + (us - 'A'));
    else if (us >= '1' && us <= '9') sc = SDL_Scancode(SDL_SCANCODE_1 + (us - '1'));
    if (sc == SDL_SCANCODE_UNKNOWN) return std::string(1, us);
    // keys.ts keyLabel: what that key types, if it is one printable character.
    const SDL_Keycode k = SDL_GetKeyFromScancode(sc, SDL_KMOD_NONE, false);
    const char* n = SDL_GetKeyName(k);
    if (!n || !*n) return std::string(1, us);
    const std::string s(n);
    const bool one = s.size() == 1 || (s.size() <= 4 && (uint8_t(s[0]) & 0xC0) == 0xC0 &&
                                       std::all_of(s.begin() + 1, s.end(), [](char c) { return (uint8_t(c) & 0xC0) == 0x80; }));
    return one ? s : std::string(1, us);
}

// ---------------------------------------------------------------------------------------------- fonts and drawing

Fonts load_fonts() {
    Fonts f;
    auto& io = ImGui::GetIO();
    std::filesystem::path dir;
    if (const char* w = std::getenv("WINDIR")) dir = std::filesystem::path(w) / "Fonts";
    auto add = [&](const char* file) -> ImFont* {
        const auto p = dir / file;
        std::error_code ec;
        if (dir.empty() || !std::filesystem::exists(p, ec)) return nullptr;
        ImFont* font = io.Fonts->AddFontFromFileTTF(p.string().c_str(), 14.0f);
        if (font) {
            // Symbols the UI face lacks (the credits' stars) from the symbol face.
            const auto sym = dir / "seguisym.ttf";
            if (std::filesystem::exists(sym, ec)) {
                ImFontConfig c;
                c.MergeMode = true;
                io.Fonts->AddFontFromFileTTF(sym.string().c_str(), 14.0f, &c);
            }
        }
        return font;
    };
    f.regular = add("segoeui.ttf");
    f.bold = add("segoeuib.ttf");
    f.black = add("seguibl.ttf");
    if (!f.regular) f.regular = io.Fonts->AddFontDefault();
    if (!f.bold) f.bold = f.regular;
    if (!f.black) f.black = f.bold;
    io.FontDefault = f.regular;
    return f;
}


int draw(const Fonts& F, const Frame& fr) {
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    const Info& m = fr.info;
    int picked = -1;

    // The machine panel (.panel.machine): bottom left, at least 270 px wide.
    block("##machine", {18, view.y - 18}, {0, 1}, PANEL, 10, {16, 12}, true, [&](ImDrawList* dl, ImVec2 o) {
        float y = o.y, w = 270 - 32;
        // Title: name, model, SPECIAL (11 px bold gold, 0.32em; model grey 0.15em).
        float x = o.x;
        x += spaced(dl, F.bold, 11, {x, y}, GOLD, m.name.c_str(), 0.32f);
        x += 6 + 11 * 0.32f;
        x += spaced(dl, F.bold, 11, {x, y}, GREY, m.model.c_str(), 0.15f);
        if (m.special) {
            x += 6;
            const float tw = spaced(nullptr, F.bold, 9, {}, 0, "SPECIAL", 0.15f);
            dl->AddRectFilled({x, y + 1}, {x + tw + 10, y + 14}, GOLD, 2);
            spaced(dl, F.bold, 9, {x + 5, y + 2}, DARK, "SPECIAL", 0.15f);
            x += tw + 10;
        }
        w = std::max(w, x - o.x);
        y += 15 + 8;
        // A row: label (10 px grey, 0.2em, 64 px), then the value and its unit, on one baseline (gap 10 px).
        auto label = [&](float base, const char* s) { spaced(dl, F.regular, 10, {o.x, base - ascent(F.regular, 10)}, GREY, s, 0.2f); };
        auto text = [&](ImFont* f, float size, float& at, float base, ImU32 col, const std::string& s) {
            at += spaced(dl, f, size, {at, base - ascent(f, size)}, col, s.c_str()) + 10;
        };
        const float col0 = o.x + 64 + 10;
        // Travel: the speed (22 px bold) in km/h.
        {
            const float base = y + 5 + ascent(F.bold, 22);
            label(base, m.travel_label.c_str());
            float at = col0;
            text(F.bold, 22, at, base, PAPER, fixed(m.speed * 3.6, 1));
            text(F.regular, 12, at, base, UNIT, "km/h");
            y = base + 22 * 0.33f + 5;
        }
        // Load: bar (110 x 8, gold gradient; red when over) and the load as text.
        if (!m.no_load) {
            const float base = y + 5 + ascent(F.regular, 14);
            label(base, m.load_label.c_str());
            const double frac = m.capacity != 0 ? m.load / m.capacity : 0;
            const ImVec2 b0{col0, base - 8}, b1{col0 + 110, base};
            dl->AddRectFilled(b0, b1, rgba(58, 64, 69), 4);
            const float fill = float(std::round(std::min(1.0, std::max(0.0, frac)) * 100) / 100) * 110;
            if (fill > 0) {
                if (frac > 1) dl->AddRectFilled(b0, {b0.x + fill, b1.y}, rgba(208, 64, 46), 4);
                else {
                    dl->PushClipRect(b0, {b0.x + fill, b1.y}, true);
                    dl->AddRectFilledMultiColor(b0, {b0.x + 110, b1.y}, rgba(192, 106, 55), GOLD, GOLD, rgba(192, 106, 55));
                    dl->PopClipRect();
                }
            }
            float at = col0 + 110 + 10;
            const std::string t = m.load_unit == "t" ? std::format("{} / {} t", fixed(m.load, 1), fixed(m.capacity, 1))
                                                     : std::format("{} {}", fixed(m.load, 2), m.load_unit);
            text(F.regular, 12, at, base, UNIT, t);
            w = std::max(w, at - o.x);
            y = base + 14 * 0.33f + 5;
        }
        // Gear: n / 4 · up to X km/h · CRUISE.
        {
            const float base = y + 5 + ascent(F.regular, 14);
            label(base, "GEAR");
            float at = col0;
            text(F.regular, 14, at, base, PAPER, std::to_string(fr.gear.gear));
            const double top = m.top_speed * fr.gear.share() * 3.6;
            at += spaced(dl, F.regular, 12, {at, base - ascent(F.regular, 12)}, UNIT,
                         std::format("/ {} \xC2\xB7 up to {} km/h", GEAR_SHARE.size(), fixed(top, top < 10 ? 1 : 0)).c_str());
            if (fr.gear.cruise) {
                at += spaced(dl, F.regular, 12, {at, base - ascent(F.regular, 12)}, UNIT, " \xC2\xB7 ");
                const float tw = spaced(nullptr, F.bold, 10, {}, 0, "CRUISE", 0.12f);
                dl->AddRectFilled({at, base - 10}, {at + tw + 8, base + 3}, GOLD, 2);
                spaced(dl, F.bold, 10, {at + 4, base - ascent(F.bold, 10)}, DARK, "CRUISE", 0.12f);
                at += tw + 8;
            }
            w = std::max(w, at - o.x);
            y = base + 14 * 0.33f + 5;
        }
        // Moved.
        {
            const float base = y + 5 + ascent(F.regular, 14);
            label(base, m.moved_label.c_str());
            float at = col0;
            text(F.regular, 14, at, base, PAPER, fixed(m.moved, 1));
            text(F.regular, 12, at, base, UNIT, m.moved_unit);
            y = base + 14 * 0.33f + 5;
        }
        // Hint: H controls · Esc menu.
        {
            const float base = y + 8 + 14;
            rich(dl, F, 11, o.x, base, GREY, "{H} controls \xC2\xB7 {Esc} menu");
            y = base + 6;
        }
        return ImVec2{w, y - o.y};
    });

    // The stats line (.stats): right 16 px, top 66 px, on a pale chip.
    if (fr.stats) {
        std::string s = std::format("{:.0f} fps \xC2\xB7 {} soil grains", fr.fps, fr.grains);
        if (!fr.sim.empty()) s += " \xC2\xB7 " + fr.sim;
        if (fr.muted) s += " \xC2\xB7 muted";
        block("##stats", {view.x - 16, 66}, {1, 0}, rgba(255, 255, 255, 0.55f), 6, {10, 4}, false, [&](ImDrawList* dl, ImVec2 o) {
            const float tw = spaced(dl, F.regular, 12, o, rgba(42, 47, 51), s.c_str());
            return ImVec2{tw, 16};
        });
    }

    // The controls help (.panel.help): bottom right; the machine's keys, then the shared ones.
    if (fr.help) {
        block("##help", {view.x - 18, view.y - 18}, {1, 1}, PANEL, 10, {16, 12}, true, [&](ImDrawList* dl, ImVec2 o) {
            float y = o.y;
            spaced(dl, F.bold, 11, {o.x, y}, GOLD, "CONTROLS", 0.32f);
            y += 15 + 8;
            // A grid of three columns: key, key, what they do (gap 6 px). Column widths from the widest keys.
            auto caps = [&](const HelpRow& r) {
                std::vector<std::string> k;
                if (!r.keys || r.keys[0] == '\x01') return k;
                for (const char* c = r.keys; *c; ++c) k.push_back(key_label(*c));
                return k;
            };
            float c0 = 0, c1 = 0;
            const auto mine = help_for(m.name);
            for (const auto rows : {mine, std::span<const HelpRow>(COMMON)}) {
                for (const auto& r : rows) {
                    const auto k = caps(r);
                    if (k.size() > 0) c0 = std::max(c0, kbd(nullptr, F, {}, k[0]));
                    if (k.size() > 1) c1 = std::max(c1, kbd(nullptr, F, {}, k[1]));
                    if (r.keys && r.keys[0] == '\x01') c0 = std::max(c0, F.regular->CalcTextSizeA(11, FLT_MAX, 0, "drag").x);
                }
            }
            float w = 0;
            auto grid = [&](std::span<const HelpRow> rows) {
                for (const auto& r : rows) {
                    if (!r.keys) {
                        // .sub: a heading across the grid (10 px gold, 0.12em, upper case).
                        std::string up(r.text);
                        std::transform(up.begin(), up.end(), up.begin(), [](unsigned char c) { return char(std::toupper(c)); });
                        y += 4;
                        spaced(dl, F.regular, 10, {o.x, y}, GOLD, up.c_str(), 0.12f);
                        y += 14 + 6;
                        continue;
                    }
                    const float base = y + 13;
                    if (r.keys[0] == '\x01') spaced(dl, F.regular, 11, {o.x, base - ascent(F.regular, 11)}, GOLD, "drag");
                    const auto k = caps(r);
                    if (k.size() > 0) kbd(dl, F, {o.x, y}, k[0]);
                    if (k.size() > 1) kbd(dl, F, {o.x + c0 + 6, y}, k[1]);
                    const float tx = o.x + c0 + 6 + c1 + 6;
                    w = std::max(w, tx - o.x + rich(dl, F, 12, tx, base, PAPER, r.text));
                    y += 18 + 6;
                }
            };
            grid(mine);
            y += 6;
            grid(COMMON);
            y += 2;
            // .foot
            const char* foot = "Esc menu \xC2\xB7 F1 engine diagnostics \xC2\xB7 F2 vsync";
            w = std::max(w, spaced(dl, F.regular, 11, {o.x, y}, GREY, foot));
            y += 15;
            return ImVec2{w, y - o.y};
        });
    }

    // The bar of machines along the top (topbar.ts): each machine's model on a tile, the driven one outlined.
    if (fr.fleet.size() > 1) {
        block("##fleet", {view.x / 2, 10}, {0.5f, 0}, PANEL, 10, {5, 5}, true, [&](ImDrawList* dl, ImVec2 o) {
            float x = o.x;
            const float h = 34;
            for (size_t i = 0; i < fr.fleet.size(); ++i) {
                const auto& p = fr.fleet[i];
                const float tw = spaced(nullptr, F.bold, 10, {}, 0, p.model.c_str(), 0.08f);
                const float w = p.picture ? 52.0f : std::max(52.0f, tw + 14);
                ImGui::SetCursorScreenPos({x, o.y});
                ImGui::PushID(int(i));
                const bool click = ImGui::InvisibleButton("##m", {w, h});
                const bool hover = ImGui::IsItemHovered();
                ImGui::PopID();
                if (click) picked = int(i);
                const bool on = i == fr.active;
                const ImVec2 a{x, o.y + (hover && !on ? 1.0f : 0.0f)}, b{x + w, a.y + h};
                dl->AddRectFilled(a, b, rgba(58, 64, 69, on || hover ? 1.0f : 0.78f), 7);
                if (on) dl->AddRect(a, b, GOLD, 7.0f, 0, 2.0f);
                else if (hover) dl->AddRect(a, b, rgba(232, 176, 74, 0.55f), 7);
                if (p.picture) {
                    // The picture's middle at the tile's shape (52 x 34 of 156 x 96: a little off each side).
                    const float du = (1 - (52.0f / 34.0f) / (156.0f / 96.0f)) / 2;
                    dl->AddImageRounded(ImTextureRef(ImTextureID(p.picture)), {a.x + 1, a.y + 1}, {b.x - 1, b.y - 1}, {du, p.v0}, {1 - du, p.v1},
                                        on || hover ? IM_COL32_WHITE : IM_COL32(255, 255, 255, 199), 7);
                    if (on) dl->AddRect(a, b, GOLD, 7.0f, 0, 2.0f);
                } else
                    spaced(dl, F.bold, 10, {x + (w - tw) / 2, a.y + (h - 13) / 2}, on ? GOLD : PAPER, p.model.c_str(), 0.08f);
                if (p.special) dl->AddCircleFilled({b.x - 6, a.y + 6}, 2.5f, GOLD);
                if (hover) {
                    // .tip: name · model under the bar.
                    const std::string tip = p.name + " \xC2\xB7 " + p.model;
                    ImGui::SetNextWindowPos({view.x / 2, 10 + h + 10 + 8}, ImGuiCond_Always, {0.5f, 0});
                    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {8, 4});
                    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 5);
                    ImGui::PushStyleColor(ImGuiCol_WindowBg, rgba(28, 32, 35, 0.92f));
                    ImGui::BeginTooltip();
                    const ImVec2 t = ImGui::GetCursorScreenPos();
                    const float ttw = spaced(ImGui::GetWindowDrawList(), F.bold, 10, t, GOLD, tip.c_str(), 0.2f);
                    ImGui::Dummy({ttw, 13});
                    ImGui::EndTooltip();
                    ImGui::PopStyleColor();
                    ImGui::PopStyleVar(2);
                }
                x += w + 4;
            }
            ImGui::SetCursorScreenPos(o);
            return ImVec2{x - 4 - o.x, h + 1};
        });
    }

    // The credits (.credit): bottom centre, white with a shadow.
    {
        static const char* credit =
            "Models (Sketchfab): excavator \xE2\x80\x9C" "Excavator 1\xE2\x80\x9D by \xE2\x9C\xAEUnforgettable Name\xE2\x9C\xAE, CC BY-NC 4.0 \xC2\xB7 "
            "wheel loader from \xE2\x80\x9C" "bulldozers\xE2\x80\x9D by wzah520, CC BY 4.0 \xC2\xB7 motor grader from \xE2\x80\x9C" "Caterpillar 140H Motor "
            "Grader\xE2\x80\x9D by Stanz, CC BY 4.0 \xC2\xB7 dump truck from \xE2\x80\x9CKraz 250 dump truck\xE2\x80\x9D, haul truck from \xE2\x80\x9C"
            "Magirus 290 dump truck\xE2\x80\x9D, truck crane from \xE2\x80\x9CKraz 250 KS-4562\xE2\x80\x9D and mobile crane from \xE2\x80\x9CKS-5363 "
            "mobile crane\xE2\x80\x9D, all by Randonavt, CC BY 4.0 \xC2\xB7 site car from \xE2\x80\x9C" "1989 Chevrolet Suburban\xE2\x80\x9D by "
            "Randomness, CC BY 4.0 (markings removed) \xC2\xB7 crew wagon from \xE2\x80\x9C" "1970 Truck\xE2\x80\x9D by Raphael Escamilla, CC BY 4.0 "
            "\xC2\xB7 walking excavator from \xE2\x80\x9CInterplanetary Excavator\xE2\x80\x9D by Nordban, CC BY-NC 4.0 \xC2\xB7 backhoe loader from "
            "\xE2\x80\x9CJCB Backhoe loader\xE2\x80\x9D by sarvesh12, CC BY 4.0 (markings removed) \xC2\xB7 "
            "recovery crane from \xE2\x80\x9CMilitary \"HDTT\" Goliath Transport\xE2\x80\x9D by Lwifff, CC BY 4.0 (repainted) \xC2\xB7 transporter "
            "from \xE2\x80\x9CSTL56_ Trailer\xE2\x80\x9D by ALI1388, CC BY 4.0 (painted) \xC2\xB7 trees and plants from \xE2\x80\x9CLow Poly "
            "Forest\xE2\x80\x9D by mikeW, CC BY 4.0 (recoloured) \xC2\xB7 rocks from \xE2\x80\x9C" "Free Pack - Rocks Stylized\xE2\x80\x9D by PolyOne "
            "Studio, CC BY 4.0 (recoloured) \xC2\xB7 sounds from CC0 field recordings on Freesound by Ryding, cpark12, C-V, kyles, "
            "eZZin, MillennialGhost and others (full list in sounds/CREDITS.txt)";
        const float tw = F.regular->CalcTextSizeA(11, FLT_MAX, 0, credit).x;
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        // Drawn under the panels (they cover it where they overlap, as in the browser's stacking).
        const ImVec2 p{std::round((view.x - tw) / 2), view.y - 6 - 15};
        dl->AddText(F.regular, 11, {p.x, p.y + 1}, rgba(0, 0, 0, 0.6f), credit);
        dl->AddText(F.regular, 11, p, rgba(255, 255, 255, 0.85f), credit);
    }
    return picked;
}

}  // namespace app::hud
