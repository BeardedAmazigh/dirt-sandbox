// The site's machines as main.ts puts them out: each machine's rig (built as the browser's rig loaders build
// it) at its spawn spot, on the ground as its class sets its body down, at rest. What the renderer draws:
// every shown mesh with its world matrix, an instanced mesh once per instance.
//
// At rest: the rigs as loaded (the joints where the models hold them), not the classes' first poses; the
// walker stands on its four modules with their springs at rest; the hook blocks hang under their sheaves with
// the classes' first rope lengths. The bodies' poses here are the spawn poses, before any physics step.
#pragma once

#include "machines/backhoe_rig.hpp"
#include "machines/breaker_rig.hpp"
#include "machines/rock_handler_rig.hpp"
#include "machines/crane_rig.hpp"
#include "machines/dozer_rig.hpp"
#include "machines/dozer72_rig.hpp"
#include "machines/excavator_rig.hpp"
#include "machines/excavator90_rig.hpp"
#include "machines/grader_rig.hpp"
#include "machines/loader_rig.hpp"
#include "machines/recovery_rig.hpp"
#include "machines/transporter_rig.hpp"
#include "machines/trencher_rig.hpp"
#include "machines/walker2_rig.hpp"
#include "machines/wheeled_rigs.hpp"
#include "terrain/mapgen.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace machines {

/// One mesh to draw: its geometry and material (owned by the fleet's rigs) and where it is.
struct FleetDraw {
    const Mesh* mesh = nullptr;
    Mat4 world;
    int placed = -1;  // which of Fleet::placed it belongs to (the shadow distance is measured from its root)
};

struct Fleet {
    Fleet() = default;
    Fleet(const Fleet&) = delete;  // Placed points into the rigs held here
    Fleet& operator=(const Fleet&) = delete;
    struct Placed {
        std::string name;
        Rig* rig = nullptr;
        Mat4 root;
    };
    // The rigs (owned here; Placed points into them).
    std::optional<ExcavatorRig> excavator;
    std::optional<LoaderRig> loader;
    std::optional<GraderRig> grader;
    std::optional<TruckRig> truck, hauler;
    std::optional<CraneRig> crane, crane2;
    std::optional<CarRig> car, wagon;
    std::optional<BackhoeRig> backhoe;
    std::optional<DozerRig> dozer, crawler;
    std::optional<RecoveryRig> recovery;
    std::optional<TransporterRig> transporter;
    std::optional<WalkerRig> walker;
    std::optional<DozerRig> dozer72;          // the heavy bulldozer,
    std::optional<ExcavatorRig> excavator90;  // the heavy excavator,
    std::optional<ExcavatorRig> breaker;      // the rock breaker,
    std::optional<ExcavatorRig> rock_handler;  // the rock handler, and
    std::optional<TrencherRig> trencher;  // the native game's own (no such machine in the browser)

    std::vector<Placed> placed;
    std::vector<std::string> errors;  // the machines whose models did not load, and why
    uint32_t machines = 0;            // machines on the site (hooks, ropes and the trailer not counted)
    /// Further machines of the same types (several players in one, docs/NATIVE_MULTIPLAYER.md): each a fleet of one.
    std::vector<std::unique_ptr<Fleet>> more;
    /// Takes `f` in: its placements follow the ones here. Returns where they begin.
    size_t adopt(std::unique_ptr<Fleet> f) {
        const size_t at = placed.size();
        placed.insert(placed.end(), f->placed.begin(), f->placed.end());
        machines += f->machines;
        more.push_back(std::move(f));
        return at;
    }

    /// Every mesh of every placed rig, in traversal order; world matrices updated. A hidden mesh keeps its place in the
    /// list, shrunk to nothing: the renderer makes its slots from the first list, and a part shown or hidden later (a
    /// mobile crane's outriggers) must not shift or lose anyone's.
    std::vector<FleetDraw> draws() {
        std::vector<FleetDraw> out;
        for (size_t pi = 0; pi < placed.size(); ++pi) {
            auto& p = placed[pi];
            p.rig->update_world(&p.root);
            for (int mi : p.rig->traverse_meshes()) {
                const Mesh& m = p.rig->meshes[size_t(mi)];
                Mat4 none;
                none.e.fill(0);
                none.e[15] = 1;
                const Mat4& w = p.rig->shown(m.node) ? p.rig->nodes[size_t(m.node)].world : none;
                if (m.instances.empty()) {
                    out.push_back({&m, w, int(pi)});
                    continue;
                }
                for (const auto& f : m.instances) {
                    Mat4 im;
                    for (int k = 0; k < 16; ++k) im.e[size_t(k)] = double(f[size_t(k)]);
                    FleetDraw d{&m, {}, int(pi)};
                    d.world.multiply_matrices(w, im);
                    out.push_back(d);
                }
            }
        }
        return out;
    }
};

/// Where the native game's own machines start on the browser's map: x, z, heading.
inline constexpr double DOZER72_SPOT[3] = {48, 16, std::numbers::pi * 0.25};
inline constexpr double EXCAVATOR90_SPOT[3] = {38, 27, std::numbers::pi * 0.75};
inline constexpr double BREAKER_SPOT[3] = {52, 4, std::numbers::pi * 0.75};
inline constexpr double ROCK_HANDLER_SPOT[3] = {62, 16, std::numbers::pi * 0.75};
inline constexpr double TRENCHER_SPOT[3] = {40, -14, std::numbers::pi * 0.25};

/// Where a machine starts: x, z, heading.
struct Spot { double x, z, yaw; };
/// The game's machines in the order they stand before the hangar's doors (door 1 first) and are switched through, with how
/// far each reaches behind its origin (m).
struct Parked { std::string_view name; double behind; };
inline constexpr Parked HANGAR_LINE[mapgen::HangarSite::SPOTS] = {
    {"excavator", 2.7},  {"loader", 4.0},    {"backhoe", 4.1},     {"grader", 3.2}, {"truck", 2.8}, {"hauler", 3.0},
    {"crane TC-16", 3.7}, {"crane MC-60", 1.4}, {"recovery", 3.6}, {"transporter", 13.8}, {"car", 1.4}, {"wagon", 1.2},
    {"walker", 5.0},     {"trencher", 2.9},  {"excavator90", 4.4}, {"dozer BZ-72", 5.2}, {"breaker", 3.4}, {"rock handler", 3.9}};
/// What the player calls them (hud::info_of's names; a room's list needs them for types that are not in the world), and their models.
struct TypeName { const char *name, *model; };
inline constexpr TypeName TYPE_NAMES[mapgen::HangarSite::SPOTS] = {
    {"EXCAVATOR", "EX-22"},     {"WHEEL LOADER", "WL-19"},     {"BACKHOE LOADER", "BL-8"},   {"MOTOR GRADER", "MG-14"},
    {"DUMP TRUCK", "DT-25"},    {"HAUL TRUCK", "HT-30"},       {"TRUCK CRANE", "TC-16"},     {"MOBILE CRANE", "MC-60"},
    {"RECOVERY CRANE", "RC-30"}, {"TRANSPORTER", "TL-60"},     {"SITE CAR", "SC-4"},         {"CREW WAGON", "CW-70"},
    {"WALKER MK II", "FOUR-TRACK"}, {"CHAIN TRENCHER", "CT-19"}, {"HEAVY EXCAVATOR", "EX-90"}, {"HEAVY BULLDOZER", "BZ-72"},
    {"ROCK BREAKER", "RB-36"},  {"ROCK HANDLER", "RH-50"}};
/// How many of each type a game has, in that order: one of each, unless a room's host chose otherwise
/// (docs/NATIVE_MULTIPLAYER.md). None of a type leaves it out.
using Counts = std::array<uint8_t, mapgen::HangarSite::SPOTS>;
inline constexpr int MOST_OF_TYPE = 7, MOST_IN_ALL = 24;
inline Counts one_of_each() {
    Counts c;
    c.fill(1);
    return c;
}
inline int in_all(const Counts& c) {
    int n = 0;
    for (const uint8_t k : c) n += k;
    return n;
}
/// A room can be made with these.
inline bool fits(const Counts& c) {
    for (const uint8_t k : c) if (k > MOST_OF_TYPE) return false;
    const int n = in_all(c);
    return n >= 1 && n <= MOST_IN_ALL;
}
/// A type's place in that order, or -1.
inline int type_of(std::string_view name) {
    for (int i = 0; i < mapgen::HangarSite::SPOTS; ++i)
        if (HANGAR_LINE[i].name == name) return i;
    return -1;
}
/// On the game's map every machine starts before its own door of the hangar, facing out, all with their backs in one line;
/// on the browser's (the parity tests, --browser-map) where the browser has it.
inline Spot spot(std::string_view name, const Spot& browser) {
    using H = mapgen::HangarSite;
    if (!mapgen::highland()) return browser;
    for (int i = 0; i < H::SPOTS; ++i)
        if (HANGAR_LINE[i].name == name) return {H::x(i), H::DOORS + 6.5 + HANGAR_LINE[i].behind, 0};
    return browser;
}
/// The browser's two older bulldozers are not in the game: they stay on its map for the parity tests and benchmarks.
inline bool in_game(std::string_view name) { return !mapgen::highland() || (name != "dozer BZ-24" && name != "dozer CZ-7"); }

namespace fleet_detail {
inline Mat4 body(double x, double y, double z, double yaw) {
    Quat q;
    q.set_from_axis_angle(Vec3{0, 1, 0}, yaw);
    Mat4 m;
    m.compose(Vec3{x, y, z}, q, Vec3{1, 1, 1});
    return m;
}
/// A point in a body's frame to the world (no rotation of the point's own: the hook blocks start level).
inline Vec3 to_world(Vec3 local, double x, double y, double z, double yaw) {
    Quat q;
    q.set_from_axis_angle(Vec3{0, 1, 0}, yaw);
    local.apply_quaternion(q);
    return local.add(Vec3{x, y, z});
}
inline Mat4 at(const Vec3& p) {
    Mat4 m;
    m.compose(p, Quat{}, Vec3{1, 1, 1});
    return m;
}
}  // namespace fleet_detail

/// The fleet of main.ts at its spawn spots on `t` (anything with height_at(x, z)), models from `models`; the native game's
/// own machines, whose models the browser does not have, from `own` (in the app they are all in one directory). `only`: that
/// machine alone; else those `counts` has any of, one each (Driven::add_copy makes the others).
template <class Terrain>
std::unique_ptr<Fleet> build_fleet(const Terrain& t, const std::string& models, const std::string& own, const std::string& only = "",
                                   const Counts& counts = one_of_each()) {
    using namespace fleet_detail;
    constexpr double PI = std::numbers::pi;
    auto owned = std::make_unique<Fleet>();
    Fleet& f = *owned;
    auto place = [&](const std::string& name, Rig& rig, const Mat4& root) { f.placed.push_back({name, &rig, root}); };
    auto failed = [&](const std::string& name, const std::string& err) { f.errors.push_back(name + ": " + err); };
    auto h = [&](double x, double z) { return double(t.height_at(x, z)); };
    auto want = [&](std::string_view name) {
        if (!only.empty()) return only == name;
        const int k = type_of(name);
        return k < 0 || counts[size_t(k)] > 0;
    };
    std::string err;

    // Excavator: RIDE_HEIGHT + 0.3 above the ground.
    if (!want("excavator")) {
    } else if ((f.excavator = load_excavator_rig(models + "/excavator.glb", &err))) {
        const auto [x, z, yaw] = spot("excavator", {4, 6, PI * 0.85});
        place("excavator", f.excavator->rig, body(x, h(x, z) + 0.6 + 0.3, z, yaw));
    } else failed("excavator", err);
    // The wheeled machines: a wheel's radius and 0.15 above the ground (cranes 0.2).
    auto wheeled = [&](const char* name, Rig& rig, double radius, double bx, double bz, double byaw, double clear = 0.15) {
        const auto [x, z, yaw] = spot(name, {bx, bz, byaw});
        place(name, rig, body(x, h(x, z) + radius + clear, z, yaw));
    };
    if (!want("loader")) {
    } else if ((f.loader = load_loader_rig(models + "/loader.glb", &err))) wheeled("loader", f.loader->rig, f.loader->wheels[0].radius, -7, 13, -PI * 0.25);
    else failed("loader", err);
    if (!want("grader")) {
    } else if ((f.grader = load_grader_rig(models + "/grader.glb", &err))) wheeled("grader", f.grader->rig, f.grader->wheels[0].radius, -16, 2, -PI * 0.5);
    else failed("grader", err);
    if (!want("truck")) {
    } else if ((f.truck = load_truck_rig(models + "/truck.glb", truck_dt25(), &err))) wheeled("truck", f.truck->rig, f.truck->wheels[0].radius, 12, -4, PI * 0.62);
    else failed("truck", err);
    if (!want("hauler")) {
    } else if ((f.hauler = load_truck_rig(models + "/truck2.glb", truck_ht30(), &err)))
        wheeled("hauler", f.hauler->rig, f.hauler->wheels[0].radius, 19, -11, PI * 0.62);
    else failed("hauler", err);
    if (!want("car")) {
    } else if ((f.car = load_car_rig(models + "/car.glb", car_sc4(), &err))) wheeled("car", f.car->rig, f.car->wheels[0].radius, -3, -1, -PI * 0.3);
    else failed("car", err);
    if (!want("wagon")) {
    } else if ((f.wagon = load_car_rig(models + "/wagon.glb", car_cw(), &err))) wheeled("wagon", f.wagon->rig, f.wagon->wheels[0].radius, -16, -12, -PI * 0.75);
    else failed("wagon", err);

    // Cranes: the hook block under the boom's head, the rope HOIST.min + 0.6 long, its top on the rope.
    auto crane = [&](const char* name, std::optional<CraneRig>& c, const std::string& file, const CraneGeometry& g, double bx, double bz, double byaw) {
        if (!want(name)) return;
        if (!(c = load_crane_rig(models + file, g, &err))) return failed(name, err);
        if (mapgen::highland() && &c == &f.crane2) c->bigger_wheels(1.5, 1.2, 0.12);  // the game's MC-60 drives on rough ground
        const auto [x, z, yaw] = spot(name, {bx, bz, byaw});
        const double y = h(x, z) + c->wheels[0].radius - c->wheels[0].centre.y + 0.2;
        place(name, c->rig, body(x, y, z, yaw));
        Vec3 tip = c->tip;  // tipLocal at slew 0, luff 0: the head on the boom's pin, on the slew axis
        tip.add(c->boom_pivot).add(c->slew_axis);
        Vec3 w = to_world(tip, x, y, z, yaw);
        w.y = w.y - (1.3 + 0.6) - c->hook_top;
        place(std::string(name) + " hook", c->hook, at(w));
        place(std::string(name) + " ropes", c->ropes, Mat4{});
    };
    crane("crane TC-16", f.crane, "/crane.glb", crane_tc16(), 24, 8, PI * 0.5);
    crane("crane MC-60", f.crane2, "/crane2.glb", crane_mc25(), -8, 24, PI * 0.5);

    if (!want("backhoe")) {
    } else if ((f.backhoe = load_backhoe_rig(models + "/backhoe.glb", &err))) {
        const auto [x, z, yaw] = spot("backhoe", {9, 17, PI * 0.4});
        place("backhoe", f.backhoe->rig, body(x, h(x, z) + BackhoeRig::OY + 0.15, z, yaw));
    } else failed("backhoe", err);

    // Crawlers: `ride` and 0.25 above the ground.
    auto dozer = [&](const char* name, std::optional<DozerRig>& d, const std::string& file, const DozerSpec& s, double x, double z, double yaw) {
        if (!in_game(name) || !want(name)) return;
        if (!(d = load_dozer_rig(models + file, s, &err))) return failed(name, err);
        place(name, d->rig, body(x, h(x, z) + s.ride + 0.25, z, yaw));
    };
    dozer("dozer BZ-24", f.dozer, "/dozer.glb", dozer_bz24(), 30, -1.5, PI * 0.25);
    dozer("dozer CZ-7", f.crawler, "/crawler.glb", dozer_cz7(), 33, -6, PI * 0.25);

    // Recovery crane: a crawler; its two hook blocks 1.2 m under their sheaves.
    if (!want("recovery")) {
    } else if ((f.recovery = load_recovery_rig(models + "/recovery.glb", &err))) {
        const auto [x, z, yaw] = spot("recovery", {-28, 20, -PI * 0.5});
        const double y = h(x, z) + RecoveryRig::RIDE + 0.25;
        place("recovery", f.recovery->rig, body(x, y, z, yaw));
        for (size_t i = 0; i < f.recovery->hooks.size() && i < f.recovery->sheaves.size(); ++i) {
            Vec3 s = f.recovery->sheaves[i];  // onBoom at slew 0, luff 0
            s.add(f.recovery->boom_foot).add(f.recovery->slew_axis);
            Vec3 w = to_world(s, x, y, z, yaw);
            w.y = w.y - 1.2;
            place(i == 0 ? "recovery hook L" : "recovery hook R", f.recovery->hooks[i], at(w));
        }
        place("recovery ropes", f.recovery->ropes, Mat4{});
    } else failed("recovery", err);

    // Transporter: on the highest ground along its length, the trailer (a body of its own) where the tractor is.
    if (!want("transporter")) {
    } else if ((f.transporter = load_transporter_rig(models + "/transporter.glb", &err))) {
        const auto [x, z, yaw] = spot("transporter", {-24.6, 57, 0.19});
        const double fx = std::sin(yaw), fz = std::cos(yaw);
        double top = -1e9;
        for (int d = -14; d <= 7; ++d) top = std::max(top, h(x + fx * d, z + fz * d));
        const Mat4 b = body(x, top + TransporterRig::AXLE_Y + 0.12, z, yaw);
        place("transporter", f.transporter->rig, b);
        place("transporter trailer", f.transporter->trailer, b);
    } else failed("transporter", err);

    // Walker Mk II: its tracks 0.1 above the ground.
    if (!want("walker")) {
    } else if ((f.walker = load_walker_rig(own + "/walker2.glb", &err))) {
        const auto [x, z, yaw] = spot("walker", {-4, -14, PI * 0.15});
        place("walker", f.walker->rig(), body(x, h(x, z) + walker2::GROUND + 0.1, z, yaw));
    } else failed("walker", err);

    if (!want("trencher")) {
    } else if ((f.trencher = load_trencher_rig(own + "/trencher.glb", &err))) {
        const auto [x, z, yaw] = spot("trencher", {TRENCHER_SPOT[0], TRENCHER_SPOT[1], TRENCHER_SPOT[2]});
        place("trencher", f.trencher->rig, body(x, h(x, z) + TrencherRig::RIDE + 0.25, z, yaw));
    } else failed("trencher", err);
    if (!want("excavator90")) {
    } else if ((f.excavator90 = load_excavator90_rig(own + "/excavator90.glb", &err))) {  // as the excavator, RIDE_HEIGHT + 0.3 up
        const auto [x, z, yaw] = spot("excavator90", {EXCAVATOR90_SPOT[0], EXCAVATOR90_SPOT[1], EXCAVATOR90_SPOT[2]});
        place("excavator90", f.excavator90->rig, body(x, h(x, z) + 0.6 + 0.3, z, yaw));
    } else failed("excavator90", err);
    if (!want("breaker")) {
    } else if ((f.breaker = load_breaker_rig(own + "/breaker.glb", &err))) {
        const auto [x, z, yaw] = spot("breaker", {BREAKER_SPOT[0], BREAKER_SPOT[1], BREAKER_SPOT[2]});
        place("breaker", f.breaker->rig, body(x, h(x, z) + 0.6 + 0.3, z, yaw));
    } else failed("breaker", err);
    if (!want("rock handler")) {
    } else if ((f.rock_handler = load_rock_handler_rig(own + "/rockhandler.glb", &err))) {
        const auto [x, z, yaw] = spot("rock handler", {ROCK_HANDLER_SPOT[0], ROCK_HANDLER_SPOT[1], ROCK_HANDLER_SPOT[2]});
        place("rock handler", f.rock_handler->rig, body(x, h(x, z) + 0.6 + 0.3, z, yaw));
    } else failed("rock handler", err);
    if (!want("dozer BZ-72")) {
    } else if ((f.dozer72 = load_dozer72_rig(own + "/dozer72.glb", &err))) {
        const auto [x, z, yaw] = spot("dozer BZ-72", {DOZER72_SPOT[0], DOZER72_SPOT[1], DOZER72_SPOT[2]});
        place("dozer BZ-72", f.dozer72->rig, body(x, h(x, z) + f.dozer72->spec.ride + 0.25, z, yaw));
    } else failed("dozer BZ-72", err);

    for (const auto& p : f.placed)
        if (p.name.find("hook") == std::string::npos && p.name.find("trailer") == std::string::npos &&
            p.name.find("ropes") == std::string::npos)
            ++f.machines;
    return owned;
}

}  // namespace machines
