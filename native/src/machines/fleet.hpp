// The site's machines as main.ts puts them out: each machine's rig (built as the browser's rig loaders build
// it) at its spawn spot, on the ground as its class sets its body down, at rest. What the renderer draws:
// every shown mesh with its world matrix, an instanced mesh once per instance.
//
// At rest: the rigs as loaded (the joints where the models hold them), not the classes' first poses; the
// walker stands on its legs as built (no foot placement yet); the hook blocks hang under their sheaves with
// the classes' first rope lengths. The bodies' poses here are the spawn poses, before any physics step.
#pragma once

#include "machines/backhoe_rig.hpp"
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
#include "machines/walker_rig.hpp"
#include "machines/wheeled_rigs.hpp"

#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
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
    std::optional<ExcavatorRig> excavator90;  // the heavy excavator, and
    std::optional<TrencherRig> trencher;  // the native game's own (no such machine in the browser)

    std::vector<Placed> placed;
    std::vector<std::string> errors;  // the machines whose models did not load, and why
    uint32_t machines = 0;            // machines on the site (hooks, ropes and the trailer not counted)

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

/// Where the native game's own machines start: x, z, heading.
inline constexpr double DOZER72_SPOT[3] = {48, 16, std::numbers::pi * 0.25};
inline constexpr double EXCAVATOR90_SPOT[3] = {38, 27, std::numbers::pi * 0.75};
inline constexpr double TRENCHER_SPOT[3] = {40, -14, std::numbers::pi * 0.25};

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
/// own machines, whose models the browser does not have, from `own` (in the app they are all in one directory).
template <class Terrain>
std::unique_ptr<Fleet> build_fleet(const Terrain& t, const std::string& models, const std::string& own) {
    using namespace fleet_detail;
    constexpr double PI = std::numbers::pi;
    auto owned = std::make_unique<Fleet>();
    Fleet& f = *owned;
    auto place = [&](const std::string& name, Rig& rig, const Mat4& root) { f.placed.push_back({name, &rig, root}); };
    auto failed = [&](const std::string& name, const std::string& err) { f.errors.push_back(name + ": " + err); };
    auto h = [&](double x, double z) { return double(t.height_at(x, z)); };
    std::string err;

    // Excavator: RIDE_HEIGHT + 0.3 above the ground.
    if ((f.excavator = load_excavator_rig(models + "/excavator.glb", &err))) {
        const double x = 4, z = 6;
        place("excavator", f.excavator->rig, body(x, h(x, z) + 0.6 + 0.3, z, PI * 0.85));
    } else failed("excavator", err);
    // The wheeled machines: a wheel's radius and 0.15 above the ground (cranes 0.2).
    auto wheeled = [&](const char* name, Rig& rig, double radius, double x, double z, double yaw, double clear = 0.15) {
        place(name, rig, body(x, h(x, z) + radius + clear, z, yaw));
    };
    if ((f.loader = load_loader_rig(models + "/loader.glb", &err))) wheeled("loader", f.loader->rig, f.loader->wheels[0].radius, -7, 13, -PI * 0.25);
    else failed("loader", err);
    if ((f.grader = load_grader_rig(models + "/grader.glb", &err))) wheeled("grader", f.grader->rig, f.grader->wheels[0].radius, -16, 2, -PI * 0.5);
    else failed("grader", err);
    if ((f.truck = load_truck_rig(models + "/truck.glb", truck_dt25(), &err))) wheeled("truck", f.truck->rig, f.truck->wheels[0].radius, 12, -4, PI * 0.62);
    else failed("truck", err);
    if ((f.hauler = load_truck_rig(models + "/truck2.glb", truck_ht30(), &err)))
        wheeled("hauler", f.hauler->rig, f.hauler->wheels[0].radius, 19, -11, PI * 0.62);
    else failed("hauler", err);
    if ((f.car = load_car_rig(models + "/car.glb", car_sc4(), &err))) wheeled("car", f.car->rig, f.car->wheels[0].radius, -3, -1, -PI * 0.3);
    else failed("car", err);
    if ((f.wagon = load_car_rig(models + "/wagon.glb", car_cw(), &err))) wheeled("wagon", f.wagon->rig, f.wagon->wheels[0].radius, -16, -12, -PI * 0.75);
    else failed("wagon", err);

    // Cranes: the hook block under the boom's head, the rope HOIST.min + 0.6 long, its top on the rope.
    auto crane = [&](const char* name, std::optional<CraneRig>& c, const std::string& file, const CraneGeometry& g, double x, double z, double yaw) {
        if (!(c = load_crane_rig(models + file, g, &err))) return failed(name, err);
        const double y = h(x, z) + c->wheels[0].radius + 0.2;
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

    if ((f.backhoe = load_backhoe_rig(models + "/backhoe.glb", &err))) {
        const double x = 9, z = 17;
        place("backhoe", f.backhoe->rig, body(x, h(x, z) + BackhoeRig::OY + 0.15, z, PI * 0.4));
    } else failed("backhoe", err);

    // Crawlers: `ride` and 0.25 above the ground.
    auto dozer = [&](const char* name, std::optional<DozerRig>& d, const std::string& file, const DozerSpec& s, double x, double z, double yaw) {
        if (!(d = load_dozer_rig(models + file, s, &err))) return failed(name, err);
        place(name, d->rig, body(x, h(x, z) + s.ride + 0.25, z, yaw));
    };
    dozer("dozer BZ-24", f.dozer, "/dozer.glb", dozer_bz24(), 30, -1.5, PI * 0.25);
    dozer("dozer CZ-7", f.crawler, "/crawler.glb", dozer_cz7(), 33, -6, PI * 0.25);

    // Recovery crane: a crawler; its two hook blocks 1.2 m under their sheaves.
    if ((f.recovery = load_recovery_rig(models + "/recovery.glb", &err))) {
        const double x = -28, z = 20, yaw = -PI * 0.5, y = h(x, z) + RecoveryRig::RIDE + 0.25;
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
    if ((f.transporter = load_transporter_rig(models + "/transporter.glb", &err))) {
        const double x = -24.6, z = 57, yaw = 0.19, fx = std::sin(yaw), fz = std::cos(yaw);
        double top = -1e9;
        for (int d = -14; d <= 7; ++d) top = std::max(top, h(x + fx * d, z + fz * d));
        const Mat4 b = body(x, top + TransporterRig::AXLE_Y + 0.12, z, yaw);
        place("transporter", f.transporter->rig, b);
        place("transporter trailer", f.transporter->trailer, b);
    } else failed("transporter", err);

    // Walker: on its legs, STAND (2.75 m, times its scale) and 0.15 above the ground.
    if ((f.walker = load_walker_rig(models + "/walker.glb", &err))) {
        const double x = -4, z = -14;
        place("walker", f.walker->rig(), body(x, h(x, z) + 2.75 * WalkerRig::SCALE + 0.15, z, PI * 0.15));
    } else failed("walker", err);

    if ((f.trencher = load_trencher_rig(own + "/trencher.glb", &err)))
        place("trencher", f.trencher->rig, body(TRENCHER_SPOT[0], h(TRENCHER_SPOT[0], TRENCHER_SPOT[1]) + TrencherRig::RIDE + 0.25, TRENCHER_SPOT[1], TRENCHER_SPOT[2]));
    else failed("trencher", err);
    if ((f.excavator90 = load_excavator90_rig(own + "/excavator90.glb", &err)))  // as the excavator, RIDE_HEIGHT + 0.3 up
        place("excavator90", f.excavator90->rig, body(EXCAVATOR90_SPOT[0], h(EXCAVATOR90_SPOT[0], EXCAVATOR90_SPOT[1]) + 0.6 + 0.3, EXCAVATOR90_SPOT[1], EXCAVATOR90_SPOT[2]));
    else failed("excavator90", err);
    if ((f.dozer72 = load_dozer72_rig(own + "/dozer72.glb", &err)))
        place("dozer BZ-72", f.dozer72->rig, body(DOZER72_SPOT[0], h(DOZER72_SPOT[0], DOZER72_SPOT[1]) + f.dozer72->spec.ride + 0.25, DOZER72_SPOT[1], DOZER72_SPOT[2]));
    else failed("dozer BZ-72", err);

    for (const auto& p : f.placed)
        if (p.name.find("hook") == std::string::npos && p.name.find("trailer") == std::string::npos &&
            p.name.find("ropes") == std::string::npos)
            ++f.machines;
    return owned;
}

}  // namespace machines
