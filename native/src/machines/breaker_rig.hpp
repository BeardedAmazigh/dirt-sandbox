// The tracked rock breaker's rig (the native game's own machine: the browser has none): an excavator whose bucket's place is
// taken by a hydraulic breaker, so an ExcavatorRig that the one Excavator drives. Its model is made in
// art/HydraulicBreakerExcavator (HydraulicBreakerExcavator.py, export_game.py): one part a node, each in its own frame. The
// numbers below are that folder's HydraulicBreakerExcavator.json, metres above the ground under the slewing centre.
//
// Machine frame: as the excavator's, the track bottoms at y = -0.5.
#pragma once

#include "machines/excavator90_rig.hpp"

namespace machines {

namespace rock_breaker {
constexpr double SWING[2] = {1.1628, 0}, FOOT[2] = {1.6065, 0.8797}, STICK[2] = {4.2840, 4.9189}, TOOL[2] = {2.7005, 6.3954};  // y, z
constexpr double ROCKER[2] = {3.0677, 6.2424}, LINK_J[2] = {3.0524, 6.8926}, LINK_B[2] = {2.5781, 6.8238}, CHISEL[2] = {0.6961, 6.3954};
constexpr double POINT = -2.7005, STROKE = 0.0918, HOUSING_END = -2.0;  // the chisel's point and the housing's end, from the tool's pin
constexpr double TRACK_X = 1.3005, SHOE_W = 0.5967, WHEEL_Y = 0.4896, WHEEL_Z = 2.0808, WHEEL_R = 0.3595, OUTER_R = 0.4743;
constexpr double ROLLER_Y = 0.2639, ROLLER_R = 0.1492, ROLLER_Z0 = -1.5529, ROLLER_STEP = 0.4437, CARRIER_Y = 0.7841, CARRIER_R = 0.1415, CARRIER_Z = 0.7268;
constexpr int SHOES = 54, ROLLERS = 8, HOSE_PIECES = 14;
constexpr double HOSE_A[3] = {0.2563, -0.5732, 0.7401}, HOSE_B[3] = {0.1071, -0.6579, -0.4284}, HOSE_SLACK = 1.05 * 1.10 * 0.765;
}  // namespace rock_breaker

inline std::optional<ExcavatorRig> load_breaker_rig(const std::string& path, std::string* err = nullptr) {
    using namespace rock_breaker;
    using X = ExcavatorRig;
    auto parts = load_rig_parts(path, {"under", "house", "glass", "boom", "stick", "bucket", "chisel", "hose", "rocker", "link", "boomCyl", "boomRod", "stickCyl",
                                       "stickRod", "bucketCyl", "bucketRod", "trackShoe", "trackSprocket", "trackIdler", "trackRoller", "trackCarrier"}, err);
    if (!parts) return std::nullopt;
    constexpr double GROUND = -X::TRACK_BOTTOM_Y;  // the machine frame's origin above the ground
    X x;
    Rig& r = x.rig;
    const Material paint = paint_material(), glass = glass_material(0.65);
    // Each part is in its own frame; `y` is its origin's height above the ground, for the dirt on what is low.
    auto mesh = [&](int parent, const std::string& name, double y) {
        Geo g = raw_geo(parts->at(name));
        const bool gl = name == "glass";
        if (!gl) {
            RepaintOptions o;
            o.hue0 = 25;
            o.hue1 = 62;
            o.paint_v = 0.85;
            o.grey_scale = 0.95;
            o.ground_y = -y;
            o.dirt_height = 1.4;
            repaint(g, o);
        }
        g.compute_vertex_normals();
        return r.mesh(parent, std::move(g), gl ? glass : paint, !gl, true);
    };
    auto at = [](const double (&p)[2], const double (&from)[2], double side = 0) { return Vec3{side, p[0] - from[0], p[1] - from[1]}; };
    auto group = [&](int parent, const Vec3& p) {
        const int n = r.group(parent);
        r.at(n).position = p;
        return n;
    };
    x.under = group(0, Vec3{0, -GROUND, 0});
    mesh(x.under, "under", 0);
    x.house = group(0, Vec3{0, SWING[0] - GROUND, SWING[1]});
    mesh(x.house, "house", SWING[0]);
    mesh(x.house, "glass", SWING[0]);
    x.boom = group(x.house, at(FOOT, SWING));
    mesh(x.boom, "boom", FOOT[0]);
    x.stick = group(x.boom, at(STICK, FOOT));
    mesh(x.stick, "stick", STICK[0]);
    x.bucket = group(x.stick, at(TOOL, STICK));
    mesh(x.bucket, "bucket", TOOL[0]);
    x.rocker = group(x.stick, at(ROCKER, STICK));
    mesh(x.rocker, "rocker", ROCKER[0]);
    x.hlink = group(x.stick, at(LINK_B, STICK));
    mesh(x.hlink, "link", LINK_B[0]);

    X::Breaker b;
    b.stroke = STROKE;
    b.chisel_at = at(CHISEL, TOOL);
    b.chisel = group(x.bucket, b.chisel_at);
    mesh(b.chisel, "chisel", CHISEL[0]);
    X::Hoses o;
    o.slack = HOSE_SLACK;
    o.leave = at(TOOL, STICK);
    o.leave.normalize();
    o.leave.y += 0.35;
    o.arrive = Vec3{0, 0.25, -1};
    for (size_t s = 0; s < 2; ++s) {
        const double side = s ? -1 : 1;
        o.hoses[s].a = Vec3{side * HOSE_A[0], HOSE_A[1], HOSE_A[2]};
        o.hoses[s].b = Vec3{side * HOSE_B[0], HOSE_B[1], HOSE_B[2]};
        for (int k = 0; k < HOSE_PIECES; ++k) {
            const int n = group(x.stick, Vec3{0, 0, 0});
            mesh(n, "hose", STICK[0]);
            o.hoses[s].pieces.push_back(n);
        }
    }

    // The chisel's point works where the teeth would; there is no bucket (Excavator: a tool that holds no earth).
    x.tip_local = Vec3{0, POINT, 0};
    x.mouth_local = Vec3{0, -1.2, 0};
    x.opening_local = Vec3{0, -1, 0};
    x.bucket_width = 0.6;
    const Vec3 boom_vec = at(STICK, FOOT), stick_vec = at(TOOL, STICK);
    x.rest_boom = X::pitch_of(boom_vec);
    x.rest_stick = X::pitch_of(stick_vec) - X::pitch_of(boom_vec);
    x.rest_bucket = X::pitch_of(x.tip_local) - X::pitch_of(stick_vec);
    x.pS = stick_vec;
    x.rS = at(ROCKER, STICK);
    x.b0_local = at(LINK_B, TOOL);
    x.j_prev = at(LINK_J, STICK);
    const Vec3 on_rocker = at(LINK_J, ROCKER), on_link = at(LINK_J, LINK_B);
    x.r_rock = on_rocker.length();
    x.r_link = on_link.length();
    x.rock_ang0 = X::pitch_of(on_rocker);
    x.link_ang0 = X::pitch_of(on_link);

    // The cylinders: a barrel from its pin, a rod back from the other. Pins y, z as modelled.
    auto cylinder = [&](const char* barrel, const char* rod, double side, int on, const double (&from)[2], const double (&a)[2], int end, const double (&to)[2],
                        const double (&e)[2]) {
        X::Cyl c;
        c.parent = on;
        c.base = at(a, from, side);
        c.end_obj = end;
        c.end_local = at(e, to, side);
        c.len0 = 1;
        c.obj = group(on, c.base);
        mesh(c.obj, barrel, a[0]);
        c.rod = group(on, c.base);
        mesh(c.rod, rod, e[0]);
        x.cyls.push_back(c);
    };
    for (double s : {0.4743, -0.4743}) cylinder("boomCyl", "boomRod", s, x.house, SWING, {1.3005, 1.4917}, x.boom, FOOT, {3.6035, 2.0270});
    cylinder("stickCyl", "stickRod", 0, x.boom, FOOT, {4.2871, 2.3140}, x.stick, STICK, {5.0609, 4.9742});
    cylinder("bucketCyl", "bucketRod", 0, x.stick, STICK, {4.6902, 5.7160}, x.rocker, ROCKER, LINK_J);
    // ---- the undercarriage
    std::vector<std::array<double, 3>> round;
    auto wheel = [&](const char* name, double side, double y, double z, double radius) {
        X::Wheel w;
        w.obj = group(x.under, Vec3{side * TRACK_X, y, z});
        w.r = radius;
        w.left = side > 0;
        const int m = mesh(w.obj, name, y);
        if (side < 0) r.set_rotation_y(m, 3.141592653589793);  // its outer face outwards
        else round.push_back({z, y, radius});
        x.wheels.push_back(w);
    };
    for (double s : {1.0, -1.0}) {
        for (int k = 0; k < ROLLERS; ++k) {
            const double z = ROLLER_Z0 + k * ROLLER_STEP;
            wheel("trackRoller", s, ROLLER_Y, z, ROLLER_R);
            x.contacts.push_back(Vec3{s * TRACK_X, 0, z});
        }
        wheel("trackIdler", s, WHEEL_Y, WHEEL_Z, WHEEL_R);
        wheel("trackSprocket", s, WHEEL_Y, -WHEEL_Z, WHEEL_R);
        for (double z : {WHEEL_Z, -WHEEL_Z}) x.contacts.push_back(Vec3{s * TRACK_X, 0, z});
        for (double z : {CARRIER_Z, -CARRIER_Z}) wheel("trackCarrier", s, CARRIER_Y, z, CARRIER_R);
    }
    x.half_span = TRACK_X;
    x.shoe_width = SHOE_W;
    x.idler = {WHEEL_Y - GROUND, WHEEL_Z, OUTER_R};
    x.sprocket = {WHEEL_Y - GROUND, -WHEEL_Z, OUTER_R};
    x.loop = belt_round(round);
    x.loop.push_back(x.loop.front());
    x.cum.push_back(0);
    for (size_t k = 1; k < x.loop.size(); ++k) x.cum.push_back(x.cum.back() + std::hypot(x.loop[k].x - x.loop[k - 1].x, x.loop[k].y - x.loop[k - 1].y));
    x.loop_len = x.cum.back();
    x.n_shoes = SHOES;
    x.pitch = x.loop_len / SHOES;
    x.links = true;
    x.chain = mesh(x.under, "trackShoe", 0.1);
    r.meshes.back().instances.assign(size_t(SHOES) * 2, std::array<float, 16>{});
    x.breaker = std::move(b);
    x.hoses = std::move(o);
    x.tracks(0, 0);
    x.update();
    return x;
}

}  // namespace machines
