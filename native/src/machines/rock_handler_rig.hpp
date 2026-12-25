// The heavy rock handler's rig (the native game's own machine: the browser has none): an excavator whose bucket's place is
// taken by a mount for one of two grapples, so an ExcavatorRig that the one Excavator drives (grapple.hpp grips). Its model is
// made in art/HeavyRockHandler50T (HeavyRockHandler50T.py, export_game.py): one part a node, each in its own frame. The
// numbers below are that folder's HeavyRockHandler50T.json, metres above the ground under the slewing centre.
//
// Machine frame: as the excavator's, the track bottoms at y = -0.5.
#pragma once

#include "machines/excavator90_rig.hpp"

namespace machines {

namespace rock_handler {
constexpr double SWING[2] = {1.3072, 0}, FOOT[2] = {1.8060, 0.9890}, STICK[2] = {4.0076, 5.3320}, TOOL[2] = {3.0272, 7.3960};  // y, z
constexpr double ROCKER[2] = {3.3483, 7.0888}, LINK_J[2] = {3.4253, 7.8158}, LINK_B[2] = {2.8896, 7.8776}, COUPLING[2] = {2.5800, 7.3960};
constexpr double TRACK_X = 1.4620, SHOE_W = 0.6708, WHEEL_Y = 0.5504, WHEEL_Z = 2.6660, WHEEL_R = 0.4042, OUTER_R = 0.5332;
constexpr double ROLLER_Y = 0.2967, ROLLER_R = 0.1677, ROLLER_Z0 = -2.0640, ROLLER_STEP = 0.5160, CARRIER_Y = 0.8815, CARRIER_R = 0.1591, CARRIER_Z = 0.9890;
constexpr int SHOES = 60, ROLLERS = 9, HOSE_PIECES = 14;
constexpr double HOSE_A[3] = {0.2881, -0.2749, 0.9489}, HOSE_B[3] = {0.1290, -0.2752, -0.4816}, HOSE_SLACK = 1.05 * 1.10 * 0.86;
// A grapple, from the middle of its coupling: the rotator's centre, a jaw's hinge, its cylinder's two pins (jaw closed).
constexpr double ROTOR_Y = -0.1720, HINGE_Y = -0.7568, HINGE_Z = 0.3870, CYL_BASE[3] = {0.1892, -0.4644, -0.3956}, CYL_END[3] = {0.1892, -0.4300, 0.4730};
constexpr double ROCK_TIP[2] = {-2.4940, 0.0602}, SORT_TIP[2] = {-2.1543, 0.0602};
/// The solids of a housing (from the rotator's centre) and of the forward jaws (from the hinge): half width, outline (y, z).
struct Slab { double half_w; std::vector<std::array<double, 2>> yz; };
inline const std::vector<Slab> HOUSING = {
    {0.370, {{0.155, -0.404}, {0.155, 0.404}, {-0.172, -0.421}, {-0.172, 0.421}, {-0.705, -0.361}, {-0.705, 0.361}}}};
inline const std::vector<Slab> ROCK_JAW = {
    {0.542, {{-0.205, 0.173}, {-0.392, 0.418}, {-0.159, 0.769}, {-0.021, 0.657}, {0.086, 0.526}, {0.164, 0.383}, {0.197, 0.229}}},
    {0.542, {{-0.392, 0.418}, {-0.809, 0.544}, {-0.85, 0.911}, {-0.674, 0.924}, {-0.495, 0.902}, {-0.32, 0.849}, {-0.159, 0.769}}},
    {0.542, {{-1.227, 0.397}, {-1.414, 0.606}, {-1.303, 0.711}, {-1.169, 0.802}, {-1.016, 0.868}, {-0.85, 0.911}, {-0.809, 0.544}}},
    {0.542, {{-1.507, 0.094}, {-1.675, 0.198}, {-1.577, 0.394}, {-1.506, 0.5}, {-1.414, 0.606}, {-1.227, 0.397}}},
    {0.516, {{-1.694, 0.146}, {-1.488, 0.146}, {-1.737, -0.327}}}};
inline const std::vector<Slab> SORT_JAW = {
    {0.533, {{-0.163, 0.202}, {-0.395, 0.64}, {-0.225, 0.822}, {-0.118, 0.74}, {-0.058, 0.689}, {-0.001, 0.625}, {0.048, 0.555}, {0.09, 0.481}, {0.125, 0.402}, {0.151, 0.317}, {0.165, 0.227}}},
    {0.860, {{-0.29, 0.595}, {-0.679, 0.801}, {-0.659, 1.014}, {-0.536, 0.993}, {-0.419, 0.956}, {-0.315, 0.898}, {-0.151, 0.77}}},
    {0.860, {{-1.005, 0.708}, {-1.133, 0.864}, {-1.025, 0.936}, {-0.908, 0.985}, {-0.785, 1.012}, {-0.659, 1.014}, {-0.679, 0.801}}},
    {0.860, {{-1.231, 0.359}, {-1.408, 0.414}, {-1.363, 0.54}, {-1.301, 0.658}, {-1.225, 0.769}, {-1.133, 0.864}, {-1.005, 0.708}}},
    {0.860, {{-1.316, -0.185}, {-1.479, -0.176}, {-1.471, 0.043}, {-1.459, 0.161}, {-1.438, 0.285}, {-1.408, 0.414}, {-1.231, 0.359}}}};
}  // namespace rock_handler

inline std::optional<ExcavatorRig> load_rock_handler_rig(const std::string& path, std::string* err = nullptr) {
    using namespace rock_handler;
    using X = ExcavatorRig;
    auto parts = load_rig_parts(path, {"under", "house", "glass", "boom", "stick", "bucket", "hose", "rocker", "link", "boomCyl", "boomRod", "stickCyl",
                                       "stickRod", "bucketCyl", "bucketRod", "coupling", "rotator", "head", "rockJaw", "rockCyl", "rockRod", "sortJaw", "sortCyl", "sortRod",
                                       "trackShoe", "trackSprocket", "trackIdler", "trackRoller", "trackCarrier"}, err);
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
    auto solid = [](const Slab& a, double f) {
        std::vector<float> v;
        for (const auto& p : a.yz)
            for (double w : {-a.half_w, a.half_w}) v.insert(v.end(), {float(w), float(p[0]), float(f * p[1])});
        return v;
    };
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

    // The closed grapple's points where the teeth would be; there is no bucket (Excavator: a tool that holds no earth).
    x.tip_local = Vec3{0, COUPLING[0] + ROCK_TIP[0] - TOOL[0], 0};
    x.mouth_local = Vec3{0, -1.6, 0};
    x.opening_local = Vec3{0, -1, 0};
    x.bucket_width = 1.1;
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
    for (double s : {0.5332, -0.5332}) cylinder("boomCyl", "boomRod", s, x.house, SWING, {1.4620, 1.6770}, x.boom, FOOT, {3.6654, 2.3666});
    cylinder("stickCyl", "stickRod", 0, x.boom, FOOT, {4.3141, 2.7326}, x.stick, STICK, {4.7914, 5.0844});
    cylinder("bucketCyl", "bucketRod", 0, x.stick, STICK, {4.7158, 5.9564}, x.rocker, ROCKER, LINK_J);
    // ---- the two grapples, one of them shown: coupling, rotator, housing, two jaws each with its cylinder. The jaw towards the
    // cab is the forward one turned half round.
    X::Grapple g;
    for (int k = 0; k < 2; ++k) {
        const bool rock = k == 0;
        X::Grapple::Tool& t = g.tools[size_t(k)];
        t.root = group(x.bucket, at(COUPLING, TOOL));
        mesh(t.root, "coupling", COUPLING[0]);
        t.rotor = group(t.root, Vec3{0, ROTOR_Y, 0});
        mesh(t.rotor, "rotator", COUPLING[0] + ROTOR_Y);
        mesh(t.rotor, "head", COUPLING[0] + ROTOR_Y);
        const double(&tip)[2] = rock ? ROCK_TIP : SORT_TIP;
        t.tip = Vec3{0, tip[0] - HINGE_Y, tip[1] - HINGE_Z};
        t.open = (rock ? 55 : 58) * 3.141592653589793 / 180;
        t.half_w = rock ? 0.54 : 0.86;
        for (const Slab& a : HOUSING) t.housing.push_back(solid(a, 1));
        for (int side = 0; side < 2; ++side) {
            const double f = side ? -1 : 1;
            t.hinge[size_t(side)] = Vec3{0, HINGE_Y - ROTOR_Y, f * HINGE_Z};
            const int jaw = t.jaw[size_t(side)] = group(t.rotor, t.hinge[size_t(side)]);
            const int m = mesh(jaw, rock ? "rockJaw" : "sortJaw", COUPLING[0] + HINGE_Y);
            if (side) r.set_rotation_y(m, 3.141592653589793);
            for (const Slab& a : rock ? ROCK_JAW : SORT_JAW) t.solids[size_t(side)].push_back(solid(a, f));
            X::Cyl c;
            c.parent = t.rotor;
            c.base = Vec3{f * CYL_BASE[0], CYL_BASE[1] - ROTOR_Y, f * CYL_BASE[2]};
            c.end_obj = jaw;
            c.end_local = Vec3{f * CYL_END[0], CYL_END[1] - HINGE_Y, f * (CYL_END[2] - HINGE_Z)};
            c.len0 = 1;
            c.obj = group(t.rotor, c.base);
            mesh(c.obj, rock ? "rockCyl" : "sortCyl", COUPLING[0] + CYL_BASE[1]);
            c.rod = group(t.rotor, c.base);
            mesh(c.rod, rock ? "rockRod" : "sortRod", COUPLING[0] + CYL_END[1]);
            x.cyls.push_back(c);
        }
    }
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
    x.hoses = std::move(o);
    x.grapple = std::move(g);
    x.tracks(0, 0);
    x.update();
    return x;
}

}  // namespace machines
