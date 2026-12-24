// The heavy excavator's rig (the native game's own machine: the browser has none), as an ExcavatorRig, so that the one
// Excavator drives it. Its model is made in art/HeavyExcavator_90T (HeavyExcavator_90T.py, export_game.py): one part a
// node, each in its own frame. The numbers below are that folder's HeavyExcavator_90T.json, metres above the ground
// under the slewing centre.
//
// Machine frame: as the excavator's, the track bottoms at y = -0.5.
#pragma once

#include "machines/excavator_rig.hpp"

#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace machines {

/// A chain's pins' line: the tight outline of its wheels (each z, y, radius), as (z, y), backwards along the ground and
/// forwards over the top.
inline std::vector<Vec2> belt_round(const std::vector<std::array<double, 3>>& wheels) {
    std::vector<Vec2> pts;
    for (const auto& [z, y, r] : wheels)
        for (int k = 0; k < 180; ++k) {
            const double a = k * 3.141592653589793 / 90;
            pts.push_back(Vec2{z + r * js::cos(a), y + r * js::sin(a)});
        }
    std::sort(pts.begin(), pts.end(), [](const Vec2& a, const Vec2& b) { return a.x != b.x ? a.x < b.x : a.y < b.y; });
    auto half = [&](std::vector<Vec2>& h) {
        const size_t from = h.size();
        for (const Vec2& p : pts) {
            while (h.size() > from + 1) {
                const Vec2 &a = h[h.size() - 2], &b = h.back();
                if ((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) < -1e-12) break;  // keeps right turns: clockwise
                h.pop_back();
            }
            h.push_back(p);
        }
        h.pop_back();
    };
    std::vector<Vec2> out;
    half(out);
    std::reverse(pts.begin(), pts.end());
    half(out);
    return out;
}

namespace excavator90 {
constexpr double SWING[2] = {1.52, 0}, FOOT[2] = {2.10, 1.15}, STICK[2] = {3.62, 7.30}, BUCKET[2] = {1.72, 9.42};  // y, z
constexpr double ROCKER[2] = {2.20, 9.22}, LINK_J[2] = {2.18, 10.07}, LINK_B[2] = {1.56, 9.98};
constexpr double TIP[2] = {-1.665, -1.70}, MOUTH[2] = {-1.0139, -0.2052}, OPENING[2] = {0.6636, -0.7481};  // from the bucket's pin
constexpr double TRACK_X = 1.70, SHOE_W = 0.78, WHEEL_Y = 0.64, WHEEL_Z = 2.72, WHEEL_R = 0.47, OUTER_R = 0.62;
constexpr double ROLLER_Y = 0.345, ROLLER_R = 0.195, ROLLER_Z0 = -2.03, ROLLER_STEP = 0.58, CARRIER_Y = 1.025, CARRIER_R = 0.185, CARRIER_Z = 0.95;
constexpr int SHOES = 54, ROLLERS = 8;

/// The bucket's shell from its lip round the heel to the front of its top plate (y, z from its pin): what the grains meet.
constexpr double SHELL[][2] = {{-1.64, -1.36}, {-1.64, -0.752}, {-1.64, -0.40}, {-1.642, -0.083}, {-1.638, 0.20}, {-1.625, 0.445}, {-1.595, 0.65}, {-1.535, 0.808},
                               {-1.45, 0.93}, {-1.336, 1.026}, {-1.20, 1.09}, {-1.043, 1.119}, {-0.88, 1.11}, {-0.724, 1.061}, {-0.58, 0.97}, {-0.456, 0.835}, {-0.36, 0.66},
                               {-0.309, 0.434}, {-0.29, 0.20}, {-0.299, 0.005}, {-0.32, -0.18}};

inline std::vector<Vec2> belt() {
    std::vector<std::array<double, 3>> w;
    for (double s : {1.0, -1.0}) {
        w.push_back({s * WHEEL_Z, WHEEL_Y, WHEEL_R});
        w.push_back({s * CARRIER_Z, CARRIER_Y, CARRIER_R});
    }
    for (int k = 0; k < ROLLERS; ++k) w.push_back({ROLLER_Z0 + k * ROLLER_STEP, ROLLER_Y, ROLLER_R});
    return belt_round(w);
}
}  // namespace excavator90

inline std::optional<ExcavatorRig> load_excavator90_rig(const std::string& path, std::string* err = nullptr) {
    using namespace excavator90;
    using X = ExcavatorRig;
    auto parts = load_rig_parts(path, {"under", "house", "glass", "boom", "stick", "bucket", "rocker", "link", "boomCyl", "boomRod", "stickCyl", "stickRod",
                                       "bucketCyl", "bucketRod", "trackShoe", "trackSprocket", "trackIdler", "trackRoller", "trackCarrier"}, err);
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
            o.dirt_height = 1.6;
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
    x.bucket = group(x.stick, at(BUCKET, STICK));
    mesh(x.bucket, "bucket", BUCKET[0]);
    x.rocker = group(x.stick, at(ROCKER, STICK));
    mesh(x.rocker, "rocker", ROCKER[0]);
    x.hlink = group(x.stick, at(LINK_B, STICK));
    mesh(x.hlink, "link", LINK_B[0]);

    x.tip_local = Vec3{0, TIP[0], TIP[1]};
    x.mouth_local = Vec3{0, MOUTH[0], MOUTH[1]};
    x.opening_local = Vec3{0, OPENING[0], OPENING[1]};
    x.bucket_width = 1.9;
    for (size_t k = 0; k + 1 < std::size(SHELL); ++k) {
        const double *a = SHELL[k], *b = SHELL[k + 1], w = x.bucket_width / 2;
        for (const auto& v : {std::array{-w, a[0], a[1]}, {w, a[0], a[1]}, {w, b[0], b[1]}, {-w, a[0], a[1]}, {w, b[0], b[1]}, {-w, b[0], b[1]}})
            x.bucket_shell.insert(x.bucket_shell.end(), v.begin(), v.end());
    }
    const Vec3 boom_vec = at(STICK, FOOT), stick_vec = at(BUCKET, STICK);
    x.rest_boom = X::pitch_of(boom_vec);
    x.rest_stick = X::pitch_of(stick_vec) - X::pitch_of(boom_vec);
    x.rest_bucket = X::pitch_of(x.tip_local) - X::pitch_of(stick_vec);
    x.pS = stick_vec;
    x.rS = at(ROCKER, STICK);
    x.b0_local = at(LINK_B, BUCKET);
    x.j_prev = at(LINK_J, STICK);
    const Vec3 on_rocker = at(LINK_J, ROCKER), on_link = at(LINK_J, LINK_B);
    x.r_rock = on_rocker.length();
    x.r_link = on_link.length();
    x.rock_ang0 = X::pitch_of(on_rocker);
    x.link_ang0 = X::pitch_of(on_link);

    // The cylinders: a barrel from its pin, a rod back from the other. Pins y, z as modelled.
    auto cylinder = [&](const char* barrel, const char* rod, double side, int on, const double (&from)[2], const double (&a)[2], int end, const double (&to)[2],
                        const double (&b)[2]) {
        X::Cyl c;
        c.parent = on;
        c.base = at(a, from, side);
        c.end_obj = end;
        c.end_local = at(b, to, side);
        c.len0 = 1;
        c.obj = group(on, c.base);
        mesh(c.obj, barrel, a[0]);
        c.rod = group(on, c.base);
        mesh(c.rod, rod, b[0]);
        x.cyls.push_back(c);
    };
    for (double s : {0.62, -0.62}) cylinder("boomCyl", "boomRod", s, x.house, SWING, {1.7000, 1.9500}, x.boom, FOOT, {4.0540, 3.4405});
    cylinder("stickCyl", "stickRod", 0, x.boom, FOOT, {4.7693, 4.0945}, x.stick, STICK, {4.6439, 7.2808});
    cylinder("bucketCyl", "bucketRod", 0, x.stick, STICK, {4.2458, 8.2960}, x.rocker, ROCKER, LINK_J);
    // ---- the undercarriage
    auto wheel = [&](const char* name, double side, double y, double z, double radius) {
        X::Wheel w;
        w.obj = group(x.under, Vec3{side * TRACK_X, y, z});
        w.r = radius;
        w.left = side > 0;
        const int m = mesh(w.obj, name, y);
        if (side < 0) r.set_rotation_y(m, 3.141592653589793);  // its outer face outwards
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
    x.loop = belt();
    x.loop.push_back(x.loop.front());
    x.cum.push_back(0);
    for (size_t k = 1; k < x.loop.size(); ++k) x.cum.push_back(x.cum.back() + std::hypot(x.loop[k].x - x.loop[k - 1].x, x.loop[k].y - x.loop[k - 1].y));
    x.loop_len = x.cum.back();
    x.n_shoes = SHOES;
    x.pitch = x.loop_len / SHOES;
    x.links = true;
    x.chain = mesh(x.under, "trackShoe", 0.1);
    r.meshes.back().instances.assign(size_t(SHOES) * 2, std::array<float, 16>{});
    x.tracks(0, 0);
    x.update();
    return x;
}

}  // namespace machines
