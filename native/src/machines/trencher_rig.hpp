// The chain trencher's rig (the native game's own machine: the browser has none). Its model is made in
// art/trencher (build_trencher.py, export_game.py): one part a node, each in its own frame. The digging boom and the
// crumber's arm both swing on the chain's drive shaft; the chain's links and the track shoes run round their loops as
// instances; the cylinders aim at their eyes.
//
// Machine frame: +Z towards the digging end, +X to the left, Y up; origin `RIDE` above the ground, between the tracks.
#pragma once

#include "machines/wheeled_rigs.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace machines {

/// A belt round two wheels in the side plane (kit.py Loop): arc length runs up over the top towards the back wheel.
struct WheelLoop {
    struct Wheel { double z, y, r; };
    Wheel front, back;
    double up = 0, dn = 0, run = 0, a_back = 0, length = 0;

    WheelLoop(Wheel f, Wheel b) : front(f), back(b) {
        constexpr double TAU = 6.283185307179586;
        const double d = std::hypot(b.z - f.z, b.y - f.y), base = std::atan2(b.y - f.y, b.z - f.z), g = std::acos((f.r - b.r) / d);
        up = base - g;
        dn = base + g;
        if (std::sin(up) < std::sin(dn)) std::swap(up, dn);
        run = std::sqrt(d * d - (f.r - b.r) * (f.r - b.r));
        a_back = std::fmod(std::fmod(dn - up, TAU) + TAU, TAU);
        length = 2 * run + b.r * a_back + f.r * (TAU - a_back);
    }
    std::array<double, 2> at(double s) const {  // z, y
        s = std::fmod(std::fmod(s, length) + length, length);
        auto on = [](const Wheel& w, double a) { return std::array<double, 2>{w.z + w.r * std::cos(a), w.y + w.r * std::sin(a)}; };
        auto mix = [](std::array<double, 2> p, std::array<double, 2> q, double t) {
            return std::array<double, 2>{p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t};
        };
        if (s < run) return mix(on(front, up), on(back, up), s / run);
        s -= run;
        if (s < back.r * a_back) return on(back, up + s / back.r);
        s -= back.r * a_back;
        if (s < run) return mix(on(back, dn), on(front, dn), s / run);
        return on(front, dn + (s - run) / front.r);
    }
    /// Link i of n, `shift` metres on, in the plane x: its matrix (its middle, turned along its pins).
    std::array<float, 16> link(int i, int n, double shift, double x) const {
        const double p = length / n;
        const auto a = at(i * p + shift), b = at((i + 1) * p + shift);
        Quat q;
        q.set_from_axis_angle(Vec3{1, 0, 0}, std::numbers::pi - std::atan2(b[1] - a[1], b[0] - a[0]));
        Mat4 m;
        m.compose(Vec3{x, (a[1] + b[1]) / 2, (a[0] + b[0]) / 2}, q, Vec3{1, 1, 1});
        std::array<float, 16> out;
        for (size_t e = 0; e < 16; ++e) out[e] = float(m.e[e]);
        return out;
    }
};

struct TrencherPose {
    double boom = 0, crumb = 0, slide = 0, shoe = 0, augers = 0;  // rad down, rad down, m out, rad, rad down
};

struct TrencherRig {
    // As modelled (build_trencher.py): x, y above the ground, z.
    static constexpr double RIDE = 0.45, TRACK_X = 1.07, SHOE_W = 0.56;
    static constexpr double HEAD[2] = {1.22, 1.95}, NOSE[2] = {0.81, 4.80};  // y, z: the chain's drive shaft and its nose wheel
    static constexpr double HEAD_R = 0.36, NOSE_R = 0.50, TOOTH = 0.19;      // the pins' line round each, and how far the teeth stand out
    static constexpr double AUGER_ARM[2] = {0.72, 1.80}, AUGER[2] = {0.36, 2.92}, AUGER_X = 0.655;
    static constexpr double SLIDE[2] = {1.955, 3.60}, SHOE[2] = {1.40, 5.78}, SHOE_TIP[2] = {0.03, 5.50};
    static constexpr double WHEEL_Y = 0.425, WHEEL_Z = 1.68, WHEEL_R = 0.345;
    static constexpr double BOOM_MAX = 50 * std::numbers::pi / 180, BOOM_UP = -8 * std::numbers::pi / 180, SLIDE_MAX = 0.45;
    static constexpr int LINKS = 56, SHOES = 46;

    Rig rig;
    int boom = -1, crumb = -1, slide = -1, shoe = -1, augers = -1, auger[2] = {-1, -1}, sprocket = -1, nose = -1;
    int link_wide = -1, link_plain = -1, link_inner = -1, shoes = -1, track_wheel[2][2] = {{-1, -1}, {-1, -1}};
    struct Cylinder { int barrel, rod, eye_b; Vec3 a; };
    std::vector<Cylinder> cylinders;
    // In the boom's frame, and in the machine's.
    WheelLoop chain{{NOSE[1] - HEAD[1], NOSE[0] - HEAD[0], NOSE_R}, {0, 0, HEAD_R}};
    WheelLoop track{{WHEEL_Z, WHEEL_Y - RIDE, WHEEL_R}, {-WHEEL_Z, WHEEL_Y - RIDE, WHEEL_R}};

    void pose(const TrencherPose& p) {
        rig.set_rotation_x(boom, p.boom);
        rig.set_rotation_x(crumb, p.crumb);
        // Out along the sleeve, which leans down a little at its end.
        rig.at(slide).position = Vec3{0, SLIDE[0] - HEAD[0] - 0.11 * p.slide, SLIDE[1] - HEAD[1] + 0.994 * p.slide};
        rig.set_rotation_x(shoe, p.shoe);
        rig.set_rotation_x(augers, p.augers);
        rig.update_world();
        for (const auto& c : cylinders) {
            const Vec3 b{rig.at(c.eye_b).world.e[12], rig.at(c.eye_b).world.e[13], rig.at(c.eye_b).world.e[14]};
            Vec3 d = b;
            d.sub(c.a).normalize();
            Quat q;
            q.set_from_unit_vectors(Vec3{0, 0, 1}, d);
            rig.at(c.barrel).quaternion = q;
            rig.at(c.rod).position = b;
            rig.at(c.rod).quaternion = q;
        }
    }
    /// The chain `travel` metres on (its lower run comes home to the drive shaft, bringing the spoil), the augers turned.
    void run_chain(double travel, double auger_turn) {
        auto& wide = rig.meshes[size_t(rig.at(link_wide).mesh)].instances;
        auto& plain = rig.meshes[size_t(rig.at(link_plain).mesh)].instances;
        auto& inner = rig.meshes[size_t(rig.at(link_inner).mesh)].instances;
        for (int i = 0; i < LINKS; ++i) {
            const auto m = chain.link(i, LINKS, -travel, 0);
            if (i % 2) plain[size_t(i / 2)] = m;
            else (i % 4 ? inner : wide)[size_t(i / 4)] = m;
        }
        rig.set_rotation_x(sprocket, std::fmod(travel / HEAD_R, 2 * std::numbers::pi));
        rig.set_rotation_x(nose, std::fmod(travel / NOSE_R, 2 * std::numbers::pi));
        for (int a : auger) rig.set_rotation_x(a, std::fmod(auger_turn, 2 * std::numbers::pi));
    }
    /// The track shoes and wheels, for how far each side has gone (left, right; m).
    void tracks(const double* travel) {
        auto& inst = rig.meshes[size_t(rig.at(shoes).mesh)].instances;
        for (int s = 0; s < 2; ++s) {
            for (int i = 0; i < SHOES; ++i) inst[size_t(s * SHOES + i)] = track.link(i, SHOES, -travel[s], s == 0 ? TRACK_X : -TRACK_X);
            for (int w : track_wheel[s]) rig.set_rotation_x(w, std::fmod(travel[s] / WHEEL_R, 2 * std::numbers::pi));
        }
    }
};

inline std::optional<TrencherRig> load_trencher_rig(const std::string& path, std::string* err = nullptr) {
    using X = TrencherRig;
    auto parts = load_rig_parts(path, {"body", "glass", "digBoom", "chainSprocket", "chainNose", "linkWide", "linkPlain", "linkInner",
                                       "augerArm", "augerL", "augerR", "crumbBoom", "crumbSlide", "crumbShoe", "liftCyl", "liftRod",
                                       "crumbCyl", "crumbRod", "trackShoe", "trackSprocket", "trackIdler"}, err);
    if (!parts) return std::nullopt;
    X t;
    Rig& r = t.rig;
    const Material paint = paint_material(), glass = glass_material(0.65);
    // Each part is in its own frame; `y` is its origin's height above the ground, for the dirt on what is low.
    auto mesh = [&](int parent, const std::string& name, double y) {
        Geo g = raw_geo(parts->at(name));
        const bool gl = name == "glass";
        if (!gl) {
            RepaintOptions o;
            o.hue0 = 25;
            o.hue1 = 62;
            o.paint_v = 0.80;
            o.grey_scale = 0.95;
            o.ground_y = -y;
            o.dirt_height = 0.9;
            repaint(g, o);
        }
        g.compute_vertex_normals();
        return r.mesh(parent, std::move(g), gl ? glass : paint, !gl, true);
    };
    auto group = [&](int parent, const Vec3& at) {
        const int n = r.group(parent);
        r.at(n).position = at;
        return n;
    };
    const std::array<float, 16> none{};
    for (const char* n : {"body", "glass"}) r.at(mesh(0, n, 0)).position = Vec3{0, -X::RIDE, 0};
    for (int s = 0; s < 2; ++s)
        for (int w = 0; w < 2; ++w) {
            t.track_wheel[s][w] = mesh(0, w == 0 ? "trackIdler" : "trackSprocket", X::WHEEL_Y);
            r.at(t.track_wheel[s][w]).position = Vec3{s == 0 ? X::TRACK_X : -X::TRACK_X, X::WHEEL_Y - X::RIDE, w == 0 ? X::WHEEL_Z : -X::WHEEL_Z};
        }
    t.shoes = mesh(0, "trackShoe", 0.2);
    r.meshes.back().instances.assign(size_t(X::SHOES) * 2, none);

    t.boom = group(0, Vec3{0, X::HEAD[0] - X::RIDE, X::HEAD[1]});
    mesh(t.boom, "digBoom", X::HEAD[0]);
    t.sprocket = mesh(t.boom, "chainSprocket", X::HEAD[0]);
    t.nose = mesh(t.boom, "chainNose", X::NOSE[0]);
    r.at(t.nose).position = Vec3{0, X::NOSE[0] - X::HEAD[0], X::NOSE[1] - X::HEAD[1]};
    t.link_wide = mesh(t.boom, "linkWide", 0.5);
    r.meshes.back().instances.assign(size_t(X::LINKS / 4), none);
    t.link_inner = mesh(t.boom, "linkInner", 0.5);
    r.meshes.back().instances.assign(size_t(X::LINKS / 4), none);
    t.link_plain = mesh(t.boom, "linkPlain", 0.5);
    r.meshes.back().instances.assign(size_t(X::LINKS / 2), none);

    t.augers = group(0, Vec3{0, X::AUGER_ARM[0] - X::RIDE, X::AUGER_ARM[1]});
    mesh(t.augers, "augerArm", X::AUGER_ARM[0]);
    for (int s = 0; s < 2; ++s) {
        t.auger[s] = mesh(t.augers, s == 0 ? "augerL" : "augerR", X::AUGER[0]);
        r.at(t.auger[s]).position = Vec3{s == 0 ? X::AUGER_X : -X::AUGER_X, X::AUGER[0] - X::AUGER_ARM[0], X::AUGER[1] - X::AUGER_ARM[1]};
    }

    t.crumb = group(0, Vec3{0, X::HEAD[0] - X::RIDE, X::HEAD[1]});
    mesh(t.crumb, "crumbBoom", X::HEAD[0]);
    t.slide = group(t.crumb, Vec3{0, X::SLIDE[0] - X::HEAD[0], X::SLIDE[1] - X::HEAD[1]});
    mesh(t.slide, "crumbSlide", X::SLIDE[0]);
    t.shoe = group(t.slide, Vec3{0, X::SHOE[0] - X::SLIDE[0], X::SHOE[1] - X::SLIDE[1]});
    mesh(t.shoe, "crumbShoe", X::SHOE[0]);

    // The lift cylinders (chassis to boom) and the crumber's: barrel eye and rod eye, y and z as modelled.
    auto cylinder = [&](const char* barrel, const char* rod, double x, const double (&a)[2], int on, const double (&b)[2]) {
        for (double s : {1.0, -1.0}) {
            X::Cylinder c;
            c.a = Vec3{x * s, a[0] - X::RIDE, a[1]};
            c.barrel = mesh(0, barrel, a[0]);
            r.at(c.barrel).position = c.a;
            c.rod = mesh(0, rod, b[0]);
            c.eye_b = group(on, Vec3{x * s, b[0] - X::HEAD[0], b[1] - X::HEAD[1]});
            t.cylinders.push_back(c);
        }
    };
    cylinder("liftCyl", "liftRod", 0.46, {0.62, 1.35}, t.boom, {1.02, 3.05});
    cylinder("crumbCyl", "crumbRod", 0.28, {2.50, 1.73}, t.crumb, {2.12, 3.30});
    t.pose({X::BOOM_UP, X::BOOM_UP, 0, 0, 0});
    t.run_chain(0, 0);
    const double zero[2] = {0, 0};
    t.tracks(zero);
    return t;
}

}  // namespace machines
