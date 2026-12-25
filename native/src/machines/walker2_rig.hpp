// The Walker Mk II's rig: the walker's own upper works (house, glass cab, arm, cylinders, bucket) on a wide chassis carried by
// four sprung track modules (the native game's own; the browser keeps the walker on its legs). The model is made in
// art/Walker_MkII (Walker_MkII.py, export_game.py): one part a node, each in its own frame. The numbers below are that
// folder's Walker_MkII.json, metres above the ground under the slewing centre.
//
// Machine frame: x to the driver's left, y up, z forward, its origin GROUND above the ground the machine rests on. The tracks
// all run the way the cab faces. Each module hangs from an arm on the chassis and pitches about a pin (the trunnion) at the
// arm's end; its spring and its damper stand between it and the chassis.
//
// For the physics: the modules' solids (track_modules.hpp), the bucket's mouth and opening, and points on the stick and
// bucket with balls filling the modules and the chassis: the arm is kept out of them (excavator.hpp keep_arm_clear).
#pragma once

#include "machines/excavator90_rig.hpp"

#include <array>
#include <cmath>
#include <map>
#include <utility>
#include <vector>

namespace machines {

namespace walker2 {
constexpr double GROUND = 2.15;                          // m, the frame's origin over the ground
constexpr double GAUGE = 2.60, BASE = 2.85;              // the modules' middles: to each side, and ahead and behind
constexpr double TRUNNION = 0.62;                        // height of the pin a module pitches about
constexpr double ARM_X = 1.81, ARM_Y = 1.15, ARM_Z = 1.35, ARM_R = 0.09;  // the arms' pins on the chassis
constexpr double WHEEL_Z = 1.75, WHEEL_Y = 0.80, WHEEL_R = 0.60, OUTER_R = 0.70;
constexpr double ROLLER_Z[5] = {-1.10, -0.55, 0, 0.55, 1.10}, ROLLER_Y = 0.37, ROLLER_R = 0.27;
constexpr double CARRIER_Z = 0.75, CARRIER_Y = 1.56, CARRIER_R = 0.20;
constexpr double SHOE_W = 1.24, TRAVEL = 0.22, PITCH = 12 * 3.141592653589793 / 180;
constexpr int SHOES = 46;
/// The eyes of the spring and the damper on a left module: on the chassis, on the module (x, y, z from the module's middle on
/// the ground). A right module is a left one turned half round.
constexpr double SPRING[2][3] = {{0.37, 1.38, 0.17}, {0.37, 0.86, 0.42}}, DAMPER[2][3] = {{0.37, 1.38, -0.17}, {0.37, 0.90, -0.90}};
inline double arm_length() { return std::hypot(BASE - ARM_Z, ARM_Y - TRUNNION); }
/// How far ahead of the machine's middle a module's trunnion is when it is pushed `h` up: its arm swings on an arc.
inline double reach(double h) {
    const double a = arm_length(), rise = std::clamp(h - (ARM_Y - TRUNNION), -a, a);
    return ARM_Z + std::sqrt(a * a - rise * rise);
}
}  // namespace walker2

struct WalkerRig {
    ExcavatorRig arm;  // rig, groups, cylinders and the bucket linkage
    struct Module {
        int side = 1, end = 1;  // +1 left, +1 front
        int node = -1;          // at the trunnion; the frame, the wheels and the belt are in it
        int arm = -1, spring = -1, damper = -1, rod = -1, belt = -1;
        std::vector<std::pair<int, double>> wheels;  // and their radii
    };
    std::array<Module, 4> modules;  // front left, front right, rear left, rear right
    /// Balls filling a solid of the machine's own, in the frame of its node `obj`.
    struct Hull {
        int obj = -1;
        Vec3 centre;
        double radius = 0;
        std::vector<std::pair<Vec3, double>> spheres;
    };
    /// Points sampled over the stick's or bucket's surface, in the frame of its group `obj`.
    struct Probe {
        int obj = -1;
        std::vector<Vec3> pts;
        Vec3 centre;
        double radius = 0;
    };
    std::vector<Hull> hulls;
    std::vector<Probe> arm_probes;
    Rig& rig() { return arm.rig; }

    /// A module `h` m up (+) or down from where it rests, its nose up by `pitch` rad, its belt run `phase` m forward.
    void pose(size_t k, double h, double pitch, double phase) {
        using namespace walker2;
        const Module& m = modules[k];
        Rig& r = arm.rig;
        const double s = m.side, e = m.end;
        const Vec3 at{s * GAUGE, TRUNNION - GROUND + h, e * reach(h)};
        r.at(m.node).position = at;
        r.set_rotation_x(m.node, -pitch);
        const Quat q = r.at(m.node).quaternion;
        const Vec3 pin{s * ARM_X, ARM_Y - GROUND, e * ARM_Z};
        // The arm, turned round for the rear ones, then along to its trunnion.
        Vec3 along{0, at.y - pin.y, e * (at.z - pin.z)};
        r.set_rotation(m.arm, -std::atan2(along.y, along.z) * e, e > 0 ? 0 : 3.141592653589793, 0);
        auto eye = [&](const double (&p)[2][3], int which) {
            Vec3 v{s * p[which][0], p[which][1], s * p[which][2]};
            if (which == 0) return Vec3{s * GAUGE + v.x, v.y - GROUND, e * BASE + v.z};
            v.y -= TRUNNION;
            return v.apply_quaternion(q).add(at);
        };
        const Vec3 st = eye(SPRING, 0), sb = eye(SPRING, 1), dt = eye(DAMPER, 0), db = eye(DAMPER, 1);
        Vec3 way = sb;
        way.sub(st);
        const double len = way.length(), rest = std::hypot(SPRING[0][1] - SPRING[1][1], SPRING[0][2] - SPRING[1][2]);
        r.at(m.spring).position = st;
        r.at(m.spring).quaternion.set_from_unit_vectors(Vec3{0, 0, -1}, way.normalize());
        r.at(m.spring).scale.set(1, 1, len / rest);
        way = dt;
        way.sub(db).normalize();
        r.at(m.damper).position = db;
        r.at(m.damper).quaternion.set_from_unit_vectors(Vec3{0, 0, 1}, way);
        r.at(m.rod).position = dt;
        r.at(m.rod).quaternion = r.at(m.damper).quaternion;
        // The belt round its wheels.
        for (const auto& [w, radius] : m.wheels) r.set_rotation_x(w, phase / radius);
        auto& inst = r.meshes[size_t(r.at(m.belt).mesh)].instances;
        for (int i = 0; i < SHOES; ++i) {
            Vec2 a, b, tan;
            arm.sample(i * arm.pitch + phase, a, tan);
            arm.sample((i + 1) * arm.pitch + phase, b, tan);
            Quat turn;
            turn.set_from_axis_angle(Vec3{1, 0, 0}, -js::atan2(b.y - a.y, b.x - a.x));
            Mat4 w;
            w.compose(Vec3{0, (a.y + b.y) / 2 - TRUNNION, (a.x + b.x) / 2}, turn, Vec3{1, 1, 1});
            for (size_t c = 0; c < 16; ++c) inst[size_t(i)][c] = float(w.e[c]);
        }
    }
};

namespace walker_detail {
/// cells: a mesh's vertices grouped into cubes of `size`, in the order each cube is first met.
inline std::vector<std::vector<Vec3>> cells(const Geo& g, double size) {
    std::vector<std::vector<Vec3>> out;
    std::map<std::array<long long, 3>, size_t> index;
    for (size_t i = 0; i + 3 <= g.position.size(); i += 3) {
        const Vec3 v{g.position[i], g.position[i + 1], g.position[i + 2]};
        const std::array<long long, 3> k{(long long)std::floor(v.x / size), (long long)std::floor(v.y / size), (long long)std::floor(v.z / size)};
        auto [it, fresh] = index.try_emplace(k, out.size());
        if (fresh) out.emplace_back();
        out[it->second].push_back(v);
    }
    return out;
}
inline void widen(Box3& b, const Vec3& p) {
    b.min.set(std::min(b.min.x, p.x), std::min(b.min.y, p.y), std::min(b.min.z, p.z));
    b.max.set(std::max(b.max.x, p.x), std::max(b.max.y, p.y), std::max(b.max.z, p.z));
}
inline WalkerRig::Probe probe_of(int obj, const Geo& g, double size) {
    WalkerRig::Probe p;
    p.obj = obj;
    Box3 box;
    for (const auto& vs : cells(g, size)) {
        Vec3 c{0, 0, 0};
        for (const auto& v : vs) c.add(v);
        c.divide_scalar(double(vs.size()));
        Vec3 b = vs[0];
        for (const auto& v : vs)
            if (v.distance_to(c) > b.distance_to(c)) b = v;
        p.pts.push_back(b);
        widen(box, b);
    }
    p.centre.add_vectors(box.min, box.max).multiply_scalar(0.5);
    for (const auto& q : p.pts) p.radius = std::max(p.radius, q.distance_to(p.centre));
    return p;
}
inline WalkerRig::Hull hull_of(int obj, std::vector<std::pair<Vec3, double>> spheres) {
    WalkerRig::Hull h;
    h.obj = obj;
    Box3 box;
    for (const auto& s : spheres) widen(box, s.first);
    h.centre.add_vectors(box.min, box.max).multiply_scalar(0.5);
    for (const auto& [c, r] : spheres) h.radius = std::max(h.radius, c.distance_to(h.centre) + r);
    h.spheres = std::move(spheres);
    return h;
}
}  // namespace walker_detail

inline std::optional<WalkerRig> load_walker_rig(const std::string& path, std::string* err = nullptr) {
    using namespace walker2;
    using X = ExcavatorRig;
    auto parts = load_rig_parts(path, {"base", "chassis", "house", "cab", "glass", "boom", "stick", "bucket", "rocker", "hlink", "cylBoomA", "cylBoomB", "cylStickA",
                                       "cylStickB", "cylBucketA", "cylBucketB", "trackFrame", "arm", "spring", "damper", "damperRod", "trackSprocket",
                                       "trackIdler", "trackRoller", "trackCarrier", "trackShoe"}, err);
    if (!parts) return std::nullopt;
    constexpr double PI = 3.141592653589793;
    // The upper works' pins as in the walker's first model file (its units are 0.3 m), in the machine frame.
    auto P = [](double y, double z, double x = -2.3) { return Vec3{-(x - 0.03) * 0.3, y * 0.3, -(z + 0.97) * 0.3}; };
    auto less = [](const Vec3& a, const Vec3& b) {
        Vec3 v = a;
        return v.sub(b);
    };
    Material paint = paint_material();
    paint.flat = false;
    const Material glass = glass_material(0.65);
    constexpr double JOINT_R = 0.825, JOINT_SHRINK = 0.0525;
    WalkerRig wk;
    X& x = wk.arm;
    Rig& r = x.rig;
    // `y`: the part's origin over the ground, for the dirt on what is low. `joint`: its end drawn in a little, so that matching
    // rings on two parts do not cross.
    auto baked = [&](const std::string& name, double y, bool joint = false) {
        Geo g = raw_geo(parts->at(name));
        if (name != "glass") {
            RepaintOptions o;
            o.hue0 = 25;
            o.hue1 = 65;
            o.paint_v = 0.6;
            o.grey_scale = 0.75;
            o.ground_y = -y;
            o.dirt_height = 1.6;
            repaint(g, o);
        }
        if (joint)
            for (size_t i = 0; i + 3 <= g.position.size(); i += 3) {
                const double d = js::hypot({g.position[i], g.position[i + 1], g.position[i + 2]});
                if (d >= JOINT_R) continue;
                const double t = std::min(1.0, (JOINT_R - d) / (JOINT_R * 0.4)), k = 1 - JOINT_SHRINK * t * t * (3 - 2 * t);
                for (size_t a = 0; a < 3; ++a) g.position[i + a] = float(g.position[i + a] * k);
            }
        creased_normals(g, 32 * PI / 180);
        return g;
    };
    auto mesh = [&](int parent, const std::string& name, double y, bool joint = false) {
        const bool gl = name == "glass";
        return r.mesh(parent, baked(name, y, joint), gl ? glass : paint, !gl, true);
    };
    auto group = [&](int parent, const Vec3& p) {
        const int n = r.group(parent);
        r.at(n).position = p;
        return n;
    };
    // ---- the upper works, as the walker always had them
    const Vec3 swing = P(3.0, -0.97, 0.03), foot = P(6.0, -0.8), stick = P(18.59, -22.67), pin = P(17.85, -38.7);
    const Vec3 R = P(18.33, -36.1), J0 = P(22.77, -35.34), B0 = P(20.63, -38.72);
    x.under = group(0, Vec3{0, -GROUND, 0});
    mesh(x.under, "base", 0);
    mesh(x.under, "chassis", 0);
    x.house = group(0, swing);
    mesh(x.house, "house", swing.y + GROUND, true);
    mesh(x.house, "cab", swing.y + GROUND);
    mesh(x.house, "glass", swing.y + GROUND);
    x.boom = group(x.house, less(foot, swing));
    mesh(x.boom, "boom", foot.y + GROUND, true);
    x.stick = group(x.boom, less(stick, foot));
    const int stick_mesh = mesh(x.stick, "stick", stick.y + GROUND, true);
    x.bucket = group(x.stick, less(pin, stick));
    const int bucket_mesh = mesh(x.bucket, "bucket", pin.y + GROUND, true);
    x.rocker = group(x.stick, less(R, stick));
    mesh(x.rocker, "rocker", R.y + GROUND, true);
    x.hlink = group(x.stick, less(B0, stick));
    mesh(x.hlink, "hlink", B0.y + GROUND, true);
    const Geo bg = r.meshes[size_t(r.at(bucket_mesh).mesh)].geo;
    {
        double far_d = -1;
        for (size_t i = 0; i + 3 <= bg.position.size(); i += 3) {
            const double d = std::hypot(bg.position[i + 1], bg.position[i + 2]);
            if (d > far_d) far_d = d, x.tip_local = Vec3{0, bg.position[i + 1], bg.position[i + 2]};
        }
    }
    auto cylinder = [&](const char* name, double side, int on, const Vec3& from, const double (&a)[2], int end, const Vec3& to, const double (&e)[2]) {
        const Vec3 base = P(a[0], a[1], side), tip = P(e[0], e[1], side);
        X::Cyl c;
        c.parent = on;
        c.base = less(base, from);
        c.end_obj = end;
        c.end_local = less(tip, to);
        c.len0 = base.distance_to(tip);
        c.obj = group(on, c.base);
        Geo g = baked(name, base.y + GROUND);
        g.apply_quaternion(Quat{}.set_from_axis_angle(Vec3{1, 0, 0}, PI));  // (its file has it along -z)
        r.mesh(c.obj, std::move(g), paint, true, true);
        x.cyls.push_back(c);
    };
    cylinder("cylBoomA", 0.59, x.house, swing, {4.13, -4.74}, x.boom, foot, {13.93, -10.03});
    cylinder("cylBoomB", -5.13, x.house, swing, {4.13, -4.74}, x.boom, foot, {13.93, -10.03});
    cylinder("cylStickA", -3.46, x.boom, foot, {17.9, -5.6}, x.stick, stick, {21.65, -17.2});
    cylinder("cylStickB", -1.05, x.boom, foot, {17.9, -5.6}, x.stick, stick, {21.65, -17.2});
    cylinder("cylBucketA", -3.47, x.stick, stick, {23.12, -24.12}, x.rocker, R, {22.77, -35.34});
    cylinder("cylBucketB", -1.11, x.stick, stick, {23.12, -24.12}, x.rocker, R, {22.77, -35.34});
    const Vec3 boom_vec = less(stick, foot), stick_vec = less(pin, stick);
    x.rest_boom = X::pitch_of(boom_vec);
    x.rest_stick = X::pitch_of(stick_vec) - X::pitch_of(boom_vec);
    x.rest_bucket = X::pitch_of(x.tip_local) - X::pitch_of(stick_vec);
    x.pS = stick_vec;
    x.rS = less(R, stick);
    x.b0_local = less(B0, pin);
    x.j_prev = less(J0, stick);
    x.r_rock = J0.distance_to(R);
    x.r_link = J0.distance_to(B0);
    x.rock_ang0 = X::pitch_of(less(J0, R));
    x.link_ang0 = X::pitch_of(less(J0, B0));
    {
        // The bucket's mouth and opening, as excavatorModel.ts (the shell, not its ears, is 7.8 file units wide).
        const Box3 bb = bounding_box(bg);
        x.mouth_local.add_vectors(bb.min, bb.max).multiply_scalar(0.5);
        x.mouth_local.x = 0;
        Vec3 chord = x.tip_local, mid = x.tip_local, d = x.mouth_local;
        chord.normalize();
        x.opening_local = Vec3{0, chord.z, -chord.y};
        mid.multiply_scalar(0.5);
        if (x.opening_local.dot(d.sub(mid)) > 0) x.opening_local.multiply_scalar(-1);
        x.mouth_local.lerp(mid, 0.4);
        x.bucket_width = 7.8 * 0.3;
    }
    // ---- the four modules, one the same as another
    std::vector<std::array<double, 3>> round{{WHEEL_Z, WHEEL_Y, WHEEL_R}, {-WHEEL_Z, WHEEL_Y, WHEEL_R}, {CARRIER_Z, CARRIER_Y, CARRIER_R}, {-CARRIER_Z, CARRIER_Y, CARRIER_R}};
    for (double z : ROLLER_Z) round.push_back({z, ROLLER_Y, ROLLER_R});
    x.loop = belt_round(round);
    x.loop.push_back(x.loop.front());
    x.cum.push_back(0);
    for (size_t k = 1; k < x.loop.size(); ++k) x.cum.push_back(x.cum.back() + std::hypot(x.loop[k].x - x.loop[k - 1].x, x.loop[k].y - x.loop[k - 1].y));
    x.loop_len = x.cum.back();
    x.n_shoes = SHOES;
    x.pitch = x.loop_len / SHOES;
    x.half_span = GAUGE;
    x.shoe_width = SHOE_W;
    for (size_t k = 0; k < 4; ++k) {
        WalkerRig::Module& m = wk.modules[k];
        m.side = k % 2 == 0 ? 1 : -1;
        m.end = k < 2 ? 1 : -1;
        m.node = group(0, Vec3{m.side * GAUGE, TRUNNION - GROUND, m.end * BASE});
        auto turned = [&](int n) {
            if (m.side < 0) r.set_rotation_y(n, PI);
        };
        turned(mesh(m.node, "trackFrame", TRUNNION));
        auto wheel = [&](const char* name, double y, double z, double radius) {
            const int n = group(m.node, Vec3{0, y - TRUNNION, z});
            turned(mesh(n, name, y));
            m.wheels.push_back({n, radius});
        };
        wheel("trackSprocket", WHEEL_Y, -WHEEL_Z, WHEEL_R);
        wheel("trackIdler", WHEEL_Y, WHEEL_Z, WHEEL_R);
        for (double z : ROLLER_Z) wheel("trackRoller", ROLLER_Y, z, ROLLER_R);
        for (double z : {CARRIER_Z, -CARRIER_Z}) wheel("trackCarrier", CARRIER_Y, z, CARRIER_R);
        m.belt = mesh(m.node, "trackShoe", 0.1);
        r.meshes.back().instances.assign(size_t(SHOES), std::array<float, 16>{});
        m.arm = group(0, Vec3{m.side * ARM_X, ARM_Y - GROUND, m.end * ARM_Z});
        mesh(m.arm, "arm", ARM_Y);
        for (auto [node, name] : {std::pair{&m.spring, "spring"}, {&m.damper, "damper"}, {&m.rod, "damperRod"}}) {
            *node = r.group(0);
            mesh(*node, name, 1.2);
        }
        std::vector<std::pair<Vec3, double>> balls;
        for (double bx : {-0.3, 0.3}) {
            for (int i = -5; i <= 5; ++i)
                for (double by : {-0.12, 0.35}) balls.push_back({Vec3{bx, by, i * 0.4}, 0.42});
            for (int i = -2; i <= 2; ++i) balls.push_back({Vec3{bx, 0.82, i * 0.4}, 0.42});
        }
        wk.hulls.push_back(walker_detail::hull_of(m.node, std::move(balls)));
        wk.pose(k, 0, 0, 0);
    }
    {
        std::vector<std::pair<Vec3, double>> balls;
        for (int i = -5; i <= 5; ++i)
            for (int j = -2; j <= 2; ++j)
                for (double by : {1.45, 2.2})
                    if (by < 2 || std::abs(i) < 4) balls.push_back({Vec3{j * 0.58, by, i * 0.62}, 0.45});
        wk.hulls.push_back(walker_detail::hull_of(x.under, std::move(balls)));
    }
    wk.arm_probes.push_back(walker_detail::probe_of(x.bucket, bg, 0.33));
    wk.arm_probes.push_back(walker_detail::probe_of(x.stick, r.meshes[size_t(r.at(stick_mesh).mesh)].geo, 0.45));
    x.update();
    return wk;
}

}  // namespace machines
