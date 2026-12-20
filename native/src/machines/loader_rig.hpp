// The wheel loader's rig (src/loaderModel.ts), ported step for step: the parts in the machine frame, the
// articulated front frame, the Z-bar linkage (lift arm, bellcrank, tilt link, bucket) and the cylinders that
// stretch between their pins, solved in pose() as the browser solves them.
//
// Machine frame: +Z forward, +X to the left, Y up; origin on the articulation hinge at axle height.
#pragma once

#include "machines/wheeled_rigs.hpp"
#include "terrain/js_math.hpp"

namespace machines {

struct LoaderRig {
    Rig rig;
    int rear = -1, front = -1, arm = -1, bucket = -1, bell = -1;
    struct Link {
        int obj = -1;
        double len0 = 0;
        Vec3 base, end_local;
    };
    Link link, tilt;
    std::vector<Link> lifts;
    std::vector<WheelNode> wheels;
    Vec3 arm_pivot, bucket_pin, bell_pivot, tip_local;
    Vec3 bp, bl0, cp, cb0, ct0, tilt_base;
    double link_len = 0, rb = 0, bell_angle = 0;

    static constexpr double S = 0.01, HINGE_X = 34, AXLE_Y = 89;
    static Vec3 M(double x, double y, double z = 0) { return {z * S, (y - AXLE_Y) * S, -(x - HINGE_X) * S}; }

    static Vec3 rot(const Vec3& p, const Vec3& about, double a) {
        const double y = p.y - about.y, z = p.z - about.z, c = js::cos(a), s = js::sin(a);
        return {p.x, about.y + y * c - z * s, about.z + y * s + z * c};
    }
    void point(int o, const Vec3& from, const Vec3& to, double len0) {
        Node& n = rig.at(o);
        n.position = from;
        Vec3 d = to;
        d.sub(from);
        const double len = d.length();
        n.quaternion.set_from_unit_vectors(Vec3{0, 0, 1}, d.divide_scalar(len));
        n.scale.set(1, 1, len / len0);
    }
    void pose(double articulation, double arm_angle, double bucket_angle) {
        rig.set_rotation_y(front, articulation);
        rig.set_rotation_x(arm, -arm_angle);
        rig.set_rotation_x(bucket, -bucket_angle);
        const Vec3 bl = rot(bl0, bp, -bucket_angle);
        const double dy = bl.y - cp.y, dz = bl.z - cp.z, d = three::jmax(1e-6, js::hypot({dy, dz}));
        const double a = (rb * rb - link_len * link_len + d * d) / (2 * d);
        const double h = std::sqrt(three::jmax(0, rb * rb - a * a));
        const double my = cp.y + (dy * a) / d, mz = cp.z + (dz * a) / d;
        double best = bell_angle, best_err = INFINITY;
        for (double sg : {1.0, -1.0}) {
            const double y = my + (sg * h * -dz) / d, z = mz + (sg * h * dy) / d;
            const double ang = js::atan2(z - cp.z, y - cp.y) - js::atan2(cb0.z - cp.z, cb0.y - cp.y);
            const double wrapped = js::atan2(js::sin(ang), js::cos(ang));
            const double err = std::fabs(wrapped - bell_angle);
            if (err < best_err) {
                best_err = err;
                best = wrapped;
            }
        }
        bell_angle = best;
        rig.set_rotation_x(bell, bell_angle);
        const Vec3 cb = rot(cb0, cp, bell_angle), ct = rot(ct0, cp, bell_angle);
        point(link.obj, cb, bl, link.len0);
        auto to_front = [&](const Vec3& p) {
            Vec3 v = rot(p, Vec3{}, -arm_angle);
            return v.add(arm_pivot);
        };
        point(tilt.obj, tilt_base, to_front(ct), tilt.len0);
        for (const auto& l : lifts) point(l.obj, l.base, to_front(l.end_local), l.len0);
    }
};

inline std::optional<LoaderRig> load_loader_rig(const std::string& path, std::string* err = nullptr) {
    using L = LoaderRig;
    // Pins (source x, y, cm) on the machine's centre plane.
    constexpr double ARM[2] = {-42.5, 222.5}, BUCKET[2] = {-298, 54.5}, BUCKET_LINK[2] = {-300, 98}, BELL_PIVOT[2] = {-236, 162},
                     BELL_TOP[2] = {-218.4, 220.5}, BELL_BOTTOM[2] = {-219.5, 98.5}, TILT_BASE[2] = {-85.5, 218.6},
                     LIFT_BASE[2] = {-35, 168.5}, LIFT_END[2] = {-186, 135};
    constexpr double LIFT_Z = 57, FRONT_X = -128.6, REAR_X = 212.5, RADIUS = 89, WZ = 118, WIDTH = 78;
    const Mat4 G = Mat4{}
                       .make_translation(0, -L::AXLE_Y * L::S, 0)
                       .multiply(Mat4{}.make_rotation_y(3.141592653589793 / 2))
                       .multiply(Mat4{}.make_scale(L::S, L::S, L::S))
                       .multiply(Mat4{}.make_translation(-L::HINGE_X, 0, 0));
    auto parts = load_rig_parts(path, {"rear", "front", "arm", "bucket", "bellcrank", "link", "tiltCyl", "liftCylL", "liftCylR", "wheelFL",
                                       "wheelFR", "wheelRL", "wheelRR"},
                                err);
    if (!parts) return std::nullopt;
    const Material paint = paint_material(), glass = glass_material(0.6);
    auto geo = [&](const std::string& name, const Vec3& origin) {
        Geo g = raw_geo(parts->at(name));
        g.apply_matrix4(G);
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return g;
    };
    LoaderRig l;
    Rig& r = l.rig;
    auto mesh = [&](int parent, const std::string& name, const Vec3& origin = {}) {
        const bool is_glass = name == "glass";
        return r.mesh(parent, geo(name, origin), is_glass ? glass : paint, !is_glass, true);
    };
    l.rear = r.group(0);
    l.front = r.group(0);
    mesh(l.rear, "rear");
    if (parts->has("glass")) mesh(l.rear, "glass");
    mesh(l.front, "front");

    l.arm_pivot = L::M(ARM[0], ARM[1]);
    l.bucket_pin = L::M(BUCKET[0], BUCKET[1]);
    l.bell_pivot = L::M(BELL_PIVOT[0], BELL_PIVOT[1]);
    l.arm = r.group(l.front);
    r.at(l.arm).position = l.arm_pivot;
    mesh(l.arm, "arm", l.arm_pivot);
    l.bucket = r.group(l.arm);
    {
        Vec3 p = l.bucket_pin;
        r.at(l.bucket).position = p.sub(l.arm_pivot);
    }
    mesh(l.bucket, "bucket", l.bucket_pin);
    l.bell = r.group(l.arm);
    {
        Vec3 p = l.bell_pivot;
        r.at(l.bell).position = p.sub(l.arm_pivot);
    }
    mesh(l.bell, "bellcrank", l.bell_pivot);

    auto along = [&](int parent, const std::string& name, const Vec3& a, const Vec3& b) {
        Geo g = geo(name, a);
        Vec3 dir = b;
        dir.sub(a);
        const double len0 = dir.length();
        g.apply_quaternion(Quat{}.set_from_unit_vectors(dir.normalize(), Vec3{0, 0, 1}));
        LoaderRig::Link k;
        k.obj = r.group(parent);
        r.mesh(k.obj, std::move(g), paint, true, true);
        k.len0 = len0;
        return k;
    };
    l.link = along(l.arm, "link", L::M(BELL_BOTTOM[0], BELL_BOTTOM[1]), L::M(BUCKET_LINK[0], BUCKET_LINK[1]));
    l.tilt_base = L::M(TILT_BASE[0], TILT_BASE[1]);
    l.tilt = along(l.front, "tiltCyl", l.tilt_base, L::M(BELL_TOP[0], BELL_TOP[1]));
    for (const char* n : {"liftCylL", "liftCylR"}) {
        const double z = std::string(n) == "liftCylL" ? LIFT_Z : -LIFT_Z;
        const Vec3 base = L::M(LIFT_BASE[0], LIFT_BASE[1], z), end = L::M(LIFT_END[0], LIFT_END[1], z);
        auto k = along(l.front, n, base, end);
        k.base = base;
        k.end_local = end;
        k.end_local.sub(l.arm_pivot);
        l.lifts.push_back(k);
    }
    struct W {
        const char* name;
        bool front, left;
    };
    for (const W& w : {W{"wheelFL", true, true}, W{"wheelFR", true, false}, W{"wheelRL", false, true}, W{"wheelRR", false, false}}) {
        const Vec3 c = L::M(w.front ? FRONT_X : REAR_X, L::AXLE_Y, w.left ? WZ : -WZ);
        WheelNode wn;
        wn.obj = r.group(w.front ? l.front : l.rear);
        r.at(wn.obj).position = c;
        mesh(wn.obj, w.name, c);
        wn.front = w.front;
        wn.left = w.left;
        wn.centre = c;
        wn.radius = RADIUS * L::S;
        wn.width = WIDTH * L::S;
        l.wheels.push_back(wn);
    }
    auto loc = [&](const double* p, const Vec3& origin) {
        Vec3 v = L::M(p[0], p[1]);
        return v.sub(origin);
    };
    l.bp = l.bucket_pin;
    l.bp.sub(l.arm_pivot);
    l.bl0 = loc(BUCKET_LINK, l.arm_pivot);
    l.cp = l.bell_pivot;
    l.cp.sub(l.arm_pivot);
    l.cb0 = loc(BELL_BOTTOM, l.arm_pivot);
    l.ct0 = loc(BELL_TOP, l.arm_pivot);
    l.link_len = l.cb0.distance_to(l.bl0);
    l.rb = l.cb0.distance_to(l.cp);
    l.pose(0, 0, 0);
    l.tip_local = L::M(-436, 2);
    l.tip_local.sub(l.bucket_pin);
    return l;
}

}  // namespace machines
