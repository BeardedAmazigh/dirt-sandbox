// The backhoe loader's rig (src/backhoeModel.ts), ported step for step: frame and wheels; the loader arm with
// its bucket, dog link and rams; the swing post with boom, dipper, bucket and their rams; the stabiliser legs.
// Normals are creased (smooth within 32°), the paint is smooth shaded.
//
// Machine frame: +Z forward, +X to the left, Y up; origin on the front axle's height above the ground.
#pragma once

#include "machines/wheeled_rigs.hpp"

#include <functional>

namespace machines {

struct BackhoePose {
    double steer_l = 0, steer_r = 0, arm = 0, tilt = 0, swing = 0, boom = 0, dipper = 0, bucket = 0, stab_l = 0, stab_r = 0;
};

struct BackhoeRig {
    static constexpr double OY = 0.527;
    Rig rig;
    std::vector<WheelNode> wheels;
    int arm = -1, ldr_bucket = -1, ldr_rocker = -1, kingpost = -1, boom = -1, dipper = -1, hoe_bucket = -1, hoe_ear = -1;
    int stabs[2] = {-1, -1};
    double stab_y = 0, ldr_link_len = 0, ldr_rock = 0;
    Vec3 A, BH, R, J0, BL0, T, lift_base, lift_end, level_base, level_end, K, BF, DP, HB, BMB, BME, DRB, DRE, BRB, BRE;
    Vec3 ldr_tip_local, hoe_tip_local;
    std::vector<Vec3> pad_local, hoe_probes;
    struct Strut {
        int outer = -1, mid = -1;
        Vec3 dir0, parent_pivot;
        double len0 = 0;
        bool stretch = false;
    };
    Strut ldr_link, tilt_barrel, tilt_rod, lift_ram, level_link, boom_barrel, boom_rod, dipper_barrel, dipper_rod, bucket_barrel, bucket_rod;

    static Vec3 rot_x(const Vec3& p, const Vec3& c, double a) {
        const double y = p.y - c.y, z = p.z - c.z, co = js::cos(a), s = js::sin(a);
        return {p.x, c.y + y * co - z * s, c.z + y * s + z * co};
    }
    static double rocker_angle(const Vec3& pivot, const Vec3& end0, const Vec3& far_pin, double link_len, double prev) {
        const double rb = js::hypot({end0.y - pivot.y, end0.z - pivot.z});
        const double dy = far_pin.y - pivot.y, dz = far_pin.z - pivot.z, d = three::jmax(1e-6, js::hypot({dy, dz}));
        const double a = (rb * rb - link_len * link_len + d * d) / (2 * d);
        const double h = std::sqrt(three::jmax(0, rb * rb - a * a));
        const double my = pivot.y + (dy * a) / d, mz = pivot.z + (dz * a) / d;
        const double a0 = js::atan2(end0.z - pivot.z, end0.y - pivot.y);
        double best = prev, best_err = INFINITY;
        for (double sg : {1.0, -1.0}) {
            const double y = my + (sg * h * -dz) / d, z = mz + (sg * h * dy) / d;
            const double ang = js::atan2(z - pivot.z, y - pivot.y) - a0;
            const double w = js::atan2(js::sin(ang), js::cos(ang));
            const double err = std::fabs(js::atan2(js::sin(w - prev), js::cos(w - prev)));
            if (err < best_err) {
                best_err = err;
                best = w;
            }
        }
        return best;
    }
    void strut(const Strut& s, const Vec3& a, const Vec3& b) {
        Node& o = rig.at(s.outer);
        o.position = a;
        o.position.sub(s.parent_pivot);
        Vec3 d = b;
        d.sub(a);
        const double len = d.length();
        o.quaternion.set_from_unit_vectors(s.dir0, d.divide_scalar(len));
        if (s.stretch) rig.at(s.mid).scale.set(1, 1, len / s.len0);
    }
    void pose(const BackhoePose& p) {
        for (const auto& w : wheels)
            if (w.steer >= 0) rig.set_rotation_y(w.steer, w.left ? p.steer_l : p.steer_r);
        rig.set_rotation_x(arm, -p.arm);
        rig.set_rotation_x(ldr_bucket, -p.tilt);
        const Vec3 bl = rot_x(BL0, BH, -p.tilt);
        ldr_rock = rocker_angle(R, J0, bl, ldr_link_len, ldr_rock);
        rig.set_rotation_x(ldr_rocker, ldr_rock);
        const Vec3 j = rot_x(J0, R, ldr_rock);
        strut(ldr_link, j, bl);
        strut(tilt_barrel, T, j);
        strut(tilt_rod, j, T);
        strut(lift_ram, lift_base, rot_x(lift_end, A, -p.arm));
        strut(level_link, level_base, rot_x(level_end, A, -p.arm));
        rig.set_rotation_y(kingpost, p.swing);
        rig.set_rotation_x(boom, p.boom);
        rig.set_rotation_x(dipper, p.dipper);
        rig.set_rotation_x(hoe_bucket, -p.bucket);
        rig.set_rotation_x(hoe_ear, -p.bucket);
        const Vec3 be = rot_x(BME, BF, p.boom);
        strut(boom_barrel, BMB, be);
        strut(boom_rod, be, BMB);
        const Vec3 de = rot_x(DRE, DP, p.dipper);
        strut(dipper_barrel, DRB, de);
        strut(dipper_rod, de, DRB);
        const Vec3 ke = rot_x(BRE, HB, -p.bucket);
        strut(bucket_barrel, BRB, ke);
        strut(bucket_rod, ke, BRB);
        rig.at(stabs[0]).position.y = stab_y + 0.42 - p.stab_l;
        rig.at(stabs[1]).position.y = stab_y + 0.42 - p.stab_r;
    }
};

inline std::optional<BackhoeRig> load_backhoe_rig(const std::string& path, std::string* err = nullptr) {
    using B = BackhoeRig;
    auto parts = load_rig_parts(path, {"frame", "arm", "ldrBucket", "ldrRocker", "ldrLink", "liftRam", "levelLink", "tiltRamA", "tiltRamB", "kingpost",
                                       "boom", "dipper", "hoeBucket", "hoeEar", "boomRamA", "boomRamB", "dipperRamA", "dipperRamB", "bucketRamA",
                                       "bucketRamB", "stabL", "stabR", "wheelFL", "wheelFR", "wheelRL", "wheelRR"},
                                err);
    if (!parts) return std::nullopt;
    auto P = [](double y, double z, double x = 0) { return Vec3{x, y - B::OY, z}; };
    Material paint = paint_material();
    paint.flat = false;
    const Material glass{hex_colour(0xa9bccb), 0.08, 0.2, 0.32, true, false, false, true, false};
    const double crease = 32 * (3.141592653589793 / 180);
    auto geo = [&](const std::string& name, const Vec3& origin) {
        const auto& rp = parts->at(name);
        Geo g = raw_geo(rp);
        Mat4 w;
        for (int i = 0; i < 16; ++i) w.e[size_t(i)] = rp.world[i];
        g.apply_matrix4(w);
        if (name != "glass") {
            RepaintOptions o;
            o.hue0 = 22;
            o.hue1 = 66;
            o.paint_v = 0.63;
            o.grey_scale = 0.8;
            o.ground_y = 0;
            o.dirt_height = 0.9;
            repaint(g, o);
        }
        g.translate(-origin.x, -B::OY - origin.y, -origin.z);
        creased_normals(g, crease);
        return g;
    };
    B b;
    Rig& r = b.rig;
    auto mesh = [&](int parent, const std::string& name, const Vec3& origin) {
        const bool gl = name == "glass";
        return r.mesh(parent, geo(name, origin), gl ? glass : paint, !gl, !gl);
    };
    auto part = [&](const std::string& name, int parent, const Vec3& pivot, const Vec3& parent_pivot) {
        const int g = r.group(parent);
        Vec3 p = pivot;
        r.at(g).position = p.sub(parent_pivot);
        mesh(g, name, pivot);
        return g;
    };
    auto strut = [&](const std::string& name, int parent, const Vec3& a0, const Vec3& b0, const Vec3& parent_pivot, bool stretch = false) {
        B::Strut s;
        s.outer = r.group(parent);
        s.mid = r.group(s.outer);
        Vec3 dir0 = b0;
        dir0.sub(a0);
        s.len0 = dir0.length();
        dir0.normalize();
        Quat q0;
        q0.set_from_unit_vectors(dir0, Vec3{0, 0, 1});
        Geo g = geo(name, a0);
        g.apply_quaternion(q0);
        r.mesh(s.mid, std::move(g), paint, true, true);
        r.at(s.mid).quaternion = q0;
        r.at(s.mid).quaternion.invert();
        s.dir0 = dir0;
        s.parent_pivot = parent_pivot;
        s.stretch = stretch;
        return s;
    };
    const Vec3 O{};
    mesh(0, "frame", O);
    if (parts->has("glass")) mesh(0, "glass", O);

    struct W {
        const char* name;
        bool front, left;
    };
    for (const W& wd : {W{"wheelFL", true, true}, W{"wheelFR", true, false}, W{"wheelRL", false, true}, W{"wheelRR", false, false}}) {
        const double wz = wd.front ? 1.854 : -0.761, wy = wd.front ? 0.527 : 0.728, wx = wd.front ? 0.964 : 0.845;
        const Vec3 c{wd.left ? wx : -wx, wy - B::OY, wz};
        WheelNode w;
        if (wd.front) {
            w.steer = r.group(0);
            r.at(w.steer).position = c;
            w.obj = r.group(w.steer);
        } else {
            w.obj = r.group(0);
            r.at(w.obj).position = c;
        }
        mesh(w.obj, wd.name, c);
        w.front = wd.front;
        w.left = wd.left;
        w.centre = c;
        w.radius = wd.front ? 0.526 : 0.728;
        w.width = wd.front ? 0.38 : 0.6;
        b.wheels.push_back(w);
    }

    b.A = P(1.927, 1.044);
    b.BH = P(0.317, 3.075);
    b.R = P(0.851, 2.7);
    b.J0 = P(1.177, 2.869);
    b.BL0 = P(0.58, 3.171);
    b.T = P(1.765, 2.047);
    b.lift_base = P(1.162, 1.18);
    b.lift_end = P(1.025, 2.213);
    b.level_base = P(1.458, 1.165);
    b.level_end = P(1.203, 2.037);
    b.arm = part("arm", 0, b.A, O);
    b.ldr_bucket = part("ldrBucket", b.arm, b.BH, b.A);
    b.ldr_rocker = part("ldrRocker", b.arm, b.R, b.A);
    b.ldr_link = strut("ldrLink", b.arm, b.J0, b.BL0, b.A);
    b.tilt_barrel = strut("tiltRamA", b.arm, b.T, b.J0, b.A);
    b.tilt_rod = strut("tiltRamB", b.arm, b.J0, b.T, b.A);
    b.lift_ram = strut("liftRam", 0, b.lift_base, b.lift_end, O, true);
    b.level_link = strut("levelLink", 0, b.level_base, b.level_end, O, true);
    b.ldr_link_len = b.J0.distance_to(b.BL0);

    b.BF = P(0.72, -2.45);
    b.K = Vec3{0, b.BF.y, -2.05};
    b.DP = P(2.8, -3.33);
    b.HB = P(0.703, -3.94);
    b.kingpost = part("kingpost", 0, b.K, O);
    b.boom = part("boom", b.kingpost, b.BF, b.K);
    b.dipper = part("dipper", b.boom, b.DP, b.BF);
    b.hoe_bucket = part("hoeBucket", b.dipper, b.HB, b.DP);
    b.hoe_ear = part("hoeEar", b.dipper, b.HB, b.DP);
    b.BMB = P(1.1, -2.2);
    b.BME = P(1.56, -2.84);
    b.boom_barrel = strut("boomRamA", b.kingpost, b.BMB, b.BME, b.K);
    b.boom_rod = strut("boomRamB", b.kingpost, b.BME, b.BMB, b.K);
    b.DRB = P(1.548, -2.445);
    b.DRE = P(3.08, -3.31);
    b.dipper_barrel = strut("dipperRamA", b.boom, b.DRB, b.DRE, b.BF);
    b.dipper_rod = strut("dipperRamB", b.boom, b.DRE, b.DRB, b.BF);
    b.BRB = P(3.01, -3.42);
    b.BRE = P(0.748, -4.085);
    b.bucket_barrel = strut("bucketRamA", b.dipper, b.BRB, b.BRE, b.DP);
    b.bucket_rod = strut("bucketRamB", b.dipper, b.BRE, b.BRB, b.DP);

    for (double side : {1.0, -1.0}) b.stabs[side > 0 ? 0 : 1] = part(side > 0 ? "stabL" : "stabR", 0, Vec3{side * 1.055, 2.0 - B::OY, -1.931}, O);
    b.stab_y = r.at(b.stabs[0]).position.y;
    auto first_geo = [&](int g) -> const Geo& { return r.meshes[size_t(r.at(r.at(g).children[0]).mesh)].geo; };
    for (int s : b.stabs) b.pad_local.push_back(Vec3{0, bounding_box(first_geo(s)).min.y, 0});
    auto tip_of = [&](int g, auto score) {
        const Geo& geo = first_geo(g);
        Vec3 best;
        double bs = -INFINITY;
        for (size_t i = 0; i + 3 <= geo.position.size(); i += 3) {
            const Vec3 v{geo.position[i], geo.position[i + 1], geo.position[i + 2]};
            const double s = score(v);
            if (s > bs) {
                bs = s;
                best = v;
            }
        }
        best.x = 0;
        return best;
    };
    b.ldr_tip_local = tip_of(b.ldr_bucket, [](const Vec3& v) { return v.z; });
    b.hoe_tip_local = tip_of(b.hoe_bucket, [](const Vec3& v) { return v.x * v.x + v.y * v.y + v.z * v.z; });
    const Box3 hb = bounding_box(first_geo(b.hoe_bucket));
    b.hoe_probes.push_back(b.hoe_tip_local);
    for (double x : {hb.min.x, hb.max.x})
        for (double y : {hb.min.y, hb.max.y})
            for (double z : {hb.min.z, hb.max.z}) b.hoe_probes.push_back(Vec3{x * 0.9, y, z});
    b.pose({});
    return b;
}

}  // namespace machines
