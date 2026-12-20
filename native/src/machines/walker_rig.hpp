// The walking excavator's rig (src/walkerModel.ts), ported step for step for drawing: the house, arm and
// cylinders as on the excavator (ExcavatorRig's linkage and update), and the four legs (hip, thigh, shin and
// foot about their pins). Parts are smooth shaded with creased normals, and each part's joint end is drawn in
// a little so matching rings on two parts do not cross. For the physics: the bucket's mouth and opening, the legs
// as clusters of spheres and points on the stick and bucket (the arm is kept out of the legs: excavator.hpp).
#pragma once

#include "machines/excavator_rig.hpp"

#include <array>
#include <cmath>
#include <map>
#include <utility>
#include <vector>

namespace machines {

struct WalkerRig {
    static constexpr double SCALE = 1.5, S = 0.2 * SCALE;
    ExcavatorRig arm;  // rig, groups, cylinders and the bucket linkage (no tracks)
    struct Leg {
        std::string name;
        int yaw = -1, thigh = -1, shin = -1, foot = -1;
        Vec3 Y, H, K, A, axis;
        double sole_below_ankle = 0;
    };
    std::vector<Leg> legs;
    /// SelfHull: spheres covering one leg part's mesh, in the frame of its group `obj`.
    struct Hull {
        int obj = -1;
        Vec3 centre;
        double radius = 0;
        std::vector<std::pair<Vec3, double>> spheres;
    };
    /// ArmProbe: points sampled over the stick's or bucket's surface, in the frame of its group `obj`.
    struct Probe {
        int obj = -1;
        std::vector<Vec3> pts;
        Vec3 centre;
        double radius = 0;
    };
    std::vector<Hull> leg_hulls;
    std::vector<Probe> arm_probes;
    Rig& rig() { return arm.rig; }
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
inline Vec3 mean(const std::vector<Vec3>& vs) {
    Vec3 c{0, 0, 0};
    for (const auto& v : vs) c.add(v);
    return c.divide_scalar(double(vs.size()));
}
struct Bounds {
    Vec3 min{INFINITY, INFINITY, INFINITY}, max{-INFINITY, -INFINITY, -INFINITY};
    void expand(const Vec3& p) {
        min.set(three::jmin(min.x, p.x), three::jmin(min.y, p.y), three::jmin(min.z, p.z));
        max.set(three::jmax(max.x, p.x), three::jmax(max.y, p.y), three::jmax(max.z, p.z));
    }
    Vec3 centre() const {
        Vec3 c;
        return c.add_vectors(min, max).multiply_scalar(0.5);
    }
};
inline WalkerRig::Hull hull_of(int obj, const Geo& g) {
    WalkerRig::Hull h;
    h.obj = obj;
    Bounds box;
    for (const auto& vs : cells(g, 0.3 * WalkerRig::SCALE)) {
        const Vec3 c = mean(vs);
        double r = 0.08;
        for (const auto& v : vs) r = three::jmax(r, v.distance_to(c));
        h.spheres.push_back({c, r});
        box.expand(c);
    }
    h.centre = box.centre();
    h.radius = -INFINITY;
    for (const auto& [c, r] : h.spheres) h.radius = three::jmax(h.radius, c.distance_to(h.centre) + r);
    return h;
}
inline double dist_sq(const Vec3& a, const Vec3& b) {
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
}
inline WalkerRig::Probe probe_of(int obj, const Geo& g, double size) {
    WalkerRig::Probe p;
    p.obj = obj;
    Bounds box;
    for (const auto& vs : cells(g, size)) {
        const Vec3 c = mean(vs);
        Vec3 b = vs[0];
        for (const auto& v : vs)
            if (dist_sq(v, c) > dist_sq(b, c)) b = v;
        p.pts.push_back(b);
        box.expand(b);
    }
    p.centre = box.centre();
    p.radius = -INFINITY;
    for (const auto& q : p.pts) p.radius = three::jmax(p.radius, q.distance_to(p.centre));
    return p;
}
}  // namespace walker_detail

inline std::optional<WalkerRig> load_walker_rig(const std::string& path, std::string* err = nullptr) {
    using W = WalkerRig;
    auto loaded = render::load_parts(path, err);
    if (!loaded) return std::nullopt;
    std::map<std::string, const render::RawPart*> parts;
    for (const auto& p : *loaded) parts[p.name] = &p;
    if (parts.size() != 29) {
        if (err) *err = path + ": unexpected walker model (" + std::to_string(parts.size()) + " parts)";
        return std::nullopt;
    }
    const double SX = 0.03, SY = 3.0, SZ = -0.97, ARM_X = -2.3;
    const Mat4 G = Mat4{}.make_rotation_y(3.141592653589793).multiply(Mat4{}.make_scale(W::S, W::S, W::S)).multiply(Mat4{}.make_translation(-SX, 0, -SZ));
    auto P3 = [&](double x, double y, double z) {
        Vec3 v{x, y, z};
        return v.apply_matrix4(G);
    };
    auto P = [&](double y, double z, double x) { return P3(x, y, z); };
    const double sole_y = -15.4 * W::S;
    Material paint = paint_material();
    paint.flat = false;
    const double crease = 32 * (3.141592653589793 / 180);
    const double JOINT_R = 0.55 * W::SCALE, JOINT_SHRINK = 0.035 * W::SCALE;
    bool missing = false;
    std::string missing_name;
    auto baked = [&](const std::string& name, const Vec3& pivot, bool joint) {
        auto it = parts.find(name);
        if (it == parts.end()) {
            missing = true;
            missing_name = name;
            return Geo{};
        }
        const render::RawPart& m = *it->second;
        Geo g;
        g.position = m.position;
        Mat4 w;
        for (int k = 0; k < 16; ++k) w.e[size_t(k)] = m.world[size_t(k)];
        g.apply_matrix4(w).apply_matrix4(G);
        g.colour = m.colour.empty() ? std::vector<float>(g.position.size(), 1.f) : m.colour;
        g.compute_vertex_normals();
        RepaintOptions o;
        o.hue0 = 25;
        o.hue1 = 65;
        o.paint_v = 0.6;
        o.grey_scale = 0.75;
        o.ground_y = sole_y;
        o.dirt_height = 1.6;
        repaint(g, o);
        g.translate(-pivot.x, -pivot.y, -pivot.z);
        if (joint)
            for (size_t i = 0; i + 3 <= g.position.size(); i += 3) {
                const double x = g.position[i], y = g.position[i + 1], z = g.position[i + 2];
                const double d = js::hypot({x, y, z});
                if (d >= JOINT_R) continue;
                const double t = three::jmin(1, (JOINT_R - d) / (JOINT_R * 0.4));
                const double k = 1 - JOINT_SHRINK * t * t * (3 - 2 * t);
                g.position[i] = float(x * k);
                g.position[i + 1] = float(y * k);
                g.position[i + 2] = float(z * k);
            }
        creased_normals(g, crease);
        return g;
    };
    W wk;
    ExcavatorRig& x = wk.arm;
    Rig& r = x.rig;
    auto mesh = [&](int parent, const std::string& name, const Vec3& pivot, bool joint) { return r.mesh(parent, baked(name, pivot, joint), paint, true, true); };
    auto offset = [](const Vec3& a, const Vec3& b) {
        Vec3 v = a;
        return v.sub(b);
    };
    const Vec3 swing_pivot = P3(SX, SY, SZ);
    const Vec3 foot = P(6.0, -0.8, ARM_X), bs = P(18.59, -22.67, ARM_X), pb = P(17.85, -38.7, ARM_X);
    const Vec3 R = P(18.33, -36.1, ARM_X), J0 = P(22.77, -35.34, ARM_X), B0 = P(20.63, -38.72, ARM_X);
    x.house = r.group(0);
    r.at(x.house).position = swing_pivot;
    x.boom = r.group(x.house);
    r.at(x.boom).position = offset(foot, swing_pivot);
    x.stick = r.group(x.boom);
    r.at(x.stick).position = offset(bs, foot);
    x.bucket = r.group(x.stick);
    r.at(x.bucket).position = offset(pb, bs);
    x.rocker = r.group(x.stick);
    r.at(x.rocker).position = offset(R, bs);
    x.hlink = r.group(x.stick);
    r.at(x.hlink).position = offset(B0, bs);
    mesh(0, "base", Vec3{}, false);
    mesh(x.house, "house", swing_pivot, true);
    mesh(x.boom, "boom", foot, true);
    const int stick_mesh = mesh(x.stick, "stick", bs, true);
    const int bucket_mesh = mesh(x.bucket, "bucket", pb, true);
    mesh(x.rocker, "rocker", R, true);
    mesh(x.hlink, "hlink", B0, true);
    {
        const Geo& bg = r.meshes[size_t(r.at(bucket_mesh).mesh)].geo;
        double far_d = -1;
        for (size_t i = 0; i + 3 <= bg.position.size(); i += 3) {
            const double d = js::pow(bg.position[i + 1], 2) + js::pow(bg.position[i + 2], 2);
            if (d > far_d) {
                far_d = d;
                x.tip_local = Vec3{0, bg.position[i + 1], bg.position[i + 2]};
            }
        }
    }
    struct CylDef {
        const char* key;
        double cx;
        int parent;
        Vec3 parent_pivot;
        double base[2];
        int end_obj;
        Vec3 end_pivot;
        double end[2];
    };
    const CylDef defs[6] = {{"cylBoomA", 0.59, x.house, swing_pivot, {4.13, -4.74}, x.boom, foot, {13.93, -10.03}},
                            {"cylBoomB", -5.13, x.house, swing_pivot, {4.13, -4.74}, x.boom, foot, {13.93, -10.03}},
                            {"cylStickA", -3.46, x.boom, foot, {17.9, -5.6}, x.stick, bs, {21.65, -17.2}},
                            {"cylStickB", -1.05, x.boom, foot, {17.9, -5.6}, x.stick, bs, {21.65, -17.2}},
                            {"cylBucketA", -3.47, x.stick, bs, {23.12, -24.12}, x.rocker, R, {22.77, -35.34}},
                            {"cylBucketB", -1.11, x.stick, bs, {23.12, -24.12}, x.rocker, R, {22.77, -35.34}}};
    for (const auto& d : defs) {
        const Vec3 a = P(d.base[0], d.base[1], d.cx), e = P(d.end[0], d.end[1], d.cx);
        Vec3 d0 = e;
        d0.sub(a);
        const double len0 = d0.length();
        Geo g = baked(d.key, a, false);
        Vec3 dn = d0;
        dn.normalize();
        g.apply_quaternion(Quat{}.set_from_unit_vectors(dn, Vec3{0, 0, 1}));
        ExcavatorRig::Cyl cy;
        cy.obj = r.group(d.parent);
        r.mesh(cy.obj, std::move(g), paint, true, true);
        cy.parent = d.parent;
        cy.base = offset(a, d.parent_pivot);
        cy.end_obj = d.end_obj;
        cy.end_local = offset(e, d.end_pivot);
        cy.len0 = len0;
        x.cyls.push_back(cy);
    }
    {
        const Vec3 boom_vec = offset(bs, foot), stick_vec = offset(pb, bs);
        x.rest_boom = ExcavatorRig::pitch_of(boom_vec);
        x.rest_stick = ExcavatorRig::pitch_of(stick_vec) - ExcavatorRig::pitch_of(boom_vec);
        x.rest_bucket = ExcavatorRig::pitch_of(x.tip_local) - ExcavatorRig::pitch_of(stick_vec);
    }
    x.pS = offset(pb, bs);
    x.rS = offset(R, bs);
    x.b0_local = offset(B0, pb);
    const Vec3 j0S = offset(J0, bs), b0S = offset(B0, bs);
    x.r_rock = j0S.distance_to(x.rS);
    x.r_link = j0S.distance_to(b0S);
    x.rock_ang0 = ExcavatorRig::pitch_of(offset(j0S, x.rS));
    x.link_ang0 = ExcavatorRig::pitch_of(offset(j0S, b0S));
    x.j_prev = j0S;

    const double LEG_Z0 = -0.75;
    const double LY[3] = {3.4, -0.3, 4.15}, LH[3] = {6.0, -0.2, 5.55}, LK[3] = {11.56, -6.44, 8.5}, LA[3] = {12.7, -11.4, 9.1};
    for (const char* name : {"FL", "FR", "BL", "BR"}) {
        const double fx = name[1] == 'R' ? 1 : -1;
        auto fz = [&](double z) { return name[0] == 'B' ? z : 2 * LEG_Z0 - z; };
        auto at = [&](const double* p) { return P3(fx * p[0], p[1], fz(p[2])); };
        WalkerRig::Leg leg;
        leg.name = name;
        leg.Y = at(LY);
        leg.H = at(LH);
        leg.K = at(LK);
        leg.A = at(LA);
        leg.yaw = r.group(0);
        r.at(leg.yaw).position = leg.Y;
        leg.thigh = r.group(leg.yaw);
        r.at(leg.thigh).position = offset(leg.H, leg.Y);
        leg.shin = r.group(leg.thigh);
        r.at(leg.shin).position = offset(leg.K, leg.H);
        leg.foot = r.group(leg.shin);
        r.at(leg.foot).position = offset(leg.A, leg.K);
        const std::pair<int, int> segs[4] = {{leg.yaw, mesh(leg.yaw, std::string("hip") + name, leg.Y, true)},
                                             {leg.thigh, mesh(leg.thigh, std::string("thigh") + name, leg.H, true)},
                                             {leg.shin, mesh(leg.shin, std::string("shin") + name, leg.K, true)},
                                             {leg.foot, mesh(leg.foot, std::string("foot") + name, leg.A, true)}};
        if (!missing)
            for (const auto& [grp, node] : segs) wk.leg_hulls.push_back(walker_detail::hull_of(grp, r.meshes[size_t(r.at(node).mesh)].geo));
        Vec3 out{leg.A.x - leg.Y.x, 0, leg.A.z - leg.Y.z};
        out.normalize();
        leg.axis = out;
        leg.axis.cross(Vec3{0, 1, 0}).normalize();
        leg.sole_below_ankle = leg.A.y - sole_y;
        wk.legs.push_back(leg);
    }
    if (missing) {
        if (err) *err = path + ": walker model: no part " + missing_name;
        return std::nullopt;
    }
    {
        const Geo& bg = r.meshes[size_t(r.at(bucket_mesh).mesh)].geo;
        wk.arm_probes.push_back(walker_detail::probe_of(x.bucket, bg, 0.22 * W::SCALE));
        wk.arm_probes.push_back(walker_detail::probe_of(x.stick, r.meshes[size_t(r.at(stick_mesh).mesh)].geo, 0.3 * W::SCALE));
        // The bucket's mouth and opening, as excavatorModel.ts (the shell, not its ears, is 7.8 file units wide).
        const Box3 bb = bounding_box(bg);
        x.mouth_local.add_vectors(bb.min, bb.max).multiply_scalar(0.5);
        x.mouth_local.x = 0;
        Vec3 chord = x.tip_local;
        chord.normalize();
        x.opening_local = Vec3{0, chord.z, -chord.y};
        Vec3 mid = x.tip_local;
        mid.multiply_scalar(0.5);
        Vec3 d = x.mouth_local;
        d.sub(mid);
        if (x.opening_local.dot(d) > 0) x.opening_local.multiply_scalar(-1);
        x.mouth_local.lerp(mid, 0.4);
        x.bucket_width = 7.8 * W::S;
    }
    x.update();
    return wk;
}

}  // namespace machines
