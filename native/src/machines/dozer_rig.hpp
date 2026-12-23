// The dozers' rigs (src/dozerModel.ts), ported step for step: body, the track gear and the two track belts
// that run round their loops (Belt), the push arms on their trunnions, the blade's pitch and tilt groups, and
// the lift cylinders that aim at their eyes on the blade.
//
// Machine frame: +Z forward, +X to the left, Y up; origin on the ground's plane raised by `ride`.
#pragma once

#include "machines/wheeled_rigs.hpp"

#include <algorithm>
#include <cstdlib>
#include <optional>

namespace machines {
using three::Vec2;

struct DozerSpec {
    const char* name;
    const char* model;
    double ride, z_mid, hue0, hue1, paint_v;
    double trunnion[2], pin[2], edge[2];
    struct Cylinder {
        double top[3], eye[3];
        const char* barrel;
        const char* rod;
    };
    std::vector<Cylinder> cylinders;
    // The physics (dozerModel.ts DozerSpec), model frame: the tracks, the blade, the solids and the drive.
    double half_span, shoe_w;
    struct Wheel { double y, z, r; };
    Wheel idler, sprocket;
    double blade_half_w, blade_h;
    struct Solid { double half[3], at[3], mass; };
    std::vector<Solid> hull;
    double frame_mass, blade_mass;
    struct Travel { double max_speed, turn_speed, motor_force, power; };
    Travel travel;
    double lift_min, lift_max, arm_force, capacity;  // deg, deg, N, m³
    // What the browser's dozers do not have or share (the BZ-72's own: dozer72_rig.hpp).
    double pitch_min = -10, pitch_max = 12, tilt_max = 8;             // deg
    double lift_speed = 14, pitch_speed = 10, tilt_speed = 7;         // deg/s
    double wing_from = 1e9, wing_out = 0;                             // a U-blade's wings (Terrain::blade_cut)
    struct Ripper { double min, max, tilt, speed, tilt_speed, draft; };  // deg (up at max), deg/s; N per m of depth and shank
    std::optional<Ripper> ripper = {};
};
inline DozerSpec dozer_bz24() {
    return {"BULLDOZER", "BZ-24", 0.6, 0, 8, 60, 0.27, {0.57, -0.29}, {0.26, 3.07}, {0.03, 3.86},
            {{{0.635, 2.52, 1.6}, {0.635, 0.59, 3.03}, "cylL", "rodL"}, {{-0.635, 2.52, 1.6}, {-0.635, 0.59, 3.03}, "cylR", "rodR"}},
            1.12, 0.6, {0.45, 1.6, 0.42}, {0.45, -1.66, 0.42}, 1.95, 1.38,
            {{{0.85, 0.35, 2.0}, {0, 0.95, 0}, 7000}, {{0.75, 0.55, 0.95}, {0, 1.75, 1.05}, 4500}, {{0.85, 0.65, 0.9}, {0, 2.3, -0.55}, 2000}},
            6500, 3500, {3.0, 1.0, 150000, 80000}, -8, 24, 260000, 7};
}
inline DozerSpec dozer_cz7() {
    return {"CRAWLER DOZER", "CZ-7", 0.45, -0.2, 18, 62, 0.45, {0.36, -0.3}, {0.36, 2.3}, {0.2, 3.12}, {{{0, 2.29, 2.29}, {0, 0.38, 2.3}, "cyl", "rod"}},
            0.755, 0.42, {0.45, 1.12, 0.33}, {0.5, -1.55, 0.33}, 1.28, 1.15,
            {{{0.5, 0.25, 1.35}, {0, 0.85, -0.25}, 2200}, {{0.45, 0.45, 0.9}, {0, 1.3, 1.1}, 1500}, {{0.95, 0.7, 0.85}, {0, 1.95, -1.1}, 800}},
            1900, 900, {2.6, 0.8, 55000, 34000}, -6, 24, 70000, 2.5};
}

/// A track belt that runs round its loop (dozerModel.ts Belt): every piece of it (shoe, link, pin; vertices
/// joined by triangles) is carried along the loop by the belt's travel and turned with it.
struct Belt {
    std::vector<double> y, z, ang, cum;
    double len = 0;
    std::vector<int32_t> piece;
    std::vector<float> a, b;
    std::vector<double> s0, ps, pc, py, pz;
    double last = NAN;
    std::vector<float> vpos;      // the indexed vertices' positions (what set() rewrites)
    std::vector<uint32_t> index;  // the triangles

    struct At {
        double y = 0, z = 0, a = 0;
    };
    Belt() = default;
    Belt(std::vector<float> positions, std::vector<uint32_t> idx, const std::vector<std::pair<double, double>>& loop)
        : vpos(std::move(positions)), index(std::move(idx)) {
        constexpr double PI = 3.141592653589793;
        const size_t n = loop.size();
        y.resize(n);
        z.resize(n);
        cum.assign(n + 1, 0);
        ang.assign(n + 1, 0);
        for (size_t k = 0; k < n; ++k) {
            y[k] = loop[k].first;
            z[k] = loop[k].second;
        }
        std::vector<double> seg(n);
        for (size_t k = 0; k < n; ++k) {
            const size_t k1 = (k + 1) % n;
            const double dy = y[k1] - y[k], dz = z[k1] - z[k];
            cum[k + 1] = cum[k] + js::hypot({dy, dz});
            seg[k] = js::atan2(dy, dz);
            if (k > 0)
                while (seg[k] - seg[k - 1] > PI) seg[k] -= 2 * PI;
            if (k > 0)
                while (seg[k] - seg[k - 1] < -PI) seg[k] += 2 * PI;
        }
        len = cum[n];
        auto sign = [](double v) { return v > 0 ? 1.0 : v < 0 ? -1.0 : v; };
        for (size_t k = 0; k <= n; ++k) {
            double dd = seg[n - 1] - seg[0];
            if (dd == 0 || std::isnan(dd)) dd = 1;
            const double prev = k == 0 ? seg[n - 1] - 2 * PI * sign(dd) : seg[k - 1];
            const double next = k == n ? seg[0] + (seg[n - 1] - seg[0] > 0 ? 2 * PI : -2 * PI) : seg[k];
            ang[k] = (prev + next) / 2;
        }
        const size_t nv = vpos.size() / 3;
        std::vector<int32_t> par(nv);
        for (size_t i = 0; i < nv; ++i) par[i] = int32_t(i);
        auto find = [&](int32_t i) {
            while (par[size_t(i)] != i) i = par[size_t(i)] = par[size_t(par[size_t(i)])];
            return i;
        };
        for (size_t t = 0; t + 2 < index.size(); t += 3) {
            const int32_t r = find(int32_t(index[t]));
            par[size_t(find(int32_t(index[t + 1])))] = r;
            par[size_t(find(int32_t(index[t + 2])))] = r;
        }
        std::map<int32_t, int32_t> ids;
        piece.resize(nv);
        for (size_t v = 0; v < nv; ++v) {
            const int32_t r = find(int32_t(v));
            auto it = ids.find(r);
            if (it == ids.end()) it = ids.emplace(r, int32_t(ids.size())).first;
            piece[v] = it->second;
        }
        const size_t np = ids.size();
        std::vector<double> cy(np, 0), cz(np, 0), cn(np, 0);
        for (size_t v = 0; v < nv; ++v) {
            const size_t p = size_t(piece[v]);
            cy[p] += vpos[v * 3 + 1];
            cz[p] += vpos[v * 3 + 2];
            cn[p]++;
        }
        s0.assign(np, 0);
        for (size_t p = 0; p < np; ++p) {
            const double yc = cy[p] / cn[p], zc = cz[p] / cn[p];
            double best = INFINITY, bs = 0;
            for (size_t k = 0; k < n; ++k) {
                const size_t k1 = (k + 1) % n;
                const double dy = y[k1] - y[k], dz = z[k1] - z[k];
                double L2 = dy * dy + dz * dz;
                if (L2 == 0 || std::isnan(L2)) L2 = 1e-9;
                const double t = three::jmin(1, three::jmax(0, ((yc - y[k]) * dy + (zc - z[k]) * dz) / L2));
                const double d = js::pow(y[k] + dy * t - yc, 2) + js::pow(z[k] + dz * t - zc, 2);
                if (d < best) {
                    best = d;
                    bs = cum[k] + t * (cum[k + 1] - cum[k]);
                }
            }
            s0[p] = bs;
        }
        a.resize(nv);
        b.resize(nv);
        At P;
        for (size_t v = 0; v < nv; ++v) {
            at(s0[size_t(piece[v])], P);
            const double dy = vpos[v * 3 + 1] - P.y, dz = vpos[v * 3 + 2] - P.z, sn = js::sin(P.a), cs = js::cos(P.a);
            a[v] = float(dy * sn + dz * cs);
            b[v] = float(dy * cs - dz * sn);
        }
        ps.assign(np, 0);
        pc.assign(np, 0);
        py.assign(np, 0);
        pz.assign(np, 0);
    }
    void at(double s, At& o) const {
        s = std::fmod(std::fmod(s, len) + len, len);
        size_t lo = 0, hi = y.size() - 1;
        while (lo < hi) {
            const size_t m = (lo + hi + 1) >> 1;
            if (cum[m] <= s) lo = m;
            else hi = m - 1;
        }
        const size_t k = lo, k1 = (k + 1) % y.size();
        const double t = (s - cum[k]) / three::jmax(1e-9, cum[k + 1] - cum[k]);
        o.y = y[k] + (y[k1] - y[k]) * t;
        o.z = z[k] + (z[k1] - z[k]) * t;
        o.a = ang[k] + (ang[k + 1] - ang[k]) * t;
    }
    /// Runs the belt to `travel` (m); returns whether the vertices moved.
    bool set(double travel) {
        if (travel == last) return false;
        last = travel;
        At P;
        for (size_t p = 0; p < s0.size(); ++p) {
            at(s0[p] - travel, P);
            ps[p] = js::sin(P.a);
            pc[p] = js::cos(P.a);
            py[p] = P.y;
            pz[p] = P.z;
        }
        for (size_t v = 0; v < piece.size(); ++v) {
            const size_t p = size_t(piece[v]);
            const double av = a[v], bv = b[v];
            vpos[v * 3 + 1] = float(py[p] + av * ps[p] + bv * pc[p]);
            vpos[v * 3 + 2] = float(pz[p] + av * pc[p] - bv * ps[p]);
        }
        return true;
    }
    /// The unshared positions (toNonIndexed) for drawing.
    void expand(std::vector<float>& out) const {
        out.resize(index.size() * 3);
        for (size_t i = 0; i < index.size(); ++i)
            for (int k = 0; k < 3; ++k) out[i * 3 + size_t(k)] = vpos[size_t(index[i]) * 3 + size_t(k)];
    }
};

/// The belt loops in a dozer file's asset.extras: {"belt": {"L": [[y, z], ...], "R": [...]}}.
inline std::vector<std::pair<double, double>> belt_loop(const std::string& extras, const char* side) {
    std::vector<std::pair<double, double>> out;
    const size_t b = extras.find("\"belt\"");
    if (b == std::string::npos) return out;
    const size_t s = extras.find(std::string("\"") + side + "\"", b);
    if (s == std::string::npos) return out;
    size_t i = extras.find('[', s);
    if (i == std::string::npos) return out;
    ++i;  // inside the outer list
    while (i < extras.size()) {
        while (i < extras.size() && (extras[i] == ' ' || extras[i] == ',' || extras[i] == '\n')) ++i;
        if (i >= extras.size() || extras[i] == ']') break;
        if (extras[i] != '[') return {};
        char* end = nullptr;
        const double yv = std::strtod(extras.c_str() + i + 1, &end);
        i = size_t(end - extras.c_str());
        while (extras[i] == ' ' || extras[i] == ',') ++i;
        const double zv = std::strtod(extras.c_str() + i, &end);
        i = size_t(end - extras.c_str());
        while (i < extras.size() && extras[i] != ']') ++i;
        ++i;
        out.emplace_back(yv, zv);
    }
    return out;
}

struct DozerPose {
    double lift = 0, pitch = 0, tilt = 0;
    double ripper = 0, ripper_tilt = 0;  // the ripper below its raised rest (0, down negative), its shanks' lean
};

struct DozerRig {
    DozerSpec spec;
    Rig rig;
    int lift = -1, pitch = -1, tilt = -1, blade = -1;
    struct Cyl {
        Vec3 top, d0;
        int barrel = -1, rod = -1, eye_on_blade = -1;
    };
    std::vector<Cyl> cyl;
    std::vector<Belt> belts;
    std::vector<int> belt_meshes;  // the belts' mesh nodes

    // The rest is the BZ-72's (dozer72_rig.hpp); the browser's dozers have none of it.
    /// A part that points from one pin to another: a push arm, or a cylinder's barrel with its rod back from the far pin.
    struct Aim {
        int from = -1, to = -1, part = -1, rod = -1;
        Vec3 d0;  // the direction it is modelled in
    };
    std::vector<Aim> push_arms, aims;  // the push arms first: they carry pins of cylinders
    int ripper_arms = -1, ripper_frame = -1;
    std::vector<Vec3> ripper_tips;                     // in the ripper frame's own frame
    std::vector<double> blade_shell;                   // triangles in the blade's frame the grains meet, in place of the drawn blade
    std::vector<std::vector<float>> blade_hulls;       // convex solids in the blade's frame, in place of the shell's one
    struct Wheel { int obj; double r; int side; };
    std::vector<Wheel> wheels;
    /// A track of chain links from pin to pin, run round `loop` (z, y; backwards along the ground).
    struct Chain {
        std::vector<Vec2> loop;  // closed: its first point again at the end
        std::vector<double> cum;
        int shoes = 0, mesh = -1;
        double half_span = 0, last[2] = {NAN, NAN};
        double length() const { return cum.empty() ? 0 : cum.back(); }
        Vec2 at(double s) const {
            s = std::fmod(std::fmod(s, length()) + length(), length());
            const size_t k = std::min(size_t(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin()), cum.size() - 1);
            const double t = (s - cum[k - 1]) / three::jmax(1e-9, cum[k] - cum[k - 1]);
            const Vec2 &a = loop[k - 1], &b = loop[k];
            return Vec2{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
        }
    } chain;

    void aim(const Aim& a, const Mat4& inv) {
        auto pin = [&](int n) {
            const auto& w = rig.at(n).world.e;
            Vec3 p{w[12], w[13], w[14]};
            return p.apply_matrix4(inv);
        };
        const Vec3 from = pin(a.from), to = pin(a.to);
        Vec3 d = to;
        d.sub(from).normalize();
        Quat q;
        q.set_from_unit_vectors(a.d0, d);
        rig.at(a.part).position = from;
        rig.at(a.part).quaternion = q;
        if (a.rod < 0) return;
        rig.at(a.rod).position = to;
        rig.at(a.rod).quaternion = q;
    }

    void pose(const DozerPose& p) {
        rig.set_rotation_x(lift, -p.lift);
        rig.set_rotation_x(pitch, p.pitch);
        rig.set_rotation_z(tilt, p.tilt);
        if (ripper_arms >= 0) {
            rig.set_rotation_x(ripper_arms, p.ripper);
            rig.set_rotation_x(ripper_frame, p.ripper_tilt - p.ripper);  // it keeps its attitude as it goes down
        }
        rig.update_world();
        Mat4 inv = rig.at(0).world;
        inv.invert();
        for (const auto& c : cyl) {
            const auto& w = rig.at(c.eye_on_blade).world.e;
            Vec3 e{w[12], w[13], w[14]};
            e.apply_matrix4(inv);
            Vec3 d = e;
            d.sub(c.top).normalize();
            Quat q;
            q.set_from_unit_vectors(c.d0, d);
            rig.at(c.barrel).quaternion = q;
            rig.at(c.rod).position = e;
            rig.at(c.rod).quaternion = q;
        }
        if (push_arms.empty() && aims.empty()) return;
        for (const auto& a : push_arms) aim(a, inv);
        rig.update_world();
        for (const auto& a : aims) aim(a, inv);
    }
    void tracks(const double* travel) {
        for (size_t i = 0; i < belts.size(); ++i)
            if (belts[i].set(travel[i])) {
                auto& m = rig.meshes[size_t(rig.at(belt_meshes[i]).mesh)];
                belts[i].expand(m.geo.position);
                ++m.version;
            }
        if (chain.shoes) run_chain(travel);
    }
    void run_chain(const double* travel) {
        auto& inst = rig.meshes[size_t(rig.at(chain.mesh).mesh)].instances;
        const double pitch = chain.length() / chain.shoes;
        for (int side = 0; side < 2; ++side) {
            if (travel[side] == chain.last[side]) continue;
            chain.last[side] = travel[side];
            for (int k = 0; k < chain.shoes; ++k) {
                const Vec2 a = chain.at(k * pitch + travel[side]), b = chain.at((k + 1) * pitch + travel[side]);
                Quat q;
                q.set_from_axis_angle(Vec3{1, 0, 0}, -js::atan2(b.y - a.y, b.x - a.x));
                Mat4 m;
                m.compose(Vec3{side == 0 ? chain.half_span : -chain.half_span, (a.y + b.y) / 2, (a.x + b.x) / 2}, q, Vec3{1, 1, 1});
                for (size_t e = 0; e < 16; ++e) inst[size_t(side * chain.shoes + k)][e] = float(m.e[e]);
            }
            for (const auto& w : wheels)
                if (w.side == side) rig.set_rotation_x(w.obj, travel[side] / w.r);
        }
    }
};

inline std::optional<DozerRig> load_dozer_rig(const std::string& path, const DozerSpec& spec, std::string* err = nullptr) {
    std::vector<std::string> need = {"body", "moldboard"};
    if (!spec.ripper) need.push_back("arms");  // the BZ-72's push arms are parts of their own
    for (const auto& c : spec.cylinders) {
        need.push_back(c.barrel);
        need.push_back(c.rod);
    }
    auto parts = load_rig_parts(path, need, err);
    if (!parts) return std::nullopt;
    auto M = [&](double x, double y, double z) { return Vec3{x, y - spec.ride, z - spec.z_mid}; };
    const Material paint = paint_material(), glass = glass_material(0.65);
    DozerRig d;
    d.spec = spec;
    Rig& r = d.rig;
    auto mesh = [&](int parent, const std::string& name, const Vec3& origin) {
        Geo g = raw_geo(parts->at(name));
        g.translate(0, -spec.ride, -spec.z_mid);
        const bool gl = name == "glass", steel = name == "tracks";
        if (!gl) {
            RepaintOptions o;
            o.hue0 = steel ? 400 : spec.hue0;
            o.hue1 = steel ? 401 : spec.hue1;
            o.paint_v = spec.paint_v;
            o.grey_scale = 0.9;
            o.ground_y = -spec.ride;
            o.dirt_height = name == "moldboard" ? 1.6 : 0.9;
            repaint(g, o);
        }
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return r.mesh(parent, std::move(g), gl ? glass : paint, !gl, true);
    };
    const Vec3 zero{};
    for (const char* n : {"body", "frame", "tracks", "glass"})
        if (parts->has(n)) mesh(0, n, zero);

    const std::string extras = render::load_asset_extras(path);
    for (const char* side : {"L", "R"}) {
        const std::string name = std::string("belt") + side;
        auto loop = belt_loop(extras, side);
        if (!parts->has(name) || loop.empty()) continue;
        const auto& rp = parts->at(name);
        // The belt keeps its shared vertices (its pieces are found by them): moved and repainted as indexed.
        Geo g;
        g.position = rp.vertex_position;
        g.colour = rp.vertex_colour;
        g.translate(0, -spec.ride, -spec.z_mid);
        RepaintOptions o;
        o.hue0 = 400;
        o.hue1 = 401;
        o.paint_v = 0.9;
        o.grey_scale = 0.9;
        o.ground_y = -spec.ride;
        o.dirt_height = 0.9;
        repaint(g, o);
        for (auto& p : loop) p = {p.first - spec.ride, p.second - spec.z_mid};
        Belt belt(g.position, rp.index, loop);
        Geo drawn;
        for (uint32_t i : rp.index)
            for (int k = 0; k < 3; ++k) drawn.colour.push_back(g.colour[size_t(i) * 3 + size_t(k)]);
        belt.expand(drawn.position);
        d.belt_meshes.push_back(r.mesh(0, std::move(drawn), paint, true, true));
        r.meshes.back().dynamic = true;
        d.belts.push_back(std::move(belt));
    }

    const Vec3 trunnion = M(0, spec.trunnion[0], spec.trunnion[1]), pin = M(0, spec.pin[0], spec.pin[1]), edge = M(0, spec.edge[0], spec.edge[1]);
    d.lift = r.group(0);
    r.at(d.lift).position = trunnion;
    if (parts->has("arms")) mesh(d.lift, "arms", trunnion);
    d.pitch = r.group(d.lift);
    {
        Vec3 p = pin;
        r.at(d.pitch).position = p.sub(trunnion);
    }
    d.tilt = r.group(d.pitch);
    d.blade = r.group(d.tilt);
    {
        Vec3 p = edge;
        r.at(d.blade).position = p.sub(pin);
    }
    mesh(d.blade, "moldboard", edge);
    for (const auto& c : spec.cylinders) {
        DozerRig::Cyl cy;
        cy.top = M(c.top[0], c.top[1], c.top[2]);
        const Vec3 eye = M(c.eye[0], c.eye[1], c.eye[2]);
        cy.barrel = r.group(0);
        r.at(cy.barrel).position = cy.top;
        mesh(cy.barrel, c.barrel, cy.top);
        cy.rod = r.group(0);
        r.at(cy.rod).position = eye;
        mesh(cy.rod, c.rod, eye);
        cy.eye_on_blade = r.group(d.tilt);
        Vec3 e = eye;
        r.at(cy.eye_on_blade).position = e.sub(pin);
        cy.d0 = eye;
        cy.d0.sub(cy.top).normalize();
        d.cyl.push_back(cy);
    }
    d.pose({});
    const double zero2[2] = {0, 0};
    d.tracks(zero2);
    return d;
}

}  // namespace machines
