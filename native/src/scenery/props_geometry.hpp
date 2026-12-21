// The props' meshes (src/props.ts): the shapes the builders recorded (scenery::Prim) as vertex-coloured triangles,
// the loose things' models (cones, barriers, bales, blocks), the crops' plants and the power line's wires. Flat shaded
// as the browser's (its materials are flatShading), so no normals: the renderer takes the faces' own.
//
// The browser's three.js geometry (BoxGeometry, CylinderGeometry, RingGeometry, SphereGeometry, ExtrudeGeometry,
// PlaneGeometry, TubeGeometry) is rebuilt here shape for shape, not bit for bit: drawing only. Two textures are not:
// the fence panels' welded mesh is drawn as thin bars, and the sign's lettering as plain bands.
#pragma once

#include "machines/geometry.hpp"
#include "scenery/props.hpp"
#include "sim/three_math.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <array>
#include <cmath>
#include <functional>
#include <vector>

namespace scenery::props_geo {

using three::Vec3;
using Colour = std::function<Paint(double x, double y, double z)>;

/// Triangles being gathered in a shape's own frame: each one turned to face away from `ref` (or along `dir`).
struct Tris {
    std::vector<Vec3> p;
    std::vector<Paint> c;
    void tri(Vec3 a, Vec3 b, Vec3 c3, const Vec3& ref, const Colour& col, bool inwards = false) {
        Vec3 ab = b, ac = c3, n;
        ab.sub(a);
        ac.sub(a);
        n.cross_vectors(ab, ac);
        Vec3 g = a;
        g.add(b).add(c3).multiply_scalar(1.0 / 3).sub(ref);
        if ((n.dot(g) < 0) != inwards) std::swap(b, c3);
        for (const Vec3* v : {&a, &b, &c3}) {
            p.push_back(*v);
            c.push_back(col(v->x, v->y, v->z));
        }
    }
    void tri_dir(Vec3 a, Vec3 b, Vec3 c3, const Vec3& dir, const Colour& col) {
        Vec3 ab = b, ac = c3, n;
        ab.sub(a);
        ac.sub(a);
        n.cross_vectors(ab, ac);
        if (n.dot(dir) < 0) std::swap(b, c3);
        for (const Vec3* v : {&a, &b, &c3}) {
            p.push_back(*v);
            c.push_back(col(v->x, v->y, v->z));
        }
    }
    void quad(const Vec3& a, const Vec3& b, const Vec3& c3, const Vec3& d, const Vec3& ref, const Colour& col, bool inwards = false) {
        tri(a, b, c3, ref, col, inwards);
        tri(a, c3, d, ref, col, inwards);
    }
};

inline Colour flat(Paint p) { return [p](double, double, double) { return p; }; }

/// BoxGeometry(w, h, d, sx, sy, sz), centred.
inline void box(Tris& t, double w, double h, double d, std::array<int, 3> seg, const Colour& col) {
    const double hx = w / 2, hy = h / 2, hz = d / 2;
    const Vec3 o{0, 0, 0};
    // Each face: a corner, its two edges and their segments.
    auto face = [&](Vec3 c0, Vec3 u, Vec3 v, int nu, int nv) {
        for (int i = 0; i < nu; ++i)
            for (int j = 0; j < nv; ++j) {
                auto at = [&](int a, int b) {
                    Vec3 r = c0;
                    r.add_scaled(u, double(a) / nu).add_scaled(v, double(b) / nv);
                    return r;
                };
                t.quad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1), o, col);
            }
    };
    face({hx, -hy, -hz}, {0, 2 * hy, 0}, {0, 0, 2 * hz}, seg[1], seg[2]);
    face({-hx, -hy, -hz}, {0, 2 * hy, 0}, {0, 0, 2 * hz}, seg[1], seg[2]);
    face({-hx, hy, -hz}, {2 * hx, 0, 0}, {0, 0, 2 * hz}, seg[0], seg[2]);
    face({-hx, -hy, -hz}, {2 * hx, 0, 0}, {0, 0, 2 * hz}, seg[0], seg[2]);
    face({-hx, -hy, hz}, {2 * hx, 0, 0}, {0, 2 * hy, 0}, seg[0], seg[1]);
    face({-hx, -hy, -hz}, {2 * hx, 0, 0}, {0, 2 * hy, 0}, seg[0], seg[1]);
}

/// CylinderGeometry(rt, rb, h, radial, rows, open): x = r sin θ, z = r cos θ; `inwards` faces the axis (scaled −1).
inline void cylinder(Tris& t, double rt, double rb, double h, int radial, int rows, bool open, const Colour& col, bool inwards = false) {
    const double half = h / 2, two_pi = 2 * std::numbers::pi;
    auto at = [&](int x, int y) {
        const double tt = double(y) / rows, r = tt * (rb - rt) + rt, th = double(x) / radial * two_pi;
        return Vec3{r * js::sin(th), -tt * h + half, r * js::cos(th)};
    };
    for (int x = 0; x < radial; ++x)
        for (int y = 0; y < rows; ++y) {
            const Vec3 a = at(x, y), b = at(x, y + 1), c = at(x + 1, y + 1), d = at(x + 1, y);
            const Vec3 ref{0, (a.y + b.y) / 2, 0};
            if (rt > 0 || y != 0) t.tri(a, b, d, ref, col, inwards);
            if (rb > 0 || y != rows - 1) t.tri(b, c, d, ref, col, inwards);
        }
    if (open) return;
    for (int s : {1, -1}) {
        const double r = s > 0 ? rt : rb;
        if (r <= 0) continue;
        for (int x = 0; x < radial; ++x) {
            const double t0 = double(x) / radial * two_pi, t1 = double(x + 1) / radial * two_pi;
            t.tri_dir({0, half * s, 0}, {r * js::sin(t0), half * s, r * js::cos(t0)}, {r * js::sin(t1), half * s, r * js::cos(t1)}, {0, double(s), 0}, col);
        }
    }
}

/// RingGeometry(inner, outer, seg), in the xy plane facing +z.
inline void ring(Tris& t, double inner, double outer, int seg, const Colour& col) {
    const double two_pi = 2 * std::numbers::pi;
    for (int i = 0; i < seg; ++i) {
        const double a0 = double(i) / seg * two_pi, a1 = double(i + 1) / seg * two_pi;
        const Vec3 p0{inner * js::cos(a0), inner * js::sin(a0), 0}, p1{outer * js::cos(a0), outer * js::sin(a0), 0};
        const Vec3 p2{outer * js::cos(a1), outer * js::sin(a1), 0}, p3{inner * js::cos(a1), inner * js::sin(a1), 0};
        t.tri_dir(p0, p1, p2, {0, 0, 1}, col);
        t.tri_dir(p0, p2, p3, {0, 0, 1}, col);
    }
}

/// SphereGeometry(r, ws, hs, 0, 2π, 0, π/2) scaled (1, ys, 1): the top half.
inline void dome(Tris& t, double r, double ys, int ws, int hs, const Colour& col) {
    const double two_pi = 2 * std::numbers::pi, half_pi = std::numbers::pi / 2;
    auto at = [&](int x, int y) {
        const double u = double(x) / ws * two_pi, v = double(y) / hs * half_pi;
        return Vec3{-r * js::cos(u) * js::sin(v), r * js::cos(v) * ys, r * js::sin(u) * js::sin(v)};
    };
    const Vec3 o{0, 0, 0};
    for (int y = 0; y < hs; ++y)
        for (int x = 0; x < ws; ++x) {
            const Vec3 a = at(x, y), b = at(x + 1, y), c = at(x + 1, y + 1), d = at(x, y + 1);
            if (y > 0) t.tri(a, b, c, o, col);
            t.tri(a, c, d, o, col);
        }
}

/// ExtrudeGeometry of a convex shape (x, y) by `depth` along z, centred on z = 0.
inline void extrude(Tris& t, const std::vector<std::array<double, 2>>& pts, double depth, const Colour& col) {
    const size_t n = pts.size();
    double cx = 0, cy = 0;
    for (const auto& q : pts) {
        cx += q[0];
        cy += q[1];
    }
    const Vec3 ref{cx / double(n), cy / double(n), 0};
    const double z0 = -depth / 2, z1 = depth / 2;
    for (size_t i = 1; i + 1 < n; ++i) {
        t.tri_dir({pts[0][0], pts[0][1], z1}, {pts[i][0], pts[i][1], z1}, {pts[i + 1][0], pts[i + 1][1], z1}, {0, 0, 1}, col);
        t.tri_dir({pts[0][0], pts[0][1], z0}, {pts[i][0], pts[i][1], z0}, {pts[i + 1][0], pts[i + 1][1], z0}, {0, 0, -1}, col);
    }
    for (size_t i = 0; i < n; ++i) {
        const auto& a = pts[i];
        const auto& b = pts[(i + 1) % n];
        if (a == b) continue;
        t.quad({a[0], a[1], z0}, {b[0], b[1], z0}, {b[0], b[1], z1}, {a[0], a[1], z1}, ref, col);
    }
}

/// A plane w × h in the xy plane, facing +z (drawn from both sides by its users where the browser's is).
inline void plane(Tris& t, double w, double h, const Colour& col) {
    t.tri_dir({-w / 2, -h / 2, 0}, {w / 2, -h / 2, 0}, {w / 2, h / 2, 0}, {0, 0, 1}, col);
    t.tri_dir({-w / 2, -h / 2, 0}, {w / 2, h / 2, 0}, {-w / 2, h / 2, 0}, {0, 0, 1}, col);
}

/// Appends `t` to `g`, its points through `m`.
inline void emit(machines::Geo& g, const Tris& t, const three::Mat4& m) {
    for (size_t i = 0; i < t.p.size(); ++i) {
        Vec3 v = t.p[i];
        v.apply_matrix4(m);
        g.position.insert(g.position.end(), {float(v.x), float(v.y), float(v.z)});
        g.colour.insert(g.colour.end(), {float(t.c[i].r), float(t.c[i].g), float(t.c[i].b)});
    }
}

/// A recorded shape's triangles, in its kit's frame.
inline void prim(machines::Geo& g, const Prim& p) {
    Tris t;
    // A painted shape's colours go by its points in the local pose (as Kit.add paints before the kit's frame).
    auto painted = [&](std::function<Paint(const Vec3&)> f) -> Colour {
        const three::Mat4 l = p.l;
        return [f, l](double x, double y, double z) {
            Vec3 v{x, y, z};
            return f(v.apply_matrix4(l));
        };
    };
    Colour col = flat(p.col);
    if (p.look == Prim::Plank) {
        const Paint red = p.col;
        col = painted([red](const Vec3& v) { return red.mul(0.9 + js::hash2(js::round((v.x + v.z) * 2.2), 7) * 0.18); });
    } else if (p.look == Prim::SiloBand) {
        const Paint base = p.col;
        col = painted([base](const Vec3& v) { return base.mul(0.92 + std::fmod(js::round(v.y * 1.2), 2.0) * 0.08); });
    }
    switch (p.kind) {
    case Prim::Box: box(t, p.a[0], p.a[1], p.a[2], p.seg, col); break;
    case Prim::Cyl: cylinder(t, p.a[0], p.a[1], p.a[2], p.seg[0], p.seg[1], p.open, col, p.flip); break;
    case Prim::Ring: ring(t, p.a[0], p.a[1], p.seg[0], col); break;
    case Prim::Dome: dome(t, p.a[0], p.a[1], p.seg[0], p.seg[1], col); break;
    case Prim::Extrude: extrude(t, p.pts, p.a[0], col); break;
    case Prim::Plane:
        if (p.look == Prim::FenceMesh) {
            // The welded mesh (fenceMeshTexture, 1 m tiles): bars every 1/8 m up, every 1/4 m across, 2.3 cm thick.
            const Paint wire = 0xc9ccd0;
            const double w = p.a[0], h = p.a[1], k = 0.023;
            for (double x = -w / 2; x <= w / 2 + 1e-9; x += 0.125) {
                Tris b;
                box(b, k, h, k * 0.5, {1, 1, 1}, flat(wire));
                three::Mat4 m;
                m.make_translation(x, 0, 0);
                for (auto& v : b.p) v.apply_matrix4(m);
                t.p.insert(t.p.end(), b.p.begin(), b.p.end());
                t.c.insert(t.c.end(), b.c.begin(), b.c.end());
            }
            for (double y = -h / 2; y <= h / 2 + 1e-9; y += 0.25) {
                Tris b;
                box(b, w, k, k * 0.5, {1, 1, 1}, flat(wire));
                three::Mat4 m;
                m.make_translation(0, y, 0);
                for (auto& v : b.p) v.apply_matrix4(m);
                t.p.insert(t.p.end(), b.p.begin(), b.p.end());
                t.c.insert(t.c.end(), b.c.begin(), b.c.end());
            }
        } else if (p.look == Prim::SignBoard) {
            // signTexture, its lettering as bands: the blue header, the red line, the two black lines.
            const double w = p.a[0], h = p.a[1];
            auto band = [&](double y0, double y1, double x0, double x1, Paint c, double z) {
                Tris b;
                plane(b, (x1 - x0) * w, (y1 - y0) * h, flat(c));
                three::Mat4 m;
                m.make_translation((x0 + x1 - 1) / 2 * w, (1 - (y0 + y1)) / 2 * h, z);
                for (auto& v : b.p) v.apply_matrix4(m);
                t.p.insert(t.p.end(), b.p.begin(), b.p.end());
                t.c.insert(t.c.end(), b.c.begin(), b.c.end());
            };
            band(0, 1, 0, 1, 0xf4f2ea, 0);
            band(0, 70 / 256.0, 0, 1, 0x1f4e8c, 0.002);
            band(26 / 256.0, 52 / 256.0, 0.2, 0.8, 0xffffff, 0.004);
            band(102 / 256.0, 130 / 256.0, 0.12, 0.88, 0xc0392b, 0.002);
            band(156 / 256.0, 178 / 256.0, 0.15, 0.85, 0x222222, 0.002);
            band(196 / 256.0, 218 / 256.0, 0.25, 0.75, 0x222222, 0.002);
        } else plane(t, p.a[0], p.a[1], col);
        break;
    }
    emit(g, t, p.m);
}

inline machines::Geo model(const std::vector<Prim>& parts) {
    machines::Geo g;
    for (const auto& p : parts) prim(g, p);
    return g;
}

// ---------------------------------------------------------------- loose props

inline Paint lerp(Paint a, const Paint& b, double t) {
    a.r += (b.r - a.r) * t;
    a.g += (b.g - a.g) * t;
    a.b += (b.b - a.b) * t;
    return a;
}

inline machines::Geo cone() {
    machines::Geo g;
    const Paint orange = 0xef5a1c, white = 0xf4f4f0, black = 0x222222;
    Tris body;
    cylinder(body, 0.035, 0.16, 0.66, 12, 6, false, [&](double, double y, double) {
        const double yy = y + 0.37;
        return (yy > 0.42 && yy < 0.5) || (yy > 0.56 && yy < 0.62) ? white : orange;
    });
    three::Mat4 m;
    emit(g, body, m.make_translation(0, 0.37, 0));
    Tris base;
    box(base, 0.4, 0.04, 0.4, {1, 1, 1}, flat(black));
    emit(g, base, m.make_translation(0, 0.02, 0));
    return g;
}

inline machines::Geo bale() {
    const Paint straw = 0xd8bd6a, dark = 0xb39a50;
    Tris t;
    cylinder(t, 0.75, 0.75, 1.2, 16, 4, false, [&](double x, double y, double z) {
        const double r = js::hypot({x, z});
        if (std::fabs(y) > 0.59) return lerp(dark, straw, std::fabs(js::sin(r * 9)) * 0.6);
        return lerp(straw, dark, js::hash2(js::round(js::atan2(z, x) * 8), js::round(y * 6)) * 0.4);
    });
    machines::Geo g;
    emit(g, t, three::Mat4{});
    return g;
}

inline machines::Geo barrier() {
    std::vector<std::array<double, 2>> prof;
    for (const auto& q : kit::barrier_points()) prof.push_back(q);
    const Paint a = 0xc9c5bb, b = 0xa9a59b;
    // ExtrudeGeometry along z, then turned a quarter about y: length along x. Colours by the turned points.
    three::Mat4 turn;
    turn.make_rotation_y(std::numbers::pi / 2);
    Tris t;
    extrude(t, prof, 3.0, [&](double x, double y, double z) {
        Vec3 v{x, y, z};
        v.apply_matrix4(turn);
        return lerp(a, b, js::hash2(js::round(v.x * 3), js::round(v.y * 9)) * 0.5);
    });
    machines::Geo g;
    emit(g, t, turn);
    return g;
}

inline machines::Geo block() {
    const Paint a = 0xb1ada4, b = 0x9d998f;
    Tris t;
    box(t, 1.58, 0.78, 0.78, {4, 2, 2}, [&](double x, double y, double z) { return lerp(a, b, js::hash2(js::round(x * 6), js::round(y * 6 + z * 3)) * 0.6); });
    machines::Geo g;
    emit(g, t, three::Mat4{});
    for (double sx : {-0.4, 0.4}) {
        Tris k;
        cylinder(k, 0.17, 0.17, 0.1, 8, 1, false, flat(b));
        three::Mat4 m;
        emit(g, k, m.make_translation(sx, 0.44, 0));
    }
    return g;
}

/// A unit box (the wood fences' posts and rails: scaled and tinted by their instances).
inline machines::Geo unit_box() {
    Tris t;
    box(t, 1, 1, 1, {1, 1, 1}, flat(Paint{}));
    machines::Geo g;
    emit(g, t, three::Mat4{});
    return g;
}

// ---------------------------------------------------------------- crops

/// Plane w × h with (sx, sy) segments, its vertices handed to `bend` before turning: as the corn's leaves.
inline void bent_plane(Tris& t, double w, double h, int sx, int sy, const std::function<Vec3(Vec3)>& bend, const three::Mat4& m, Paint col) {
    auto at = [&](int i, int j) {
        Vec3 v = bend({-w / 2 + w * i / sx, h / 2 - h * j / sy, 0});
        return v.apply_matrix4(m);
    };
    for (int i = 0; i < sx; ++i)
        for (int j = 0; j < sy; ++j) {
            const Vec3 a = at(i, j), b = at(i + 1, j), c = at(i + 1, j + 1), d = at(i, j + 1);
            t.p.insert(t.p.end(), {a, d, b, d, c, b});
            for (int k = 0; k < 6; ++k) t.c.push_back(col);
        }
}

inline machines::Geo corn() {
    machines::Geo g;
    const Paint s0 = 0x7f9a3c, s1 = 0xa7b45a;
    Tris stalk;
    cylinder(stalk, 0.015, 0.03, 1.9, 4, 1, false, [&](double, double y, double) { return lerp(s0, s1, (y + 0.95) / 1.9); });
    three::Mat4 m;
    emit(g, stalk, m.make_translation(0, 0.95, 0));
    for (int i = 0; i < 6; ++i) {
        three::Mat4 rz, ry, tr;
        rz.make_rotation_z(0.5);
        ry.make_rotation_y(i * 2.4);
        tr.make_translation(0, 0.4 + i * 0.22, 0);
        three::Mat4 mm = tr;
        mm.multiply(ry).multiply(rz);
        Tris leaf;
        bent_plane(leaf, 0.7, 0.09, 3, 1, [](Vec3 v) { const double x = v.x + 0.35; return Vec3{x, v.y - x * x * 0.45, v.z}; }, mm, i % 2 ? Paint(0x6d8f35) : Paint(0x83a443));
        emit(g, leaf, three::Mat4{});
    }
    Tris tassel;
    cylinder(tassel, 0, 0.06, 0.3, 4, 1, false, flat(0xc9b565));
    emit(g, tassel, m.make_translation(0, 2.0, 0));
    Tris cob;
    cylinder(cob, 0.04, 0.05, 0.22, 5, 1, false, flat(0xa9b765));
    three::Mat4 rz, tr;
    rz.make_rotation_z(0.4);
    tr.make_translation(0.06, 1.05, 0);
    emit(g, cob, tr.multiply(rz));
    return g;
}

inline machines::Geo wheat() {
    machines::Geo g;
    const Paint s0 = 0xb9a253, s1 = 0xd9c47a, ear = 0xe3c873;
    for (int i = 0; i < 5; ++i) {
        const double a = i * 1.26, tilt = 0.12 + (i % 3) * 0.06;
        three::Mat4 rz, ry, tr;
        rz.make_rotation_z(tilt);
        ry.make_rotation_y(a);
        tr.make_translation(js::cos(a) * 0.04, 0, js::sin(a) * 0.04);
        three::Mat4 m = tr;
        m.multiply(ry).multiply(rz);
        // The stem (two rows, coloured up its height) and the ear.
        for (int j = 0; j < 2; ++j) {
            const double y0 = 0.425 * j, y1 = 0.425 * (j + 1);
            Tris t;
            auto v = [&](double x, double y) { Vec3 p{x, y, 0}; return p.apply_matrix4(m); };
            const Vec3 a0 = v(-0.015, y0), b0 = v(0.015, y0), c0 = v(0.015, y1), d0 = v(-0.015, y1);
            t.p.insert(t.p.end(), {a0, b0, c0, a0, c0, d0});
            for (const double y : {y0, y0, y1, y0, y1, y1}) t.c.push_back(lerp(s0, s1, y));
            emit(g, t, three::Mat4{});
        }
        Tris e;
        three::Mat4 at;
        at.make_translation(0, 0.9, 0);
        bent_plane(e, 0.06, 0.13, 1, 1, [](Vec3 p) { return p; }, three::Mat4(m).multiply(at), ear);
        emit(g, e, three::Mat4{});
    }
    return g;
}

// ---------------------------------------------------------------- the power line

/// The three wires between two poles' insulators: each a sagging line of 12 straight pieces, a thin three-sided tube.
inline machines::Geo span(const std::array<Vec3, 3>& a, const std::array<Vec3, 3>& b) {
    machines::Geo g;
    const Paint wire = 0x2a2a2a;
    for (int w = 0; w < 3; ++w) {
        const double L = a[size_t(w)].distance_to(b[size_t(w)]), sag = 0.012 * L + 0.2;
        std::array<Vec3, 13> c{};
        for (int s = 0; s <= 12; ++s) {
            const double t = s / 12.0;
            c[size_t(s)].lerp_vectors(a[size_t(w)], b[size_t(w)], t);
            c[size_t(s)].y -= sag * 4 * t * (1 - t);
        }
        Tris t;
        for (int s = 0; s < 12; ++s) {
            Vec3 dir = c[size_t(s + 1)];
            dir.sub(c[size_t(s)]).normalize();
            Vec3 side;
            side.cross_vectors(dir, Vec3{0, 1, 0}).normalize();
            Vec3 upv;
            upv.cross_vectors(side, dir);
            std::array<Vec3, 3> o{};
            for (int k = 0; k < 3; ++k) {
                const double an = k * 2 * std::numbers::pi / 3;
                o[size_t(k)] = side;
                o[size_t(k)].multiply_scalar(js::cos(an) * 0.022).add_scaled(upv, js::sin(an) * 0.022);
            }
            for (int k = 0; k < 3; ++k) {
                Vec3 p0 = c[size_t(s)], p1 = c[size_t(s + 1)], p2 = c[size_t(s + 1)], p3 = c[size_t(s)];
                p0.add(o[size_t(k)]);
                p1.add(o[size_t(k)]);
                p2.add(o[size_t((k + 1) % 3)]);
                p3.add(o[size_t((k + 1) % 3)]);
                Vec3 mid = c[size_t(s)];
                mid.add(c[size_t(s + 1)]).multiply_scalar(0.5);
                t.quad(p0, p1, p2, p3, mid, flat(wire));
            }
        }
        emit(g, t, three::Mat4{});
    }
    return g;
}

}  // namespace scenery::props_geo
