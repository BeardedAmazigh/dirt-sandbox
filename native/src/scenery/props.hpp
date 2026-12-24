// What people have built, as bodies: the browser's Props (src/props.ts), step for step. The contractor's yard by the
// start meadow (cabins, containers, toilets, a fuel tank, a light tower, concrete pipes, pallets: all free rigid
// bodies a machine can shove; bays of loose blocks holding real heaps of diggable earth; the perimeter's free-standing
// mesh panels; the sign at the gate; cones and concrete barriers), the farm across the river (barn, silo and
// farmhouse on static colliders; post-and-rail fences round the yard and the fields; round bales), the power line
// along the road, and the road's bridge (its deck and approach slabs are driven on like the ground).
//
// Breakables (a fence bay, the sign, a pole) stand on a sensor until a moving machine runs into them, a moving bucket
// or blade strikes them, a heavy loose body crashes into them, or their ground is dug away or heaped over; then
// their parts become bodies of their own, sent off the way they were hit.
//
// Every builder records what it draws (`Prim`: boxes, cylinders and the few special shapes, in the kit's frame, with
// their paint) beside its colliders, so the renderer can make the meshes; the physics needs only the colliders.
#pragma once

#include "ffi/dirt.hpp"
#include "scenery/boulders.hpp"
#include "machines/geometry.hpp"
#include "scenery/forest.hpp"
#include "scenery/trees.hpp"
#include "sim/three_math.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"
#include "terrain/mapgen.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace scenery {

/// groups.ts GROUPS_EXTRA.terrain and .debris (.prop is PROP_GROUPS, boulders.hpp).
constexpr uint32_t TERRAIN_GROUPS = (1u << 16) | 0xffffu;
constexpr uint32_t DEBRIS_GROUPS = (32u << 16) | (1u | 8u | 32u | 16u);

/// new THREE.Quaternion().setFromEuler(new THREE.Euler(x, y, z, 'YXZ')).
inline three::Quat quat_yxz(double ex, double ey, double ez) {
    const double c1 = js::cos(ex / 2), c2 = js::cos(ey / 2), c3 = js::cos(ez / 2);
    const double s1 = js::sin(ex / 2), s2 = js::sin(ey / 2), s3 = js::sin(ez / 2);
    return {s1 * c2 * c3 + c1 * s2 * s3, c1 * s2 * c3 - s1 * c2 * s3, c1 * c2 * s3 - s1 * s2 * c3, c1 * c2 * c3 + s1 * s2 * s3};
}
/// props.ts local: a pose at (x, y, z) turned by Euler YXZ (rx, ry, rz).
inline three::Mat4 prop_local(double x, double y, double z, double rx = 0, double ry = 0, double rz = 0) {
    three::Mat4 m;
    m.compose(three::Vec3{x, y, z}, quat_yxz(rx, ry, rz), three::Vec3{1, 1, 1});
    return m;
}
/// new THREE.Matrix4().makeRotationY(yaw).setPosition(x, y, z).
inline three::Mat4 rot_y_at(double yaw, double x, double y, double z) {
    three::Mat4 m;
    m.make_rotation_y(yaw);
    m.e[12] = x;
    m.e[13] = y;
    m.e[14] = z;
    return m;
}
inline three::Quat yaw_quat(double yaw) {
    three::Quat q;
    q.set_from_axis_angle(three::Vec3{0, 1, 0}, yaw);
    return q;
}

/// A THREE.Color as props.ts paints with it: linear, from an sRGB hex.
struct Paint {
    double r = 1, g = 1, b = 1;
    Paint() = default;
    Paint(uint32_t hex) {  // NOLINT: as C('#...')
        const machines::Rgb c = machines::hex_colour(hex);
        r = c.r;
        g = c.g;
        b = c.b;
    }
    Paint mul(double s) const {
        Paint p = *this;
        p.r *= s;
        p.g *= s;
        p.b *= s;
        return p;
    }
};

/// One drawn shape in a kit: the geometry three.js makes for it, placed by `m` (the kit's frame times the local pose).
struct Prim {
    enum Kind : uint8_t {
        Box,      // a: w, h, d; seg: width, height, depth segments
        Cyl,      // a: radius top, radius bottom, height; seg[0] radial, seg[1] rows; open; flip (scaled −1 in x)
        Ring,     // a: inner, outer; seg[0]
        Dome,     // a: radius, y scale; seg: width, height segments (the top half of a sphere)
        Extrude,  // pts: the shape; a[0]: depth (centred on z = 0)
        Plane,    // a: w, h (the sign's board, a fence panel's mesh, both textured)
    };
    enum Look : uint8_t { Flat, Plank, SiloBand, SignBoard, FenceMesh };
    Kind kind = Box;
    Look look = Flat;
    std::array<double, 3> a{};
    std::array<int, 3> seg{1, 1, 1};
    bool open = false, flip = false;
    std::vector<std::array<double, 2>> pts;
    Paint col;
    three::Mat4 m;  // the kit's frame times `l`
    three::Mat4 l;  // the local pose (a painted shape's colours go by its points there)
};

/// A collider as props.ts describes it (RAPIER.ColliderDesc), with the JavaScript numbers addMover weighs by.
struct Shape {
    uint32_t kind = DIRT_SHAPE_CUBOID;
    double a = 0, b = 0, c = 0;  // cuboid: half extents; cylinder, cone: half height, radius
    three::Vec3 t;
    three::Quat q;
    bool given_mass = false;
    double mass = 0, density = 1;
    double friction = 0.5, restitution = 0;
    std::vector<float> points;  // convex hull
    static Shape cuboid(double hx, double hy, double hz) { Shape s; s.a = hx; s.b = hy; s.c = hz; return s; }
    static Shape cylinder(double hh, double r) { Shape s; s.kind = DIRT_SHAPE_CYLINDER; s.a = hh; s.b = r; return s; }
    static Shape cone(double hh, double r) { Shape s; s.kind = DIRT_SHAPE_CONE; s.a = hh; s.b = r; return s; }
    Shape& at(double x, double y, double z) { t = {x, y, z}; return *this; }
    Shape& rot(const three::Quat& r) { q = r; return *this; }
    Shape& set_mass(double m) { given_mass = true; mass = m; return *this; }
    Shape& set_density(double d) { given_mass = false; density = d; return *this; }
    Shape& set_friction(double f) { friction = f; return *this; }
    DirtColliderDesc desc(uint32_t groups) const {
        DirtColliderDesc d{};
        d.shape = kind;
        d.half[0] = float(a);
        d.half[1] = float(b);
        d.half[2] = float(c);
        d.position[0] = float(t.x);
        d.position[1] = float(t.y);
        d.position[2] = float(t.z);
        d.rotation[0] = float(q.x);
        d.rotation[1] = float(q.y);
        d.rotation[2] = float(q.z);
        d.rotation[3] = float(q.w);
        d.density = float(density);
        d.friction = float(friction);
        d.restitution = float(restitution);
        d.mass_mode = given_mass ? DIRT_MASS_GIVEN : DIRT_MASS_FROM_DENSITY;
        d.mass = float(mass);
        d.has_groups = 1;
        d.groups = groups;
        d.points = points.empty() ? nullptr : points.data();
        d.npoints = uint32_t(points.size() / 3);
        return d;
    }
};

/// props.ts Kit: coloured shapes in a movable local frame, and the colliders that go with them.
class Kit {
public:
    std::vector<Prim> parts;
    three::Mat4 m;
    /// When set, `solid` records the boxes here (in the kit's frame) instead of making static colliders.
    struct Box { double hx, hy, hz; three::Mat4 m; };
    std::optional<std::vector<Box>> collect;

    Kit(dirt::Physics& phys, DirtBody fixed) : phys_(phys), fixed(fixed) {}

    void push(double x, double y, double z, double yaw = 0) {
        stack_.push_back(m);
        m.multiply(rot_y_at(yaw, x, y, z));
    }
    void pop() {
        m = stack_.back();
        stack_.pop_back();
    }
    void add(Prim p, const three::Mat4& local) {
        p.l = local;
        p.m = m;
        p.m.multiply(local);
        parts.push_back(std::move(p));
    }
    void box(double w, double h, double d, Paint col, double x, double y, double z, double rx = 0, double ry = 0, double rz = 0) {
        Prim p;
        p.a = {w, h, d};
        p.col = col;
        add(std::move(p), prop_local(x, y, z, rx, ry, rz));
    }
    void cyl(double rt, double rb, double h, int seg, Paint col, double x, double y, double z, double rx = 0, double ry = 0, double rz = 0,
             bool open = false) {
        Prim p;
        p.kind = Prim::Cyl;
        p.a = {rt, rb, h};
        p.seg = {seg, 1, 1};
        p.open = open;
        p.col = col;
        add(std::move(p), prop_local(x, y, z, rx, ry, rz));
    }
    /// A static collider box (half extents) at a local position and yaw.
    void solid(double hx, double hy, double hz, double x, double y, double z, double yaw = 0, uint32_t groups = PROP_GROUPS) {
        three::Mat4 w = m;
        w.multiply(rot_y_at(yaw, x, y, z));
        if (collect) {
            collect->push_back({hx, hy, hz, w});
            return;
        }
        three::Vec3 p, s;
        three::Quat q;
        w.decompose(p, q, s);
        Shape c = Shape::cuboid(hx, hy, hz).at(p.x, p.y, p.z).rot(q).set_friction(0.7);
        if (!phys_.add_collider(fixed, c.desc(groups))) throw std::runtime_error("props: a static collider");
    }
    /// World position of a local point.
    three::Vec3 world3(double x, double y, double z) const {
        three::Vec3 v{x, y, z};
        return v.apply_matrix4(m);
    }

private:
    dirt::Physics& phys_;

public:
    const DirtBody fixed;

private:
    std::vector<three::Mat4> stack_;
};

// ---------------------------------------------------------------- yard pieces (props.ts)

namespace kit {
constexpr double PI = std::numbers::pi;
constexpr uint32_t STEEL = 0x3b4652;

inline void office_cabin(Kit& k, Paint col, double door_side = 1) {
    k.box(6.0, 2.5, 2.38, col, 0, 1.3, 0);
    for (double sx : {-1, 1})
        for (double sz : {-1, 1}) k.box(0.16, 2.6, 0.16, STEEL, sx * 2.95, 1.3, sz * 1.14);
    for (double y : {0.09, 2.51})
        for (double sz : {-1, 1}) k.box(6.06, 0.18, 0.14, STEEL, 0, y, sz * 1.15);
    for (double y : {0.09, 2.51})
        for (double sx : {-1, 1}) k.box(0.14, 0.18, 2.44, STEEL, sx * 2.96, y, 0);
    const Paint glass = 0x2c3e50, frame = 0xf2f2f0;
    for (double wx : {-1.9, 1.7}) {
        k.box(1.2, 1.0, 0.06, frame, wx, 1.55, door_side * 1.2);
        k.box(1.06, 0.86, 0.08, glass, wx, 1.55, door_side * 1.2);
    }
    k.box(0.95, 2.05, 0.08, 0x56606b, 0.1, 1.12, door_side * 1.2);
    k.box(0.06, 0.06, 0.06, 0xd8d8d8, 0.45, 1.1, door_side * 1.25);
    for (double wx : {-1.5, 1.5}) k.box(1.06, 0.6, 0.08, glass, wx, 1.75, -door_side * 1.2);
    k.box(0.8, 0.55, 0.35, 0xd9d9d6, -2.0, 2.0, -door_side * 1.38);
    k.box(0.7, 0.04, 0.04, 0x99aaaa, -2.0, 1.82, -door_side * 1.55);
}

inline void shipping_container(Kit& k, Paint col) {
    const Paint dark = col.mul(0.72);
    k.box(6.0, 2.45, 2.36, col, 0, 1.3, 0);
    for (int i = 0; i < 22; ++i) {
        const double x = -2.8 + i * (5.6 / 21);
        for (double sz : {-1, 1}) k.box(0.1, 2.25, 0.05, dark, x, 1.3, sz * 1.2);
    }
    for (int i = 0; i < 9; ++i) k.box(5.9, 0.04, 0.12, dark, 0, 2.55, -1.0 + i * 0.25);
    for (double sx : {-1, 1})
        for (double sz : {-1, 1}) k.box(0.18, 2.6, 0.18, dark, sx * 2.95, 1.3, sz * 1.13);
    for (double y : {0.1, 2.5})
        for (double sz : {-1, 1}) k.box(6.06, 0.2, 0.15, dark, 0, y, sz * 1.15);
    for (double z : {-0.75, -0.3, 0.3, 0.75}) k.box(0.05, 2.3, 0.05, 0x777777, 3.03, 1.3, z);
}

inline void portaloo(Kit& k, Paint col) {
    k.box(1.12, 2.15, 1.12, col, 0, 1.12, 0);
    k.box(1.22, 0.14, 1.22, 0xeeeeec, 0, 2.25, 0);
    k.box(0.85, 1.85, 0.05, col.mul(0.85), 0, 1.05, 0.58);
    k.box(0.12, 0.05, 0.05, 0xdddddd, 0.3, 1.05, 0.62);
    k.cyl(0.05, 0.05, 0.5, 6, 0x444444, -0.35, 2.45, -0.35);
    k.box(1.2, 0.08, 1.2, 0x5a5a5a, 0, 0.04, 0);
}

inline void fuel_tank(Kit& k) {
    k.box(3.6, 0.55, 1.8, 0x5b6b55, 0, 0.28, 0);
    k.cyl(0.78, 0.78, 3.2, 16, 0x3f6b45, 0, 1.35, 0, 0, 0, PI / 2);
    for (double sx : {-1, 1}) k.cyl(0.8, 0.8, 0.08, 16, 0x2f5235, sx * 1.6, 1.35, 0, 0, 0, PI / 2);
    for (double sx : {-1, 1}) k.box(0.2, 0.6, 1.4, 0x59615a, sx * 1.0, 0.75, 0);
    k.box(0.7, 1.0, 0.5, 0xd9d6cc, 1.3, 1.05, 1.15);
    k.cyl(0.03, 0.03, 1.4, 6, 0x222222, 1.3, 0.8, 1.45, PI / 2.4, 0, 0);
    k.cyl(0.18, 0.18, 0.2, 10, 0x2f5235, -0.6, 2.18, 0);
}

inline void light_tower(Kit& k) {
    k.box(2.6, 0.9, 1.3, 0xe0b52a, 0, 1.0, 0);
    k.box(2.6, 0.12, 1.36, 0x333333, 0, 0.55, 0);
    for (double sz : {-1, 1}) k.cyl(0.34, 0.34, 0.2, 12, 0x222222, 0, 0.34, sz * 0.75, PI / 2, 0, 0);
    k.box(1.4, 0.08, 0.08, 0x555555, 1.9, 0.5, 0);
    for (double sx : {-1, 1})
        for (double sz : {-1, 1}) {
            k.box(0.08, 0.08, 1.0, 0xe0b52a, sx * 1.1, 0.6, sz * 1.1);
            k.box(0.12, 0.6, 0.12, 0x666666, sx * 1.1, 0.3, sz * 1.6);
        }
    k.cyl(0.08, 0.12, 7.5, 8, 0x9aa0a6, -0.6, 5.2, 0);
    k.box(0.2, 0.2, 2.0, 0x555555, -0.6, 8.9, 0);
    for (double z : {-0.7, -0.25, 0.25, 0.7}) k.box(0.3, 0.38, 0.38, 0xf5f5f0, -0.5, 8.9, z, 0, 0, -0.35);
}

inline void pipe(Kit& k, double x, double y, double z, double len, double r) {
    const double inner = r * 0.82;
    const Paint conc = 0xb6b1a6;
    k.cyl(r, r, len, 18, conc, x, y, z, 0, 0, PI / 2, true);
    Prim in;
    in.kind = Prim::Cyl;
    in.a = {inner, inner, len};
    in.seg = {18, 1, 1};
    in.open = true;
    in.flip = true;
    in.col = 0x8f8a80;
    k.add(in, prop_local(x, y, z, 0, 0, PI / 2));
    for (double sx : {-1, 1}) {
        Prim ring;
        ring.kind = Prim::Ring;
        ring.a = {inner, r, 0};
        ring.seg = {18, 1, 1};
        ring.col = conc;
        k.add(ring, prop_local(x + sx * len / 2, y, z, 0, sx * PI / 2, 0));
    }
}

inline void pallet(Kit& k, double x, double z, Paint load, double h, double yaw = 0) {
    k.push(x, 0, z, yaw);
    k.box(1.2, 0.14, 1.0, 0xa07a4a, 0, 0.07, 0);
    k.box(1.1, h, 0.95, load, 0, 0.14 + h / 2, 0);
    for (int i = 1; i < js::round(h / 0.2); ++i) k.box(1.12, 0.012, 0.97, load.mul(0.8), 0, 0.14 + i * 0.2, 0);
    k.solid(0.6, (h + 0.14) / 2, 0.5, 0, (h + 0.14) / 2, 0);
    k.pop();
}

// ---------------------------------------------------------------- farm pieces

inline Prim extrude(std::vector<std::array<double, 2>> pts, double depth, Paint col) {
    Prim p;
    p.kind = Prim::Extrude;
    p.pts = std::move(pts);
    p.a = {depth, 0, 0};
    p.col = col;
    return p;
}
inline Prim gable_wall(double w, double h0, double h1, double t, Paint col) {
    return extrude({{-w / 2, 0}, {w / 2, 0}, {w / 2, h0}, {0, h1}, {-w / 2, h0}}, t, col);
}
inline Prim gambrel_wall(const std::vector<std::array<double, 2>>& pts, double t, Paint col) {
    std::vector<std::array<double, 2>> s{{pts[0][0], 0}};
    for (const auto& p : pts) s.push_back(p);
    s.push_back({pts.back()[0], 0});
    return extrude(std::move(s), t, col);
}

/// Roof panels along a profile (x, y) extruded along z for `len`.
inline void roof_panels(Kit& k, const std::vector<std::array<double, 2>>& pts, double len, Paint col, double t = 0.16) {
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        const double x0 = pts[i][0], y0 = pts[i][1], x1 = pts[i + 1][0], y1 = pts[i + 1][1];
        const double L = js::hypot({x1 - x0, y1 - y0}), a = js::atan2(y1 - y0, x1 - x0);
        const double nx = -js::sin(a), ny = js::cos(a);
        k.box(L + 0.12, t, len, col, (x0 + x1) / 2 + nx * t / 2, (y0 + y1) / 2 + ny * t / 2, 0, 0, 0, a);
    }
}

inline void barn(Kit& k) {
    const double W = 11, L = 16, H = 4.4;
    const Paint red = 0x9e3426, trim = 0xf1ede4;
    {
        Prim walls;
        walls.a = {W, H, L};
        walls.seg = {22, 1, 32};
        walls.look = Prim::Plank;
        walls.col = red;
        k.add(walls, prop_local(0, H / 2, 0));
    }
    const std::vector<std::array<double, 2>> prof{{-W / 2 - 0.35, H - 0.1}, {-W / 2 + 1.6, H + 2.5}, {0, H + 4.2}, {W / 2 - 1.6, H + 2.5}, {W / 2 + 0.35, H - 0.1}};
    for (double sz : {-1, 1}) {
        std::vector<std::array<double, 2>> p94;
        for (const auto& p : prof) p94.push_back({p[0] * 0.94, p[1]});
        k.add(gambrel_wall(p94, 0.2, red), prop_local(0, 0, sz * (L / 2 - 0.1)));
    }
    roof_panels(k, prof, L + 0.8, 0x4b4f54);
    for (double sx : {-1, 1})
        for (double sz : {-1, 1}) k.box(0.22, H, 0.22, trim, sx * (W / 2 + 0.02), H / 2, sz * (L / 2 + 0.02));
    for (double sx : {-1, 1}) {
        const double cx = sx * 1.25;
        k.box(2.4, 3.6, 0.1, 0x8c2d21, cx, 1.8, -L / 2 - 0.06);
        k.box(2.4, 0.16, 0.14, trim, cx, 0.1, -L / 2 - 0.1);
        k.box(2.4, 0.16, 0.14, trim, cx, 3.52, -L / 2 - 0.1);
        k.box(0.16, 3.6, 0.14, trim, cx - 1.12, 1.8, -L / 2 - 0.1);
        k.box(0.16, 3.6, 0.14, trim, cx + 1.12, 1.8, -L / 2 - 0.1);
        const double diag = js::hypot({2.2, 3.4}), ang = js::atan2(3.4, 2.2);
        k.box(diag, 0.14, 0.12, trim, cx, 1.8, -L / 2 - 0.12, 0, 0, ang);
        k.box(diag, 0.14, 0.12, trim, cx, 1.8, -L / 2 - 0.12, 0, 0, -ang);
    }
    k.box(2.0, 1.6, 0.1, 0x8c2d21, 0, H + 1.5, -L / 2 - 0.02);
    k.box(2.2, 0.14, 0.14, trim, 0, H + 2.35, -L / 2 - 0.05);
    k.box(2.2, 0.14, 0.14, trim, 0, H + 0.65, -L / 2 - 0.05);
    k.box(0.2, 0.2, 1.2, 0x555555, 0, H + 2.7, -L / 2 - 0.6);
    for (double sx : {-1, 1})
        for (double z : {-4, 0, 4}) {
            k.box(0.06, 0.9, 1.0, trim, sx * (W / 2 + 0.03), 2.6, z);
            k.box(0.07, 0.75, 0.85, 0x2d3640, sx * (W / 2 + 0.04), 2.6, z);
        }
    k.solid(W / 2, H / 2 + 1.5, L / 2, 0, H / 2 + 1.5, 0);
}

inline void silo(Kit& k) {
    const double R = 2.3, H = 11.5;
    {
        Prim wall;
        wall.kind = Prim::Cyl;
        wall.a = {R, R, H};
        wall.seg = {20, 8, 1};
        wall.open = true;
        wall.look = Prim::SiloBand;
        wall.col = 0xb9bdbf;
        k.add(wall, prop_local(0, H / 2, 0));
        Prim dome;
        dome.kind = Prim::Dome;
        dome.a = {R * 1.02, 0.55, 0};
        dome.seg = {20, 6, 1};
        dome.col = 0xd4d7d9;
        k.add(dome, prop_local(0, H, 0));
    }
    for (double y = 1.4; y < H; y += 2.2) k.cyl(R + 0.05, R + 0.05, 0.12, 20, 0x8e9396, 0, y, 0, 0, 0, 0, true);
    k.box(0.5, H, 0.06, 0x666666, 0, H / 2, R + 0.12);
    for (double y = 0.4; y < H; y += 0.5) k.box(0.5, 0.04, 0.12, 0x888888, 0, y, R + 0.18);
    k.cyl(R + 0.3, R + 0.3, 0.3, 20, 0x9b968c, 0, 0.15, 0);
    k.solid(R * 0.72, H / 2, R * 0.72, 0, H / 2, 0);
    k.solid(R * 0.72, H / 2, R * 0.72, 0, H / 2, 0, PI / 4);
}

inline void farmhouse(Kit& k) {
    const double W = 10, D = 7.5, H = 5.6;
    const Paint wall = 0xe6dbc2, trim = 0xfbfaf5, roof = 0x3e434a;
    k.box(W, H, D, wall, 0, H / 2, 0);
    k.box(W + 0.1, 0.4, D + 0.1, 0x9a8f80, 0, 0.2, 0);
    const double rise = 3.0;
    for (double sx : {-1, 1}) k.add(gable_wall(D, H, H + rise, 0.2, wall), prop_local(sx * (W / 2 - 0.1), 0, 0, 0, PI / 2, 0));
    k.push(0, 0, 0, PI / 2);
    roof_panels(k, {{-D / 2 - 0.5, H - 0.35}, {0, H + rise}, {D / 2 + 0.5, H - 0.35}}, W + 0.9, roof, 0.18);
    k.pop();
    k.box(0.9, 2.4, 0.9, 0x8a4a3a, W / 2 - 2.0, H + rise - 0.2, 1.0);
    k.box(1.05, 0.16, 1.05, 0x6b3a2e, W / 2 - 2.0, H + rise + 1.0, 1.0);
    const Paint glass = 0x33424f;
    for (double side : {-1, 1})
        for (double fl : {1.6, 4.2})
            for (double wx : {-3.4, -1.3, 1.6, 3.6}) {
                if (side == -1 && fl < 2 && std::fabs(wx + 1.3) < 0.1) continue;
                k.box(1.1, 1.35, 0.08, trim, wx, fl, side * (D / 2 + 0.02));
                k.box(0.92, 1.17, 0.1, glass, wx, fl, side * (D / 2 + 0.03));
                k.box(0.04, 1.17, 0.12, trim, wx, fl, side * (D / 2 + 0.04));
                k.box(0.35, 1.4, 0.06, 0x3f5e4a, wx - 0.75, fl, side * (D / 2 + 0.05));
                k.box(0.35, 1.4, 0.06, 0x3f5e4a, wx + 0.75, fl, side * (D / 2 + 0.05));
            }
    k.box(1.2, 2.3, 0.1, 0x6a3d2a, -1.3, 1.35, -D / 2 - 0.03);
    k.box(4.4, 0.25, 2.0, 0x9b8a74, -1.3, 0.3, -D / 2 - 1.0);
    for (double px : {-3.3, 0.7}) k.box(0.16, 2.5, 0.16, trim, px, 1.6, -D / 2 - 1.85);
    k.box(4.8, 0.14, 2.4, roof, -1.3, 2.95, -D / 2 - 1.05, -0.18, 0, 0);
    k.solid(W / 2, H / 2, D / 2, 0, H / 2, 0);
}

// ---------------------------------------------------------------- the hangar (the game's own)

/// A digit in painted strokes, h high and centred on (x, y), read from +z.
inline void digit(Kit& k, int n, double x, double y, double z, double h, Paint col) {
    //  strokes: top, upper right, lower right, bottom, lower left, upper left, middle
    static constexpr uint8_t on[10] = {0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f};
    const double w = h * 0.52, t = h * 0.15;
    const double at[7][4] = {{0, h / 2 - t / 2, w, t},          {w / 2 - t / 2, h / 4, t, h / 2},   {w / 2 - t / 2, -h / 4, t, h / 2}, {0, -h / 2 + t / 2, w, t},
                             {-w / 2 + t / 2, -h / 4, t, h / 2}, {-w / 2 + t / 2, h / 4, t, h / 2}, {0, 0, w, t}};
    for (int s = 0; s < 7; ++s)
        if (on[n] >> s & 1) k.box(at[s][2], at[s][3], 0.03, col, x + at[s][0], y + at[s][1], z);
}

/// The hangar on its pad (mapgen::HangarSite, `y0` the pad's height): corrugated steel on a concrete plinth, a roller door
/// before each machine's spot with its number over it, a canopy on struts, lamps, posts between the doors, windows under
/// the eaves, a ridged roof. Drawn in the world's frame; its walls, canopy and posts are solid.
inline void hangar(Kit& k, double y0) {
    using H = mapgen::HangarSite;
    const double x0 = H::X0, x1 = H::X0 + H::BAYS * H::BAY, W = x1 - x0, cx = (x0 + x1) / 2, D = H::DOORS - H::BACK, cz = (H::DOORS + H::BACK) / 2;
    const double zf = H::DOORS, E = H::EAVES, rise = H::RIDGE - H::EAVES;
    const Paint wall = 0x9aa1a6, rib = 0x858c92, trim = 0x4a5259, door = 0xc4c9cb, slat = 0xaab0b3, glass = 0x2b3a47, pane = 0x6f8797, white = 0xf1f2ef,
                yellow = 0xe8b21e, black = 0x26282a, concrete = 0x9d9a93, steel = 0x59626a, lamp = 0xfff1c4;
    k.push(0, y0, 0);
    // The plinth, the back and side walls with their ribs.
    k.box(W + 0.5, 0.9, D + 0.5, concrete, cx, -0.15, cz);
    k.box(W, E, 0.2, wall, cx, E / 2, H::BACK + 0.1);
    for (double x = x0 + 0.35; x < x1; x += 0.7) k.box(0.22, E - 0.3, 0.1, rib, x, E / 2 + 0.15, H::BACK - 0.03);
    for (double s : {-1.0, 1.0}) {
        const double x = s < 0 ? x0 : x1;
        k.box(0.2, E, D, wall, x - s * 0.1, E / 2, cz);
        for (double z = H::BACK + 0.35; z < zf; z += 0.7) k.box(0.1, E - 0.3, 0.22, rib, x + s * 0.03, E / 2 + 0.15, z);
        k.add(gable_wall(D, 0.02, rise, 0.2, wall), prop_local(x - s * 0.1, E, cz, 0, PI / 2, 0));
        // A side door and its lamp.
        k.box(0.12, 2.2, 1.1, 0x4c6a80, x + s * 0.1, 1.4, cz + 5);
        k.box(0.14, 0.5, 0.6, glass, x + s * 0.11, 1.9, cz + 5);
        k.box(0.3, 0.16, 0.4, lamp, x + s * 0.2, 2.9, cz + 5);
        // Louvres in the gable.
        for (int i = 0; i < 6; ++i) k.box(0.1, 0.1, 2.4, steel, x + s * 0.08, E + 0.35 + i * 0.2, cz);
    }
    // The front: over the doors, then the doors with the wall standing between them.
    constexpr double DW = 5.5, DH = 5.4;
    k.box(W, E - 7.0, 0.2, wall, cx, (E + 7.0) / 2, zf - 0.1);
    for (double x = x0 + 0.35; x < x1; x += 0.7) k.box(0.22, 1.2, 0.08, rib, x, 7.75, zf + 0.02);
    for (int i = 0; i < H::SPOTS; ++i) {
        const double b = H::width(i), x = H::x(i), dw = b - (H::BAY - DW), dh = i == H::WIDE ? 6.3 : DH, top = 7.0;
        // Beside and over the door.
        for (double s : {-1.0, 1.0}) {
            k.box((b - dw) / 2, top, 0.2, wall, x + s * (dw / 2 + (b - dw) / 4), top / 2, zf - 0.1);
            for (double o : {0.2, 0.55}) k.box(0.14, top - 0.4, 0.08, rib, x + s * (dw / 2 + o), top / 2 + 0.2, zf + 0.02);
            k.box(0.16, dh + 0.1, 0.24, trim, x + s * (dw / 2), dh / 2, zf + 0.02);
        }
        if (top - dh > 0.05) k.box(dw, top - dh, 0.2, wall, x, (top + dh) / 2, zf - 0.1);
        k.box(dw + 0.32, 0.22, 0.34, trim, x, dh + 0.08, zf + 0.05);
        // The door: slats, a strip of windows, a rubber foot.
        k.box(dw, dh, 0.12, door, x, dh / 2, zf - 0.12);
        for (double y = 0.45; y < dh - 0.1; y += 0.36) k.box(dw - 0.1, 0.05, 0.05, slat, x, y, zf - 0.04);
        const int panes = i == H::WIDE ? 10 : 4;
        for (int p = 0; p < panes; ++p) {
            const double px = x + (p + 0.5 - panes / 2.0) * (dw - 0.5) / panes;
            k.box((dw - 0.5) / panes - 0.16, 0.7, 0.07, trim, px, 2.25, zf - 0.04);
            k.box((dw - 0.5) / panes - 0.3, 0.56, 0.08, glass, px, 2.25, zf - 0.03);
        }
        k.box(dw, 0.16, 0.16, black, x, 0.38, zf - 0.08);
        // Its number on a dark plate.
        const double ny = i == H::WIDE ? 6.82 : 6.25;
        const double nh = i == H::WIDE ? 0.5 : 0.75;
        k.box(nh * 1.9, nh * 1.35, 0.06, trim, x, ny, zf + 0.06);
        digit(k, (i + 1) / 10, x - nh * 0.38, ny, zf + 0.1, nh, white);
        digit(k, (i + 1) % 10, x + nh * 0.38, ny, zf + 0.1, nh, white);
        // Windows under the eaves.
        const int lights = i == H::WIDE ? 6 : 3;
        for (int p = 0; p < lights; ++p) {
            const double px = x + (p + 0.5 - lights / 2.0) * (b - 0.6) / lights;
            k.box((b - 0.6) / lights - 0.2, 1.3, 0.08, trim, px, 9.35, zf + 0.02);
            k.box((b - 0.6) / lights - 0.36, 1.12, 0.1, pane, px, 9.35, zf + 0.03);
            k.box(0.05, 1.12, 0.12, trim, px, 9.35, zf + 0.04);
        }
    }
    // The canopy, over the doors on struts from the wall, lamps under it, and posts before the walls between the doors.
    constexpr double CD = 5, CY = 8.15;
    k.box(W + 0.6, 0.16, CD, 0x7b8389, cx, CY + 0.32, zf + CD / 2, 0.05, 0, 0);
    k.box(W + 0.6, 0.42, 0.14, trim, cx, CY + 0.14, zf + CD);
    k.box(W + 0.6, 0.12, 0.16, yellow, cx, CY - 0.02, zf + CD + 0.01);
    k.solid(W / 2 + 0.3, 0.2, CD / 2, cx, CY + 0.25, zf + CD / 2);
    double edge = x0;
    for (int i = 0; i <= H::SPOTS; ++i) {
        const double x = i == 0 ? x0 + 0.3 : i == H::SPOTS ? x1 - 0.3 : edge;
        if (i < H::SPOTS) edge += H::width(i);
        const double run = CD - 0.5, drop = 1.9, len = js::hypot({run, drop});
        k.box(0.16, 0.24, CD - 0.1, steel, x, CY + 0.12, zf + CD / 2, 0.05, 0, 0);
        k.box(0.14, 0.18, len, steel, x, CY - drop / 2, zf + 0.1 + run / 2, -js::atan2(drop, run), 0, 0);
        k.box(0.3, 0.7, 0.2, trim, x, CY - drop, zf + 0.1);
        k.box(0.34, 0.14, 0.5, trim, x, 5.75, zf + 0.35);
        k.box(0.26, 0.06, 0.4, lamp, x, 5.66, zf + 0.37);
        for (double dx : {-0.38, 0.38}) {
            const double px = i == 0 ? x0 + 0.38 + dx * 0.6 : i == H::SPOTS ? x1 - 0.38 + dx * 0.6 : x + dx;
            k.cyl(0.11, 0.11, 1.15, 8, yellow, px, 0.58, zf + 0.95);
            k.cyl(0.115, 0.115, 0.16, 8, black, px, 0.85, zf + 0.95);
            k.solid(0.11, 0.58, 0.11, px, 0.58, zf + 0.95);
        }
    }
    // The roof: two slopes with standing seams, a ridge cap, ventilators; the gutter along the front.
    k.push(cx, 0, cz, PI / 2);
    roof_panels(k, {{-D / 2 - 0.5, E - 0.1}, {0, E + rise}, {D / 2 + 0.5, E - 0.1}}, W + 0.9, 0x6b747b, 0.18);
    k.pop();
    const double half = D / 2 + 0.5, slope = js::atan2(rise + 0.1, half), sl = js::hypot({half, rise + 0.1});
    for (double x = x0; x <= x1 + 0.01; x += 1.75)
        for (double s : {-1.0, 1.0}) k.box(0.08, 0.1, sl, 0x5b646b, x, E + rise / 2 + 0.17, cz + s * half / 2, s * slope, 0, 0);
    k.box(W + 1.0, 0.14, 0.9, trim, cx, E + rise + 0.2, cz);
    for (int i = 0; i < 6; ++i) {
        const double x = x0 + (i + 0.5) * W / 6;
        k.cyl(0.5, 0.5, 0.7, 12, 0xb6bcc0, x, E + rise + 0.55, cz);
        k.cyl(0.25, 0.68, 0.32, 12, 0x8f979c, x, E + rise + 1.05, cz);
    }
    k.box(W + 0.9, 0.2, 0.2, steel, cx, E - 0.18, zf + 0.42);
    for (double x : {x0 + 0.1, x1 - 0.1}) k.cyl(0.08, 0.08, E - 0.3, 8, steel, x, E / 2, zf + 0.2);
    // Floodlights at the apron's corners.
    for (double s : {-1.0, 1.0}) {
        const double x = H::CX + s * (H::HX - 1.2), z = H::CZ + H::HZ - 1.2;
        k.box(1.0, 0.9, 1.0, concrete, x, 0.2, z);
        k.cyl(0.11, 0.17, 11, 8, steel, x, 5.8, z);
        k.box(1.9, 0.14, 0.14, steel, x, 11.2, z);
        for (double o : {-0.62, 0.0, 0.62}) {
            k.box(0.5, 0.42, 0.26, trim, x + o, 11.45, z - 0.12, 0.45, 0, 0);
            k.box(0.42, 0.34, 0.05, lamp, x + o, 11.39, z - 0.26, 0.45, 0, 0);
        }
        k.solid(0.5, 0.5, 0.5, x, 0.4, z);
        k.solid(0.17, 5.5, 0.17, x, 5.8, z);
    }
    k.solid(W / 2, E / 2 + 0.6, D / 2, cx, E / 2 + 0.6, cz);
    k.pop();
}

/// Jersey barrier: 3 m long, profile in the (z, y) plane.
inline const std::array<std::array<double, 2>, 8>& barrier_points() {
    static const std::array<std::array<double, 2>, 8> prof{{{-0.3, 0}, {0.3, 0}, {0.3, 0.08}, {0.18, 0.33}, {0.08, 0.81}, {-0.08, 0.81}, {-0.18, 0.33}, {-0.3, 0.08}}};
    return prof;
}
}  // namespace kit

class Props {
public:
    enum class LooseKind : uint8_t { Block, Cone, Barrier, Bale };
    struct Loose { DirtBody body; LooseKind kind; };
    /// A rigid object that starts free: shoved, tipped and stacked by the machines. `model` indexes `models`.
    struct Mover { DirtBody body; int model; };
    /// One piece of something breakable, drawn by an instanced box (slot ≥ 0) or a model of its own.
    struct Part {
        int slot = -1;
        int model = -1;
        three::Mat4 pose;  // in the world
        three::Vec3 size{1, 1, 1};
        std::vector<Shape> colliders;
    };
    /// Something anchored in the ground (a fence bay, a pole, the sign) until it is hit hard enough.
    struct Breakable {
        double x = 0, z = 0, base = 0, height = 0, r = 0;
        std::vector<three::Vec3> probes;
        DirtCollider sensor = DIRT_NONE;
        std::vector<Part> parts;
        bool broken = false;
        bool topple = false;
        int pole = -1;  // a power-line pole: its spans go when it does
    };
    struct Debris { DirtBody body; int breakable; int part; };
    /// An instanced box (the wood fences' posts and rails): its pose and size, its colour.
    struct BoxInstance { three::Mat4 pose; three::Vec3 size; Paint col; };

    std::vector<Loose> loose;
    std::vector<Mover> movers;
    std::vector<Breakable> breakables;
    std::vector<Debris> debris;
    std::vector<BoxInstance> boxes;
    /// The movers' and breakables' models, in their own frames; the fixed buildings and the bridge, in the world.
    std::vector<std::vector<Prim>> models;
    std::vector<Prim> fixed_parts;
    /// The power line: each pole's three insulator tips (world), and whether each span still hangs.
    std::vector<std::array<three::Vec3, 3>> tips;
    std::vector<bool> span_up;
    /// What hangs from the cranes' hooks now (settle leaves it alone).
    std::vector<DirtBody> hanging;
    /// Pieces broken so far.
    int broken = 0;

    /// The Props constructor's physics, on `terrain` (which it heaps earth onto: the yard's bays).
    template <class T>
    Props(dirt::Physics& phys, T& terrain) : phys_(phys) {
        using namespace kit;
        DirtBodyDesc fd{DIRT_BODY_FIXED, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        fixed_ = must(phys_.add_body(fd));
        Kit k(phys_, fixed_);
        auto ground = [&terrain](double x, double z) { return terrain.height_at(x, z); };
        const mapgen::Pad* yard = nullptr;
        const mapgen::Pad* farm = nullptr;
        for (const auto& p : mapgen::pads()) {
            if (p.kind == mapgen::Pad::Yard && !yard) yard = &p;
            if (p.kind == mapgen::Pad::Farm && !farm) farm = &p;
        }
        if (!yard || !farm) throw std::runtime_error("props: the map has no yard or farm");

        // ---- Contractor's yard: everything in it stands free and can be shoved.
        {
            const double cx = yard->cx, cz = yard->cz, hx = yard->hx, hz = yard->hz;
            const double y0 = ground(cx, cz);
            auto at = [&](double lx, double ly, double lz) { return three::Vec3{cx + lx, y0 + ly + 0.02, cz + lz}; };
            auto box = [](double hx_, double hy, double hz_, double y) { return [=](Kit& k2) { k2.solid(hx_, hy, hz_, 0, y, 0); }; };
            auto cabin = [&](uint32_t col) { return [=](Kit& k2) { office_cabin(k2, col); box(3.03, 1.3, 1.22, 1.3)(k2); }; };
            movable(cabin(0xe8e5da), 3500, at(-hx + 4.5, 0, -hz + 3.2), 0);
            movable(cabin(0xe8e5da), 3500, at(-hx + 4.5, 2.62, -hz + 3.2), 0);
            movable(cabin(0xdfe6ea), 3500, at(-hx + 11.2, 0, -hz + 3.2), 0);
            movable(
                [](Kit& k2) {
                    for (int i = 0; i < 13; ++i) k2.box(1.0, 0.06, 0.3, 0x5c6670, -i * 0.27, 0.2 * (i + 1), 0);
                    k2.box(1.6, 0.08, 1.3, 0x5c6670, -3.9, 2.62, -0.25);
                    const double len = js::hypot({3.6, 2.6}), a = js::atan2(2.6, 3.6);
                    for (double dz : {-0.5, 0.5}) {
                        k2.box(len, 0.06, 0.05, 0xf2c230, -1.75, 1.95, dz, 0, 0, -a);
                        k2.box(0.05, 1.0, 0.05, 0xf2c230, 0, 0.7, dz);
                        k2.box(0.1, 2.6, 0.1, 0x5c6670, -3.4, 1.3, dz * 0.9);
                    }
                    k2.box(1.6, 0.05, 0.05, 0xf2c230, -3.9, 3.6, 0.4);
                    k2.solid(1.9, 0.75, 0.48, -1.8, 0.75, 0);
                    k2.solid(0.7, 1.3, 0.48, -3.9, 1.3, 0);
                },
                450, at(-hx + 9.2, 0, -hz + 5.05), 0);
            auto cont = [&](uint32_t col) { return [=](Kit& k2) { shipping_container(k2, col); box(3.03, 1.3, 1.22, 1.3)(k2); }; };
            movable(cont(0x9a3d2b), 3800, at(1.5, 0, hz - 2.2), 0);
            movable(cont(0x3d6a52), 3800, at(8.5, 0, hz - 2.2), 0);
            const uint32_t loo[3] = {0x2f6fb3, 0x2f6fb3, 0x3f8d4a};
            for (int i = 0; i < 3; ++i) {
                const uint32_t col = loo[i];
                movable([col](Kit& k2) { portaloo(k2, col); k2.solid(0.56, 1.12, 0.56, 0, 1.13, 0); }, 90, at(-hx + 15.5 + i * 1.3, 0, -hz + 1.6), 0);
            }
            movable([](Kit& k2) { fuel_tank(k2); k2.solid(1.8, 0.28, 0.9, 0, 0.28, 0); k2.solid(1.6, 0.78, 0.78, 0, 1.35, 0); }, 2500, at(hx - 4.5, 0, -hz + 2.6), 0);
            movable([](Kit& k2) { light_tower(k2); k2.solid(1.3, 0.72, 0.7, 0, 0.72, 0); k2.solid(0.12, 3.8, 0.12, -0.6, 5.2, 0); }, 1100, at(hx - 3.5, 0, hz - 5.5), -0.4);
            const double pipes[4][3] = {{-3, 0.66, 0.66}, {-3, 0.66, 2.34}, {-3, 1.83, 1.5}, {0, 0.66, 1.5}};
            for (const auto& pp : pipes) {
                three::Quat q;
                q.set_from_axis_angle(three::Vec3{0, 0, 1}, PI / 2);
                movable([](Kit& k2) { pipe(k2, 0, 0, 0, 2.5, 0.65); }, 2700, at(pp[0], pp[1], pp[2]), 0, std::vector<Shape>{Shape::cylinder(1.25, 0.65).rot(q)}, 0.6);
                // Pipes in a yard are chocked: they roll only when really shoved.
                must(phys_.set_damping(movers.back().body, 0.05f, 2.5f));
            }
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 2; ++j)
                    movable([](Kit& k2) { pallet(k2, 0, 0, 0x9e9b95, 0.8); }, 1200, at(-8 + i * 1.5, 0, 3.2 + j * 1.3), js::hash2(i, j) * 0.1);
            movable([](Kit& k2) { pallet(k2, 0, 0, 0xb5683e, 0.9); }, 1300, at(-12.5, 0, 3.2), 0);
            movable([](Kit& k2) { pallet(k2, 0, 0, 0xb5683e, 0.6); }, 900, at(-12.5, 0, 4.5), 0);
            for (double bx : {-hx + 3.8, -hx + 10.4}) bay(cx + bx, y0, cz + hz - 3.2, 6.2, 5.2);
            deposit_heap(terrain, cx - hx + 3.8, cz + hz - 3.9, 2.0, 1.4);
            deposit_heap(terrain, cx - hx + 10.4, cz + hz - 3.9, 2.0, 1.2);
            const double runs[5][4] = {
                {-hx + 0.4, -hz + 0.4, hx - 0.4, -hz + 0.4}, {hx - 0.4, -hz + 0.4, hx - 0.4, -4.5},
                {hx - 0.4, 4.5, hx - 0.4, hz - 0.4},         {hx - 0.4, hz - 0.4, -hx + 0.4, hz - 0.4},
                {-hx + 0.4, hz - 0.4, -hx + 0.4, -hz + 0.4},
            };
            for (const auto& r : runs) {
                const double ax = r[0], az = r[1], bx = r[2], bz = r[3];
                const double L = js::hypot({bx - ax, bz - az}), n = three::jmax(1, js::round(L / 3.45));
                const double yaw = js::atan2(-(bz - az), bx - ax), seg = L / n;
                for (int i = 0; i < n; ++i) {
                    const double t = (i + 0.5) / n, x = cx + ax + (bx - ax) * t, z = cz + az + (bz - az) * t;
                    fence_panel(x, ground(x, z) + 0.01, z, yaw, seg);
                }
            }
            sign(terrain, cx + hx - 1.6, cz - 6.6, PI / 2);
            for (int i = 0; i < 4; ++i)
                for (double sz : {-1, 1}) add_cone(terrain, cx + hx - 1.4 - i * 1.6, cz + sz * 5.3);
            for (int i = 0; i < 6; ++i) add_cone(terrain, cx - 4 + i * 1.6, cz - 3.5);
            for (int i = 0; i < 5; ++i) add_barrier(terrain, cx - 3 + i * 3.1, cz + 7, 0);
        }

        // ---- Farm: buildings on foundations; fences in the ground break when hit.
        {
            const double cx = farm->cx, cz = farm->cz, hx = farm->hx, hz = farm->hz;
            const double y0 = ground(cx, cz);
            k.push(cx + 8, y0, cz + 2);
            barn(k);
            k.pop();
            k.push(cx + hx - 3.5, y0, cz + hz - 3.5);
            silo(k);
            k.pop();
            k.push(cx - hx + 6.5, y0, cz + 2.5);
            farmhouse(k);
            k.pop();
            auto fence = [&](double ax, double az, double bx, double bz) { wood_fence(terrain, ax, az, bx, bz); };
            fence(cx - hx, cz - hz + 2, cx - hx, cz + hz);
            fence(cx - hx, cz + hz, cx + hx, cz + hz);
            fence(cx + hx, cz + hz, cx + hx, cz - hz + 2);
            for (const auto& f : mapgen::fields()) {
                const double g0 = (f.x0 + f.x1) / 2 - 3, g1 = g0 + 6;
                fence(f.x0 - 1, f.z0 - 1, g0, f.z0 - 1);
                fence(g1, f.z0 - 1, f.x1 + 1, f.z0 - 1);
                fence(f.x1 + 1, f.z0 - 1, f.x1 + 1, f.z1 + 1);
                fence(f.x1 + 1, f.z1 + 1, f.x0 - 1, f.z1 + 1);
                fence(f.x0 - 1, f.z1 + 1, f.x0 - 1, f.z0 - 1);
            }
            for (int i = 0; i < 6; ++i) add_bale(terrain, cx - 6 + i * 1.6, cz - 5.5, 0);
            const mapgen::Field* wheat = nullptr;
            for (const auto& f : mapgen::fields())
                if (f.crop == mapgen::Field::Wheat) { wheat = &f; break; }
            if (!wheat) throw std::runtime_error("props: the map has no wheat field");
            Rng r(19);
            for (int i = 0; i < 7; ++i) {
                const double x = wheat->x0 + 4 + r() * (wheat->x1 - wheat->x0 - 8);
                const double z = wheat->z0 + 3 + r() * (wheat->z1 - wheat->z0 - 6);
                const double yaw = r() * 3;
                add_bale(terrain, x, z, yaw);
            }
        }

        power_line(terrain);
        bridge(terrain, k);
        for (const auto& p : mapgen::pads())
            if (p.kind == mapgen::Pad::Hangar) kit::hangar(k, p.y);  // the game's map only
        fixed_parts = std::move(k.parts);
    }

    /// Props.step: what the machines are hitting. A breakable goes when a moving machine (hull, tracks, tyres, body)
    /// runs into it, when a moving bucket or blade strikes it, or when a heavy loose body crashes into it.
    void step(double dt, const std::vector<TreeHitter>& hitters) {
        using three::Vec3;
        if (mapgen::highland()) settle(dt);
        prev_bucket_.resize(hitters.size());
        std::vector<DirtBody> bodies_done;
        for (size_t hk = 0; hk < hitters.size(); ++hk) {
            const TreeHitter& h = hitters[hk];
            const Vec3 bp = h.pos();
            if (!prev_bucket_[hk]) prev_bucket_[hk] = bp;
            Vec3 bv = bp;
            bv.sub(*prev_bucket_[hk]).divide_scalar(three::jmax(dt, 1e-4));
            *prev_bucket_[hk] = bp;
            float pose[7], vel[6];
            must(phys_.read_poses(std::span(&h.body, 1), pose));
            must(phys_.read_velocities(std::span(&h.body, 1), vel));
            const double mpx = pose[0], mpz = pose[2], mvx = vel[0], mvz = vel[2];
            const double m_speed = js::hypot({mvx, mvz});
            const bool moving = m_speed > 0.12 || std::fabs(h.swing_speed()) > 0.1;
            const double b_speed = js::hypot({bv.x, bv.y, bv.z});
            bool first_for_body = true;
            for (const DirtBody d : bodies_done)
                if (d == h.body) first_for_body = false;
            if (first_for_body) bodies_done.push_back(h.body);
            const std::vector<int> list = nearby(mpx, mpz, 16);
            for (const int bi : list) {
                Breakable& b = breakables[size_t(bi)];
                if (b.broken) continue;
                // The bucket or blade, by its real shape.
                if (b_speed > 0.25 && js::hypot({b.x - bp.x, b.z - bp.z}) < 6) {
                    bool hit = false;
                    for (const Vec3& p : b.probes)
                        if (h.touches(p.x, p.z, b.r + 0.05, p.y, p.y + b.height)) { hit = true; break; }
                    if (hit) {
                        break_piece(bi, bv.x, bv.z, three::jmax(b_speed, 0.5));
                        continue;
                    }
                }
                if (!first_for_body || !moving) continue;
                // The machine itself.
                must(phys_.body_colliders(h.body, cols_));
                bool hit = false;
                for (size_t c = 0; c < cols_.size() && !hit; ++c) hit = must(phys_.intersection_pair(b.sensor, cols_[c]));
                if (hit) {
                    const double vx = m_speed > 0.12 ? mvx : b.x - mpx, vz = m_speed > 0.12 ? mvz : b.z - mpz;
                    break_piece(bi, vx, vz, three::jmax(m_speed, 0.6));
                }
            }
        }
        // Heavy loose things (barriers, bales, pipes, cabins, boulders, logs) crashing into them.
        for (size_t bi = 0; bi < breakables.size(); ++bi) {
            Breakable& b = breakables[bi];
            if (b.broken) continue;
            double vx = 0, vz = 0, sp = 0;
            must(phys_.intersections_with(b.sensor, others_));
            for (const DirtCollider o : others_) {
                DirtColliderInfo info{};
                must(phys_.collider_info(std::span(&o, 1), std::span(&info, 1)));
                if (info.body == DIRT_NONE) continue;
                uint8_t kind = 0, asleep = 0;
                must(phys_.read_body_kinds(std::span(&info.body, 1), std::span(&kind, 1)));
                if (kind != DIRT_BODY_DYNAMIC) continue;
                must(phys_.read_sleeping(std::span(&info.body, 1), std::span(&asleep, 1)));
                if (asleep) continue;
                if (must(phys_.read_mass_props(info.body))[0] < 40) continue;
                float v[6];
                must(phys_.read_velocities(std::span(&info.body, 1), v));
                const double s = js::hypot({double(v[0]), double(v[1]), double(v[2])});
                if (s > three::jmax(sp, 1.2)) {
                    sp = s;
                    vx = v[0];
                    vz = v[2];
                    // Dropped onto it rather than driven into it: it goes over away from the body.
                    if (js::hypot({vx, vz}) < 0.3) {
                        float t[7];
                        must(phys_.read_poses(std::span(&info.body, 1), t));
                        vx = b.x - t[0];
                        vz = b.z - t[2];
                    }
                }
            }
            if (sp > 0) break_piece(int(bi), vx, vz, sp);
        }
    }

    /// Props.onSurfaceChanged (its physics: the crops are drawing): a post or pole whose ground is dug away (or buried)
    /// goes over. The rectangle is in vertices, as Terrain.onSurfaceChanged hands it out.
    template <class T>
    void on_surface_changed(const T& terrain, int x0, int z0, int x1, int z1) {
        const double C = T::CELL, H = T::HALF;
        const double wx0 = x0 * C - H, wx1 = x1 * C - H, wz0 = z0 * C - H, wz1 = z1 * C - H;
        const std::vector<int> list = nearby((wx0 + wx1) / 2, (wz0 + wz1) / 2, three::jmax(wx1 - wx0, wz1 - wz0) / 2 + 8);
        for (const int bi : list) {
            Breakable& b = breakables[size_t(bi)];
            if (b.broken) continue;
            for (const auto& p : b.probes) {
                if (p.x < wx0 - 0.5 || p.x > wx1 + 0.5 || p.z < wz0 - 0.5 || p.z > wz1 + 0.5) continue;
                const double h = terrain.height_at(p.x, p.z);
                if (h < p.y - 0.35 || h > p.y + 0.8) {
                    const double a = js::hash2(js::round(p.x * 10), js::round(p.z * 10)) * kit::PI * 2;
                    break_piece(bi, js::cos(a), js::sin(a), 0.2);
                    break;
                }
            }
        }
    }

    DirtBody fixed_body() const { return fixed_; }

    /// A saved game's: breakable `bi` broken again, in the order they were (its debris is the caller's to pose).
    bool restore_broken(int bi) {
        if (bi < 0 || size_t(bi) >= breakables.size() || breakables[size_t(bi)].broken) return false;
        break_piece(bi, 0, 0, 0);
        return true;
    }

private:
    struct Rest { float at[7] = {1e9f, 0, 0, 0, 0, 0, 0}; double still = 0, drift[2] = {0, 0}; };
    std::vector<Rest> rest_;  // the movers, then the loose ones (settle)
    dirt::Physics& phys_;
    DirtBody fixed_ = DIRT_NONE;
    std::map<long long, std::vector<int>> bgrid_;
    std::map<std::string, int> panel_model_;
    std::vector<std::optional<three::Vec3>> prev_bucket_;
    std::vector<DirtCollider> cols_, others_;
    int sign_model_ = -1;

    static constexpr double WOOD = 600;  // kg/m³, seasoned softwood
    static constexpr double CONCRETE = 2400;

    template <class R>
    static R must(dirt::Result<R> r) {
        if (!r) throw std::runtime_error("props: " + r.error().message);
        if constexpr (!std::is_void_v<R>) return std::move(*r);
    }
    static long long key(double x, double z) { return (long long)(std::floor(x / 8)) * 4096 + (long long)(std::floor(z / 8)); }

    /// Breakables within r of (x, z), cell by cell as the browser lists them.
    std::vector<int> nearby(double x, double z, double r) const {
        std::vector<int> out;
        for (long long gx = (long long)std::floor((x - r) / 8); gx <= (long long)std::floor((x + r) / 8); ++gx)
            for (long long gz = (long long)std::floor((z - r) / 8); gz <= (long long)std::floor((z + r) / 8); ++gz) {
                const auto it = bgrid_.find(gx * 4096 + gz);
                if (it != bgrid_.end()) out.insert(out.end(), it->second.begin(), it->second.end());
            }
        return out;
    }

    // ---- free objects

    /// A free rigid object built with a Kit at its own origin. Its colliders are the boxes the builder declares (or
    /// `colliders`), sharing `mass` by volume.
    /// The game's: something set down across a break in the ground (the light tower and the fuel tank at the yard's edge, a
    /// container a crane leaves on a slope) rocks from corner to corner for ever, its contacts never the same two steps
    /// running, and the engine never puts it to sleep. When it goes nowhere for longer than sleep takes, its rocking dies away
    /// and it is held just where it is, till something pushes it. (sleep() instead would leave it in the step without its
    /// contacts, to fall through the ground.)
    void settle(double dt) {
        rest_.resize(movers.size() + loose.size());
        for (size_t k = 0; k < rest_.size(); ++k) {
            Rest& r = rest_[k];
            const DirtBody b = k < movers.size() ? movers[k].body : loose[k - movers.size()].body;
            uint8_t asleep = 0;
            must(phys_.read_sleeping(std::span(&b, 1), std::span(&asleep, 1)));
            if (asleep) { r.still = 0; continue; }
            float p[7], v[6];
            must(phys_.read_poses(std::span(&b, 1), p));
            must(phys_.read_velocities(std::span(&b, 1), v));
            // Rocking goes to and fro; a push goes one way.
            for (int c : {0, 1}) r.drift[c] += (v[c * 2] - r.drift[c]) * three::jmin(1, dt / 0.15);
            double turned = 0, moved = 0;
            for (int c = 0; c < 3; ++c) moved += (p[c] - r.at[c]) * (p[c] - r.at[c]);
            for (int c = 3; c < 7; ++c) turned += p[c] * r.at[c];
            const bool pushed = r.still > 3.2 && js::hypot({r.drift[0], r.drift[1]}) > 0.05;
            if (pushed || moved > 0.07 * 0.07 || std::fabs(turned) < 0.9996) {  // (0.056 rad)
                std::copy_n(p, 7, r.at);
                r.still = 0;
                continue;
            }
            r.still += dt;
            if (r.still < 2.5 || std::find(hanging.begin(), hanging.end(), b) != hanging.end()) continue;
            const bool lies = r.still > 3.2;
            for (float& x : v) x *= lies ? 0.f : 0.85f;
            must(phys_.set_velocities(std::span(&b, 1), v, false));
            if (lies) must(phys_.set_poses(std::span(&b, 1), r.at, false));
            else std::copy_n(p, 7, r.at);
        }
    }

    template <class F>
    void movable(F build, double mass, three::Vec3 p, double yaw, std::optional<std::vector<Shape>> colliders = std::nullopt, double friction = 0.65) {
        Kit k(phys_, fixed_);
        k.collect.emplace();
        build(k);
        models.push_back(std::move(k.parts));
        std::vector<Shape> cols;
        if (colliders) cols = std::move(*colliders);
        else
            for (const auto& b : *k.collect) {
                three::Vec3 t, s;
                three::Quat q;
                b.m.decompose(t, q, s);
                cols.push_back(Shape::cuboid(b.hx, b.hy, b.hz).at(t.x, t.y, t.z).rot(q));
            }
        add_mover(int(models.size()) - 1, mass, p.x, p.y, p.z, yaw, cols, friction);
    }

    std::vector<DirtCollider> add_mover(int model, double mass, double x, double y, double z, double yaw, std::vector<Shape>& cols, double friction) {
        const three::Quat q = yaw_quat(yaw);
        DirtBodyDesc bd{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)}, {0, 0, 0}, {0, 0, 0}, 0.05f, 0.25f, 0, 1};
        const DirtBody body = must(phys_.add_body(bd));
        auto vol = [](const Shape& c) {
            if (c.kind == DIRT_SHAPE_CUBOID) return c.a * c.b * c.c * 8;
            if (c.kind == DIRT_SHAPE_CYLINDER) return kit::PI * c.b * c.b * c.a * 2;
            return 1.0;
        };
        double total = 0;
        for (const auto& c : cols) total += vol(c);
        std::vector<DirtCollider> made;
        for (auto& c : cols) {
            c.set_mass(mass * vol(c) / total).set_friction(friction);
            c.restitution = 0.05;
            made.push_back(must(phys_.add_collider(body, c.desc(PROP_GROUPS))));
        }
        movers.push_back({body, model});
        return made;
    }

    /// A free-standing temporary fence panel: welded mesh in a tube frame on two concrete feet.
    void fence_panel(double x, double y, double z, double yaw, double seg) {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.2f", seg);
        auto it = panel_model_.find(buf);
        if (it == panel_model_.end()) {
            Kit k(phys_, fixed_);
            const double w = seg - 0.06, fx = w / 2 - 0.3;
            for (double s : {-1, 1}) {
                k.box(0.045, 2.0, 0.045, 0xb4b8bc, s * w / 2, 1.05, 0);
                k.box(0.22, 0.14, 0.7, 0xa8a49c, s * fx, 0.07, 0);
            }
            k.box(w, 0.04, 0.04, 0xb4b8bc, 0, 2.04, 0);
            k.box(w, 0.04, 0.04, 0xb4b8bc, 0, 0.12, 0);
            Prim mesh;
            mesh.kind = Prim::Plane;
            mesh.look = Prim::FenceMesh;
            mesh.a = {w - 0.05, 1.9, 0};
            k.add(mesh, prop_local(0, 1.08, 0));
            models.push_back(std::move(k.parts));
            it = panel_model_.emplace(buf, int(models.size()) - 1).first;
        }
        const double w = seg - 0.06, fx = w / 2 - 0.3;
        std::vector<Shape> cols{Shape::cuboid(w / 2, 0.97, 0.03).at(0, 1.07, 0).set_density(1), Shape::cuboid(0.11, 0.07, 0.35).at(-fx, 0.07, 0),
                                Shape::cuboid(0.11, 0.07, 0.35).at(fx, 0.07, 0)};
        const auto made = add_mover(it->second, 18 + 2 * 28, x, y, z, yaw, cols, 0.7);
        // The feet carry most of the weight: put it there, so a panel stands until it is shoved.
        for (size_t i = 0; i < made.size(); ++i) must(phys_.set_collider_mass(made[i], i == 0 ? 18.f : 28.f));
    }

    /// Three-sided bay of loose interlocking blocks, open towards −z.
    void bay(double x, double y, double z, double w, double d) {
        auto put = [&](double bx, double by, double bz, bool along) {
            const three::Quat q = yaw_quat(along ? 0 : kit::PI / 2);
            DirtBodyDesc bd{DIRT_BODY_DYNAMIC, {float(bx), float(by), float(bz)}, {float(q.x), float(q.y), float(q.z), float(q.w)}, {0, 0, 0}, {0, 0, 0}, 0, 0.3f, 0, 1};
            add_loose(LooseKind::Block, bd, {Shape::cuboid(0.79, 0.39, 0.39).set_mass(1.58 * 0.78 * 0.78 * CONCRETE).set_friction(0.75)});
        };
        for (int row = 0; row < 2; ++row) {
            const double yy = y + 0.4 + row * 0.8 + 0.01;
            for (int i = 0; i * 1.6 < w - 0.1; ++i) put(x - w / 2 + 0.8 + i * 1.6, yy, z + d / 2 - 0.4, true);
            for (double sx : {-1, 1})
                for (int i = 0; i * 1.6 < d - 1.0; ++i) put(x + sx * (w / 2 - 0.4), yy, z + d / 2 - 1.6 - i * 1.6, false);
        }
    }

    /// Tip a cone of loose earth onto the ground (real, diggable soil, which slumps to its angle of repose).
    template <class T>
    static void deposit_heap(T& terrain, double x, double z, double r, double h) {
        const double CELL = T::CELL;
        for (double gz = -r; gz <= r; gz += CELL)
            for (double gx = -r; gx <= r; gx += CELL) {
                const double d = js::hypot({gx, gz});
                if (d >= r) continue;
                const double hh = h * (1 - d / r) * (0.92 + js::hash2(js::round(gx * 8), js::round(gz * 8)) * 0.16);
                terrain.deposit_at(x + gx, z + gz, hh * CELL * CELL);
            }
    }

    void add_loose(LooseKind kind, const DirtBodyDesc& bd, std::vector<Shape> cols) {
        const DirtBody body = must(phys_.add_body(bd));
        for (const auto& c : cols) (void)must(phys_.add_collider(body, c.desc(PROP_GROUPS)));
        loose.push_back({body, kind});
    }

    template <class T>
    void add_cone(T& terrain, double x, double z) {
        const double y = terrain.height_at(x, z);
        DirtBodyDesc bd{DIRT_BODY_DYNAMIC, {float(x), float(y + 0.02), float(z)}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0.3f, 0, 1};
        add_loose(LooseKind::Cone, bd,
                  {Shape::cone(0.33, 0.16).at(0, 0.37, 0).set_mass(2.5).set_friction(0.6),
                   Shape::cuboid(0.2, 0.02, 0.2).at(0, 0.02, 0).set_mass(1.5).set_friction(0.8)});
    }

    template <class T>
    void add_barrier(T& terrain, double x, double z, double yaw) {
        const double y = terrain.height_at(x, z);
        Shape hull;
        hull.kind = DIRT_SHAPE_CONVEX_HULL;
        for (const auto& pp : kit::barrier_points())
            for (double px : {-1.5, 1.5}) hull.points.insert(hull.points.end(), {float(px), float(pp[1]), float(pp[0])});
        hull.set_mass(1800).set_friction(0.8);
        const three::Quat q = yaw_quat(yaw);
        DirtBodyDesc bd{DIRT_BODY_DYNAMIC, {float(x), float(y + 0.02), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)}, {0, 0, 0}, {0, 0, 0}, 0.2f, 0.5f, 0, 1};
        add_loose(LooseKind::Barrier, bd, {hull});
    }

    template <class T>
    void add_bale(T& terrain, double x, double z, double yaw) {
        const double y = terrain.height_at(x, z);
        if (mapgen::highland()) {  // the game's fields slope: laid across it, a bale would roll off by itself
            const double gx = terrain.height_at(x + 1, z) - terrain.height_at(x - 1, z), gz = terrain.height_at(x, z + 1) - terrain.height_at(x, z - 1);
            if (js::hypot({gx, gz}) > 0.02) yaw = js::atan2(-gz, gx);
        }
        const three::Quat q = quat_yxz(0, yaw, kit::PI / 2);
        DirtBodyDesc bd{DIRT_BODY_DYNAMIC, {float(x), float(y + 0.77), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)}, {0, 0, 0}, {0, 0, 0}, 0.3f, 1.5f, 0, 1};
        add_loose(LooseKind::Bale, bd, {Shape::cylinder(0.6, 0.75).set_mass(280).set_friction(0.9)});
    }

    // ---- breakable things

    Part add_box(const three::Mat4& pose, const three::Vec3& size, Paint col) {
        Part p;
        p.slot = int(boxes.size());
        p.pose = pose;
        p.size = size;
        boxes.push_back({pose, size, col});
        p.colliders = {Shape::cuboid(size.x / 2, size.y / 2, size.z / 2).set_density(WOOD)};
        return p;
    }

    Breakable& add_breakable(Breakable b, const Shape& sensor) {
        b.sensor = must(phys_.add_collider(fixed_, sensor.desc(PROP_GROUPS)));
        must(phys_.set_sensor(b.sensor, true));
        breakables.push_back(std::move(b));
        const int i = int(breakables.size()) - 1;
        bgrid_[key(breakables.back().x, breakables.back().z)].push_back(i);
        return breakables.back();
    }

    /// Post-and-rail fence: each bay (a post and its two rails) breaks on its own.
    template <class T>
    void wood_fence(T& terrain, double x0, double z0, double x1, double z1) {
        auto ground = [&terrain](double x, double z) { return terrain.height_at(x, z); };
        const double L = js::hypot({x1 - x0, z1 - z0}), n = three::jmax(1, js::round(L / 2.4));
        const double dx = (x1 - x0) / L, dz = (z1 - z0) / L, yaw = js::atan2(-dz, dx), seg = L / n;
        auto post = [&](double x, double z, int i) {
            const three::Mat4 pose = prop_local(x, ground(x, z) + 0.5, z, 0, yaw + (js::hash2(js::round(x * 3), js::round(z * 3)) - 0.5) * 0.3, 0);
            return add_box(pose, three::Vec3{0.14, 1.4, 0.14}, i % 3 ? Paint(0x7d5f40) : Paint(0x735638));
        };
        for (int i = 0; i < n; ++i) {
            const double xa = x0 + dx * seg * i, za = z0 + dz * seg * i, xb = xa + dx * seg, zb = za + dz * seg;
            const double ya = ground(xa, za), yb = ground(xb, zb), pitch = js::atan2(yb - ya, seg);
            Breakable b;
            b.parts.push_back(post(xa, za, i));
            if (i == n - 1) b.parts.push_back(post(xb, zb, i + 1));
            for (double h : {0.5, 1.0})
                b.parts.push_back(add_box(prop_local((xa + xb) / 2, (ya + yb) / 2 + h, (za + zb) / 2, 0, yaw, pitch), three::Vec3{seg + 0.1, 0.1, 0.05}, 0x9a7a55));
            const double mx = (xa + xb) / 2, mz = (za + zb) / 2, my = (ya + yb) / 2;
            b.x = mx;
            b.z = mz;
            b.base = my;
            b.height = 1.3;
            b.r = 0.12;
            b.topple = false;
            b.probes = {{xa, my, za}, {mx, my, mz}, {xb, my, zb}};
            add_breakable(std::move(b), Shape::cuboid(seg / 2 + 0.08, 0.68, 0.1).at(mx, my + 0.62, mz).rot(quat_yxz(0, yaw, pitch)));
        }
    }

    template <class T>
    void sign(T& terrain, double x, double z, double yaw) {
        const double y = terrain.height_at(x, z);
        Kit k(phys_, fixed_);
        for (double s : {-1, 1}) k.box(0.1, 2.6, 0.1, 0x666666, s * 1.1, 1.3, 0);
        k.box(2.5, 1.3, 0.06, 0xf4f2ea, 0, 1.95, -0.05);
        Prim board;
        board.kind = Prim::Plane;
        board.look = Prim::SignBoard;
        board.a = {2.4, 1.2, 0};
        k.add(board, prop_local(0, 1.95, 0));
        models.push_back(std::move(k.parts));
        sign_model_ = int(models.size()) - 1;
        const three::Mat4 pose = prop_local(x, y - 0.3, z, 0, yaw, 0);
        three::Vec3 fwd{1.1, 0, 0};
        fwd.apply_quaternion(yaw_quat(yaw));
        Breakable b;
        b.x = x;
        b.z = z;
        b.base = y;
        b.height = 2.6;
        b.r = 0.1;
        b.topple = true;
        b.probes = {{x + fwd.x, y, z + fwd.z}, {x - fwd.x, y, z - fwd.z}};
        Part p;
        p.model = sign_model_;
        p.pose = pose;
        p.colliders = {Shape::cuboid(0.05, 1.3, 0.05).at(1.1, 1.3, 0).set_mass(12), Shape::cuboid(0.05, 1.3, 0.05).at(-1.1, 1.3, 0).set_mass(12),
                       Shape::cuboid(1.25, 0.65, 0.03).at(0, 1.95, -0.05).set_mass(25)};
        b.parts.push_back(std::move(p));
        add_breakable(std::move(b), Shape::cuboid(1.3, 1.3, 0.12).at(x, y + 1.3, z).rot(yaw_quat(yaw)));
    }

    /// Power line on wooden poles along the road from the yard to the farm. A pole hit by a machine snaps and falls,
    /// and its wires part.
    template <class T>
    void power_line(T& terrain) {
        const double HALF = T::HALF;
        std::vector<three::Vec3> poles;
        double next = 0;
        for (const auto& p : mapgen::road_path()) {
            if (p.z < 8 || p.x > 64) continue;
            if (p.s < next) continue;
            const auto r = mapgen::river_at(p.x, p.z);
            if (std::fabs(r.sd) < r.half_w + 7) continue;
            const double side = 6.8;
            const double x = p.x + p.dz * side, z = p.z - p.dx * side;
            if (std::fabs(x) > HALF - 2 || std::fabs(z) > HALF - 2) continue;
            poles.push_back({x, terrain.height_at(x, z), z});
            next = p.s + 34;
        }
        const Paint wood = 0x6e5238;
        const double arm = 1.1, top = 9.0;
        for (size_t i = 0; i < poles.size(); ++i) {
            const three::Vec3 q = poles[i];
            const three::Vec3 nb = poles[std::min(poles.size() - 1, i + 1)], pb = poles[i > 0 ? i - 1 : 0];
            const double yaw = js::atan2(-(nb.z - pb.z), nb.x - pb.x) + kit::PI / 2;
            Kit k(phys_, fixed_);
            k.cyl(0.11, 0.16, top + 0.6, 7, wood, 0, (top + 0.6) / 2 - 0.6, 0);
            k.box(arm * 2 + 0.3, 0.12, 0.12, wood, 0, top - 0.5, 0);
            k.box(0.06, 0.9, 0.06, wood, 0.55, top - 0.85, 0, 0, 0, 0.7);
            k.box(0.06, 0.9, 0.06, wood, -0.55, top - 0.85, 0, 0, 0, -0.7);
            const three::Mat4 pose = prop_local(q.x, q.y, q.z, 0, yaw, 0);
            std::array<three::Vec3, 3> t{};
            int w = 0;
            for (double ax : {-arm, 0.0, arm}) {
                const double y = ax == 0 ? top + 0.1 : top - 0.3;
                k.cyl(0.05, 0.07, 0.22, 6, 0xcfd6d8, ax, y, 0);
                three::Vec3 v{ax, y + 0.12, 0};
                t[size_t(w++)] = v.apply_matrix4(pose);
            }
            tips.push_back(t);
            models.push_back(std::move(k.parts));
            Breakable b;
            b.x = q.x;
            b.z = q.z;
            b.base = q.y;
            b.height = top;
            b.r = 0.16;
            b.topple = true;
            b.probes = {q};
            b.pole = int(i);
            Part p;
            p.model = int(models.size()) - 1;
            p.pose = pose;
            // Snapped off at the ground: the buried butt stays behind.
            p.colliders = {Shape::cylinder(top / 2, 0.14).at(0, top / 2 + 0.03, 0).set_mass(400), Shape::cuboid(arm + 0.15, 0.06, 0.06).at(0, top - 0.5, 0).set_mass(30)};
            b.parts.push_back(std::move(p));
            add_breakable(std::move(b), Shape::cylinder(1.6, 0.17).at(q.x, q.y + 1.6, q.z));
        }
        span_up.assign(tips.empty() ? 0 : tips.size() - 1, true);
    }

    /// Free a breakable: its parts become rigid bodies, sent off the way it was hit.
    void break_piece(int bi, double vx, double vz, double speed) {
        Breakable& b = breakables[size_t(bi)];
        if (b.broken) return;
        b.broken = true;
        ++broken;
        must(phys_.remove_collider(b.sensor, false));
        double l = js::hypot({vx, vz});
        if (l == 0 || std::isnan(l)) l = 1;
        const double dx = vx / l, dz = vz / l;
        Rng r(uint32_t(broken * 7919));
        for (size_t pi = 0; pi < b.parts.size(); ++pi) {
            const Part& part = b.parts[pi];
            three::Vec3 p, s;
            three::Quat q;
            part.pose.decompose(p, q, s);
            DirtBodyDesc bd{DIRT_BODY_DYNAMIC, {float(p.x), float(p.y), float(p.z)}, {float(q.x), float(q.y), float(q.z), float(q.w)}, {0, 0, 0}, {0, 0, 0}, 0.1f, 0.3f,
                            uint8_t(part.slot >= 0 ? 1 : 0), 1};
            const DirtBody body = must(phys_.add_body(bd));
            const bool heavy = b.height > 5;  // a pole falls like a log; boards and signs are small wreckage
            for (Shape c : part.colliders) {
                c.set_friction(0.7);
                (void)must(phys_.add_collider(body, c.desc(heavy ? PROP_GROUPS : DEBRIS_GROUPS)));
            }
            float vel[6];
            if (b.topple) {
                // Snaps at the ground and goes over away from the blow: a turn about the base.
                const double w = three::jmin(1.2, 0.35 + speed * 0.5);
                float com[3];
                must(phys_.read_world_com(std::span(&body, 1), com));
                const double v = w * three::jmax(0, com[1] - b.base) + speed * 0.8;
                const float set[6] = {float(dx * v), 0, float(dz * v), float(dz * w), 0, float(-dx * w)};
                std::copy(set, set + 6, vel);
            } else {
                // Splintered boards and a sheared post thrown ahead of the blow, tumbling.
                const double v = speed * (0.9 + r() * 0.5);
                const double lx = dx * v + (r() - 0.5) * 0.8;
                const double ly = 0.6 + r() * 1.2 + speed * 0.2;
                const double lz = dz * v + (r() - 0.5) * 0.8;
                const double ax = (r() - 0.5) * 6, ay = (r() - 0.5) * 6, az = (r() - 0.5) * 6;
                const float set[6] = {float(lx), float(ly), float(lz), float(ax), float(ay), float(az)};
                std::copy(set, set + 6, vel);
            }
            must(phys_.set_velocities(std::span(&body, 1), vel, true));
            debris.push_back({body, bi, int(pi)});
        }
        if (b.pole >= 0) {
            if (b.pole - 1 >= 0 && size_t(b.pole - 1) < span_up.size()) span_up[size_t(b.pole - 1)] = false;
            if (size_t(b.pole) < span_up.size()) span_up[size_t(b.pole)] = false;
        }
    }

    template <class T>
    void bridge(T& terrain, Kit& k) {
        const auto& pts = mapgen::road_path();
        const double HALF = T::HALF;
        int i0 = -1, i1 = -1;
        for (int i = 0; i < int(pts.size()); ++i) {
            const auto& p = pts[size_t(i)];
            if (std::fabs(p.x) > HALF || std::fabs(p.z) > HALF) continue;
            if (mapgen::surface_at(p.x, p.z) < p.y - 0.08) {
                if (i0 < 0) i0 = i;
                i1 = i;
            } else if (i0 >= 0 && i - i1 > 6) break;
        }
        if (i0 < 0) return;
        const auto& a = pts[size_t(std::max(0, i0 - 2))];
        const auto& b = pts[size_t(std::min(int(pts.size()) - 1, i1 + 2))];
        const double L = js::hypot({b.x - a.x, b.z - a.z}), yaw = js::atan2(-(b.z - a.z), b.x - a.x);
        const double deck = three::jmax(a.y, b.y) + 0.12, W = 7.4;
        const three::Vec3 mid{(a.x + b.x) / 2, deck, (a.z + b.z) / 2};
        const auto r = mapgen::river_at(mid.x, mid.z);
        k.push(mid.x, deck, mid.z, yaw);
        const Paint conc = 0xb9b4aa, steel = 0x5d6b73;
        k.box(L, 0.4, W, conc, 0, -0.2, 0);
        k.box(L, 0.02, W - 1.4, 0x7d7a74, 0, 0.01, 0);
        for (double sz : {-1, 1}) {
            k.box(L, 0.3, 0.5, conc, 0, 0.15, sz * (W / 2 - 0.25));
            for (double x = -L / 2 + 0.2; x <= L / 2; x += 2.0) k.box(0.12, 1.0, 0.12, steel, x, 0.8, sz * (W / 2 - 0.15));
            k.box(L, 0.12, 0.1, steel, 0, 1.25, sz * (W / 2 - 0.15));
            k.box(L, 0.08, 0.08, steel, 0, 0.75, sz * (W / 2 - 0.15));
            k.box(L, 0.9, 0.35, steel, 0, -0.85, sz * 2.2);
        }
        for (double t : {-0.22, 0.22}) {
            const double px = t * L, py = r.level - 1.4;
            const double h = deck - 0.4 - py;
            k.box(1.2, h, W - 1.2, conc, px, -0.4 - h / 2, 0);
            k.box(1.8, 0.4, W - 0.4, conc, px, -0.6, 0);
        }
        for (double sx : {-1, 1}) k.box(1.0, 1.6, W, conc, sx * (L / 2 - 0.5), -1.0, 0);
        // The deck and its ramps are driven on like the ground.
        k.solid(L / 2, 0.2, W / 2, 0, -0.2, 0, 0, TERRAIN_GROUPS);
        for (double sz : {-1, 1}) k.solid(L / 2, 0.65, 0.15, 0, 0.65, sz * (W / 2 - 0.15));
        // Approach slabs: from the road surface 4 m out up (or down) to the deck, so nothing catches its edge.
        for (double sx : {-1, 1}) {
            const double run = 4;
            const three::Vec3 fp = k.world3(sx * (L / 2 + run), 0, 0);
            const double drop = deck - (terrain.height_at(fp.x, fp.z) + 0.02);
            const double len = js::hypot({run, drop}), pitch = js::atan2(drop, run) * sx;
            k.push(sx * (L / 2 + run / 2), -drop / 2, 0);
            Prim slab;
            slab.a = {len + 0.1, 0.3, W - 0.6};
            slab.col = 0xa7a297;
            k.add(slab, prop_local(0, -0.15, 0, 0, 0, pitch));
            k.pop();
            three::Mat4 w = k.m;
            w.multiply(prop_local(sx * (L / 2 + run / 2), -drop / 2 - 0.15, 0, 0, 0, pitch));
            three::Vec3 p, sc;
            three::Quat q;
            w.decompose(p, q, sc);
            const Shape c = Shape::cuboid((len + 0.1) / 2, 0.15, (W - 0.6) / 2).at(p.x, p.y, p.z).rot(q).set_friction(0.8);
            (void)must(phys_.add_collider(k.fixed, c.desc(TERRAIN_GROUPS)));
        }
        k.pop();
    }
};

}  // namespace scenery
