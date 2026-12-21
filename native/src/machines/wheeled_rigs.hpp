// The wheeled machines' rigs: the dump trucks (src/truckModel.ts) and the cars (src/carModel.ts), ported
// step for step: each part's triangles moved into the machine frame, repainted, moved to its pivot, its
// normals computed; the parts hung on groups (steering, tipping body, telescopic ram) as the browser hangs
// them; and pose(), which sets those groups for steering angles and the body's tip.
//
// Machine frame: +Z forward, +X to the left, Y up.
#pragma once

#include "machines/rig.hpp"
#include "render/model_pack.hpp"
#include "sim/granular.hpp"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace machines {

/// A model file's parts by name (the last of a name wins, as the browser's Map does).
struct Parts {
    std::map<std::string, const render::RawPart*> by_name;
    std::vector<render::RawPart> all;
    bool has(const std::string& n) const { return by_name.count(n) != 0; }
    const render::RawPart& at(const std::string& n) const { return *by_name.at(n); }
};
inline std::optional<Parts> load_rig_parts(const std::string& path, const std::vector<std::string>& need, std::string* err) {
    auto all = render::load_parts(path, err);
    if (!all) return std::nullopt;
    Parts p;
    p.all = std::move(*all);
    for (const auto& r : p.all) p.by_name[r.name] = &r;
    for (const auto& n : need)
        if (!p.has(n)) {
            if (err) *err = path + ": the model is missing part " + n;
            return std::nullopt;
        }
    return p;
}
/// A part's geometry as the file has it (geometry.clone(), toNonIndexed()).
inline Geo raw_geo(const render::RawPart& r) {
    Geo g;
    g.position = r.position;
    g.colour = r.colour;
    return g;
}

// ---------------------------------------------------------------- trucks
/// What a truck is for the physics (truckModel.ts TruckGeometry['truck']): name, weights, hull outlines.
struct TruckSpec {
    std::string name, model;
    double mass_frame = 0, mass_front = 0, mass_body = 0;
    std::vector<std::array<double, 3>> frame_hull, cab_hull;  // machine frame
    double frame_bottom = 0, plough[2] = {0, 0};
    double tip_max = 0, capacity = 0;  // rad; m³ heaped
    double scale = 1;                  // running gear against the first truck: tyres, engine, brakes
};
/// truckModel.ts sides(h, pts): the outline (y, z) at x = -h, then at x = +h.
inline std::vector<std::array<double, 3>> hull_sides(double h, std::initializer_list<std::array<double, 2>> pts) {
    std::vector<std::array<double, 3>> out;
    for (double x : {-h, h})
        for (const auto& p : pts) out.push_back({x, p[0], p[1]});
    return out;
}

struct TruckGeometry {
    double axleY, z0, groundY;
    struct {
        double front_x, front_z, front_width;
        double rear_x, rear_z[2], rear_width;
        double radius, kingpin;
    } wheels;
    double hinge[3];
    double ram_base[3], ram_end[3];
    std::vector<std::string> ram_stages;
    double paint_hue[2], paint_v;
    std::optional<Rgb> paint_tint;
    double paint_grey = 1;
    sim::BedSpec bed{};  // the load space, model coordinates (the rig makes it relative to the hinge)
    TruckSpec truck{};
};
/// TRUCK_DT25: the six-wheeler with the long bonnet.
inline const TruckGeometry& truck_dt25() {
    static const TruckGeometry g = [] {
        constexpr double DEG = 3.141592653589793 / 180;
        TruckGeometry t{1.155, -1.915, 0.52, {1.26, 3.925, 0.38, 1.195, {-1.075, -2.755}, 0.79, 0.635, 1.0},
                        {0, 1.951, -3.59}, {0, 1.83, -0.81}, {0, 2.05, -2.18}, {"ram2", "ram1"}, {0, 30}, 0.8,
                        std::nullopt, 1.5, {}, {}};
        t.bed = {1.4, -4.6, -3.98, 0.33, 2.33, 2.52, 2.21, 3.3, 3.5, 0.06};
        t.truck.name = "DUMP TRUCK";
        t.truck.model = "DT-25";
        t.truck.mass_frame = 3800;
        t.truck.mass_front = 4300;
        t.truck.mass_body = 3600;
        t.truck.frame_hull = hull_sides(0.55, {{-0.15, 4.9}, {-0.15, -1.2}, {0.18, -2.3}, {0.45, -2.3}, {0.45, 4.9}});
        t.truck.cab_hull = hull_sides(1.3, {{-0.05, 3.95}, {-0.05, 6.35}, {0.3, 7.3}, {2.15, 7.25}, {2.15, 3.95}});
        t.truck.frame_bottom = -0.15;
        t.truck.plough[0] = -2.0;
        t.truck.plough[1] = 4.6;
        t.truck.tip_max = 52 * DEG;
        t.truck.capacity = 13;
        t.truck.scale = 1;
        return t;
    }();
    return g;
}
/// TRUCK_HT30: the forward-control six-wheeler.
inline const TruckGeometry& truck_ht30() {
    static const TruckGeometry g = [] {
        constexpr double DEG = 3.141592653589793 / 180;
        TruckGeometry t{0.72, -2.97, -0.05, {1.505, 3.10, 0.43, 1.315, {-2.05, -3.89}, 0.97, 0.77, 1.25},
                        {0, 1.80, -4.56}, {0, 1.60, 0.385}, {0, 3.93, 1.0}, {"ram1", "ram2", "ram3", "ram4"}, {0, 30}, 0.7,
                        Rgb{1.0, 0.93, 0.82}, 1, {}, {}};
        t.bed = {1.55, -5.85, -3.48, -0.45, 1.80, 2.30, 1.68, 3.48, 3.95, 0.06};
        t.truck.name = "HAUL TRUCK";
        t.truck.model = "HT-30";
        t.truck.mass_frame = 4600;
        t.truck.mass_front = 5200;
        t.truck.mass_body = 4800;
        t.truck.frame_hull = hull_sides(0.6, {{-0.1, 7.0}, {-0.1, -1.2}, {0.3, -2.1}, {0.96, -2.1}, {0.96, 7.0}});
        t.truck.cab_hull = hull_sides(1.25, {{-0.05, 4.2}, {-0.05, 7.2}, {0.3, 7.85}, {1.9, 7.85}, {2.94, 5.8}, {2.94, 4.2}});
        t.truck.frame_bottom = -0.1;
        t.truck.plough[0] = -1.6;
        t.truck.plough[1] = 4.9;
        t.truck.tip_max = 50 * DEG;
        t.truck.capacity = 20;
        t.truck.scale = 1.25;
        return t;
    }();
    return g;
}

struct WheelNode {
    int obj = -1, steer = -1;  // the spinning group; the steering group (front wheels)
    bool front = false, left = false;
    int tandem = 0;
    Vec3 centre;
    double radius = 0, width = 0;
};

struct TruckRig {
    Rig rig;
    std::vector<WheelNode> wheels;
    double kingpin_x = 0;      // each steered wheel's kingpin, machine frame (x is ± per side)
    sim::BedSpec bed{};        // the body's load space, in the body's frame (relative to the hinge)
    const TruckSpec* spec = nullptr;
    int body = -1, ram = -1;
    std::vector<int> stages;
    Vec3 hinge, base, end_local;
    double rest = 0;
    // The heap in the body (granular.ts Bed's mesh): a surface over the cell corners, tinted like the grains,
    // under the floor while the bed is empty; reshaped from the heap's depths when they change (heap()).
    int heap_mesh = -1, heap_nx = 0, heap_nz = 0;
    std::vector<float> heap_shown;  // the depths the mesh shows

    /// Bed.sync: the heap's surface from `bed`'s depths, if they changed since last time; true if it did.
    bool heap(const sim::Bed& b) {
        if (heap_mesh < 0 || b.nx != heap_nx || b.nz != heap_nz || b.h == heap_shown) return false;
        heap_shown = b.h;
        const sim::BedSpec& sp = b.spec;
        const int nx = heap_nx, nz = heap_nz, W = nx + 1;
        std::vector<Vec3> v(size_t(W) * size_t(nz + 1));
        for (int vz = 0; vz <= nz; ++vz)
            for (int vx = 0; vx <= nx; ++vx) {
                double sum = 0, mx = 0;
                int cnt = 0;
                const int cells[4][2] = {{vx - 1, vz - 1}, {vx, vz - 1}, {vx - 1, vz}, {vx, vz}};
                for (const auto& c : cells) {
                    if (c[0] < 0 || c[1] < 0 || c[0] >= nx || c[1] >= nz) continue;
                    const double d = b.h[size_t(c[1] * nx + c[0])];
                    sum += d;
                    ++cnt;
                    mx = std::max(mx, d);
                }
                const double z = sp.z_tail + vz * b.cz, x = -sp.half_w + vx * b.cx;
                const double d = sum / std::max(1, cnt);
                // Lumps: a little noise on the surface where there is earth to show it.
                const double lump = mx > 0.06 ? std::sin(x * 7.3 + z * 3.1) * std::cos(z * 5.7 - x * 2.3) * 0.03 : 0;
                const double y = mx > 0.015 ? b.floor_at(z) + d + lump : b.floor_at(z) - 0.06;
                v[size_t(vz * W + vx)] = Vec3{x, y, z};
            }
        auto& pos = rig.meshes[size_t(heap_mesh)].geo.position;
        size_t o = 0;
        // Bed.sync: drawn only while some cell holds earth; else every triangle on one point (nothing to draw, where
        // the browser sets visible = false: the renderer's draw list stays as it is).
        bool any = false;
        for (float d : b.h) any = any || d > 0.015f;
        if (!any) {
            for (size_t i = 0; i + 2 < pos.size(); i += 3) {
                pos[i] = 0;
                pos[i + 1] = float(sp.floor_y);
                pos[i + 2] = float(sp.z_ramp);
            }
            ++rig.meshes[size_t(heap_mesh)].version;
            return true;
        }
        for (int iz = 0; iz < nz; ++iz)
            for (int ix = 0; ix < nx; ++ix) {
                const int a = iz * W + ix, bb = a + 1, c = a + W, d = c + 1;
                for (int k : {a, c, bb, bb, c, d}) {
                    pos[o++] = float(v[size_t(k)].x);
                    pos[o++] = float(v[size_t(k)].y);
                    pos[o++] = float(v[size_t(k)].z);
                }
            }
        ++rig.meshes[size_t(heap_mesh)].version;
        return true;
    }

    void pose(double steer_l, double steer_r, double tip) {
        for (const auto& w : wheels)
            if (w.steer >= 0) rig.set_rotation_y(w.steer, w.left ? steer_l : steer_r);
        rig.set_rotation_x(body, -tip);
        rig.update_matrix(body);
        Vec3 e = end_local;
        e.apply_matrix4(rig.at(body).matrix);
        Vec3 tmp = e;
        tmp.sub(base);
        const double stroke = tmp.length() - rest;
        const double n = double(stages.size());
        rig.at(ram).quaternion.set_from_unit_vectors(Vec3{0, 0, 1}, tmp.normalize());
        for (size_t i = 0; i < stages.size(); ++i) rig.at(stages[i]).position.z = n > 1 ? stroke * (1 - double(i) / (n - 1)) : stroke;
    }
};

inline std::optional<TruckRig> load_truck_rig(const std::string& path, const TruckGeometry& G0, std::string* err = nullptr) {
    const double AXLE_Y = G0.axleY, Z0 = G0.z0;
    auto M = [&](double x, double y, double z) { return Vec3{x, y - AXLE_Y, z - Z0}; };
    auto Mp = [&](const double* p) { return M(p[0], p[1], p[2]); };
    const Mat4 G = Mat4{}.make_translation(0, -AXLE_Y, -Z0);
    std::vector<std::string> need{"chassis", "body"};
    for (const auto& s : G0.ram_stages) need.push_back(s);
    for (const char* w : {"wheelFL", "wheelFR", "wheelML", "wheelMR", "wheelRL", "wheelRR"}) need.push_back(w);
    auto parts = load_rig_parts(path, need, err);
    if (!parts) return std::nullopt;

    const Material paint = paint_material(), glass = glass_material(0.6);
    auto geo = [&](const std::string& name, const Vec3& origin) {
        Geo g = raw_geo(parts->at(name));
        g.apply_matrix4(G);
        if (name != "glass") {
            RepaintOptions o;
            o.hue0 = G0.paint_hue[0];
            o.hue1 = G0.paint_hue[1];
            o.paint_v = G0.paint_v;
            if (G0.paint_tint) o.tint = *G0.paint_tint;
            o.grey_scale = G0.paint_grey;
            o.ground_y = G0.groundY - AXLE_Y;
            o.dirt_height = 1.2;
            repaint(g, o);
        }
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return g;
    };
    TruckRig t;
    Rig& r = t.rig;
    auto mesh = [&](int parent, const std::string& name, const Vec3& origin = {}) {
        const bool is_glass = name == "glass";
        return r.mesh(parent, geo(name, origin), is_glass ? glass : paint, !is_glass, true);
    };
    mesh(0, "chassis");
    if (parts->has("glass")) mesh(0, "glass");

    t.hinge = Mp(G0.hinge);
    t.body = r.group(0);
    r.at(t.body).position = t.hinge;
    mesh(t.body, "body", t.hinge);

    t.base = Mp(G0.ram_base);
    const Vec3 end = Mp(G0.ram_end);
    t.end_local = end;
    t.end_local.sub(t.hinge);
    t.rest = end.distance_to(t.base);
    Vec3 dir = end;
    dir.sub(t.base).normalize();
    const Quat to_axis = Quat{}.set_from_unit_vectors(dir, Vec3{0, 0, 1});
    t.ram = r.group(0);
    r.at(t.ram).position = t.base;
    for (const auto& name : G0.ram_stages) {
        Geo g = geo(name, t.base);
        g.apply_quaternion(to_axis);
        t.stages.push_back(r.mesh(t.ram, std::move(g), paint, true, true));
    }
    const char* names[3][2] = {{"wheelFL", "wheelFR"}, {"wheelML", "wheelMR"}, {"wheelRL", "wheelRR"}};
    for (int k = 0; k < 3; ++k)
        for (bool left : {true, false}) {
            const double side = left ? 1 : -1;
            const bool front = k == 0;
            const Vec3 c = front ? M(G0.wheels.front_x * side, AXLE_Y, G0.wheels.front_z)
                                 : M(G0.wheels.rear_x * side, AXLE_Y, G0.wheels.rear_z[k - 1]);
            WheelNode w;
            w.front = front;
            w.left = left;
            w.tandem = k - 1;
            w.centre = c;
            w.radius = G0.wheels.radius;
            w.width = front ? G0.wheels.front_width : G0.wheels.rear_width;
            if (front) {
                const Vec3 pin = M(G0.wheels.kingpin * side, AXLE_Y, G0.wheels.front_z);
                w.steer = r.group(0);
                r.at(w.steer).position = pin;
                w.obj = r.group(w.steer);
                Vec3 p = c;
                r.at(w.obj).position = p.sub(pin);
            } else {
                w.obj = r.group(0);
                r.at(w.obj).position = c;
            }
            mesh(w.obj, names[k][left ? 0 : 1], c);
            t.wheels.push_back(w);
        }
    // The load space, relative to the hinge.
    const double hy = G0.hinge[1], hz = G0.hinge[2];
    const sim::BedSpec& b = G0.bed;
    t.bed = {b.half_w, b.z_tail - hz, b.z_ramp - hz, b.z_front - hz, b.floor_y - hy, b.lip_y - hy, b.bottom_y - hy,
             b.wall_top - hy, b.front_top - hy, b.wall};
    t.kingpin_x = G0.wheels.kingpin;
    t.spec = &G0.truck;
    {
        // The heap's surface (granular.ts Bed): (nx + 1) x (nz + 1) corners, each tinted with an even mix of two
        // of the grains' tints (rng 53), two triangles a cell; MeshStandardMaterial roughness 1, flat shading,
        // casting and receiving shadows. Under the floor until the bed holds earth.
        const sim::BedSpec& sb = t.bed;
        const int nx = int(std::max(2.0, js::round((2 * sb.half_w) / sim::grain::BED_CELL)));
        const int nz = int(std::max(2.0, js::round((sb.z_front - sb.z_tail) / sim::grain::BED_CELL)));
        const int W = nx + 1;
        static const uint32_t tints[5] = {0x8a4a2c, 0x6e3a22, 0x9c5733, 0x4e2918, 0xb06a3e};
        uint32_t a = 53;
        auto rnd = [&a]() {  // noise.ts rng (mulberry32)
            a += 0x6d2b79f5u;
            uint32_t q = a;
            q = (q ^ (q >> 15)) * (q | 1u);
            q ^= q + (q ^ (q >> 7)) * (q | 61u);
            return double(q ^ (q >> 14)) / 4294967296.0;
        };
        std::vector<Rgb> corner(size_t(W) * size_t(nz + 1));
        for (auto& c : corner) {
            const Rgb p = hex_colour(tints[int(std::floor(rnd() * 5))]);
            const Rgb q = hex_colour(tints[int(std::floor(rnd() * 5))]);
            c = Rgb{p.r + (q.r - p.r) * 0.5, p.g + (q.g - p.g) * 0.5, p.b + (q.b - p.b) * 0.5};
        }
        Geo g;
        for (int iz = 0; iz < nz; ++iz)
            for (int ix = 0; ix < nx; ++ix) {
                const int c0 = iz * W + ix, c1 = c0 + 1, c2 = c0 + W, c3 = c2 + 1;
                for (int k : {c0, c2, c1, c1, c2, c3}) {
                    g.position.insert(g.position.end(), {0.f, float(sb.floor_y), float(sb.z_ramp)});
                    const Rgb& c = corner[size_t(k)];
                    g.colour.insert(g.colour.end(), {float(c.r), float(c.g), float(c.b)});
                }
            }
        const Material earth{{1, 1, 1}, 1, 0, 1, false, true, true, false, false};
        t.rig.mesh(t.body, std::move(g), earth, true, true);
        t.rig.meshes.back().dynamic = true;
        t.heap_mesh = int(t.rig.meshes.size()) - 1;
        t.heap_nx = nx;
        t.heap_nz = nz;
    }
    t.pose(0, 0, 0);
    return t;
}

// ---------------------------------------------------------------- cars
struct CarGeometry {
    double axleY;
    double x, front, rear, radius, width, kingpin;
    double grey_scale, dirt_height;
    std::optional<std::array<double, 2>> paint_hue;
    double paint_v = 0.9;
    std::optional<std::array<double, 3>> target;  // h, s, v
    std::array<double, 3> grey_tint{1, 1, 1};
};
/// CAR_SC4: the site car.
inline const CarGeometry& car_sc4() {
    static const CarGeometry g{0.407, 0.825, 1.914, -1.314, 0.4015, 0.3, 0.7, 0.9, 0.9, std::nullopt, 0.9, std::nullopt, {0.98, 0.94, 0.85}};
    return g;
}
/// CAR_CW: the crew wagon.
inline const CarGeometry& car_cw() {
    static const CarGeometry g{0.335, 0.891, 1.552, -1.551, 0.331, 0.23, 0.76, 0.95, 0.75, std::array<double, 2>{0, 32}, 0.66,
                               std::array<double, 3>{16, 0.55, 0.52}, {0.98, 0.94, 0.86}};
    return g;
}

struct CarRig {
    Rig rig;
    std::vector<WheelNode> wheels;
    double kingpin_x = 0;
    void pose(double steer_l, double steer_r) {
        for (const auto& w : wheels)
            if (w.steer >= 0) rig.set_rotation_y(w.steer, w.left ? steer_l : steer_r);
    }
};

inline std::optional<CarRig> load_car_rig(const std::string& path, const CarGeometry& geo, std::string* err = nullptr) {
    const double AXLE_Y = geo.axleY, Z0 = geo.rear;
    auto parts = load_rig_parts(path, {"body", "wheelFL", "wheelFR", "wheelRL", "wheelRR"}, err);
    if (!parts) return std::nullopt;
    auto M = [&](double x, double y, double z) { return Vec3{x, y - AXLE_Y, z - Z0}; };
    const Mat4 G = Mat4{}.make_translation(0, -AXLE_Y, -Z0);
    Material paint = paint_material();
    paint.double_sided = paint.dark_back = true;
    const Material glass = glass_material(0.65);
    CarRig c;
    Rig& r = c.rig;
    auto mesh = [&](int parent, const std::string& name, const Vec3& origin = {}) {
        Geo g = raw_geo(parts->at(name));
        g.apply_matrix4(G);
        const bool is_glass = name == "glass";
        if (!is_glass) {
            RepaintOptions o;
            o.hue0 = geo.paint_hue ? (*geo.paint_hue)[0] : 400;
            o.hue1 = geo.paint_hue ? (*geo.paint_hue)[1] : 401;
            o.paint_v = geo.paint_hue ? geo.paint_v : 0.9;
            if (geo.target) {
                o.target_h = (*geo.target)[0];
                o.target_s = (*geo.target)[1];
                o.target_v = (*geo.target)[2];
            }
            o.grey_scale = geo.grey_scale;
            for (int k = 0; k < 3; ++k) o.grey_tint[k] = geo.grey_tint[size_t(k)];
            o.ground_y = -AXLE_Y;
            o.dirt_height = geo.dirt_height;
            repaint(g, o);
        }
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return r.mesh(parent, std::move(g), is_glass ? glass : paint, !is_glass, true);
    };
    for (const char* n : {"body", "grille", "seats", "glass"})
        if (parts->has(n)) mesh(0, n);
    {
        // The floor pan and bulkheads: a dark box between the wheels at the sills.
        const Box3 bb = bounding_box(r.meshes[0].geo);
        const double inner = geo.x - geo.width / 2 - 0.04, y = bb.min.y + 0.12;
        const double z0 = bb.min.z + 0.25, z1 = bb.max.z - 0.25;
        const Material pan{hex_colour(0x2b2824), 0.9, 0, 1, false, false, true, false, false};
        const int n = r.mesh(0, box_geometry(inner * 2, 0.04, z1 - z0), pan, true, true);
        r.at(n).position.set(0, y, (z0 + z1) / 2);
    }
    for (bool front : {true, false})
        for (bool left : {true, false}) {
            const double side = left ? 1 : -1;
            const Vec3 ctr = M(geo.x * side, AXLE_Y, front ? geo.front : geo.rear);
            WheelNode w;
            w.front = front;
            w.left = left;
            w.centre = ctr;
            w.radius = geo.radius;
            w.width = geo.width;
            if (front) {
                const Vec3 pin = M(geo.kingpin * side, AXLE_Y, geo.front);
                w.steer = r.group(0);
                r.at(w.steer).position = pin;
                w.obj = r.group(w.steer);
                Vec3 p = ctr;
                r.at(w.obj).position = p.sub(pin);
            } else {
                w.obj = r.group(0);
                r.at(w.obj).position = ctr;
            }
            mesh(w.obj, std::string("wheel") + (front ? "F" : "R") + (left ? "L" : "R"), ctr);
            c.wheels.push_back(w);
        }
    c.kingpin_x = geo.kingpin;
    return c;
}

}  // namespace machines
