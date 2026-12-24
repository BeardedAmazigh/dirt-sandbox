// The truck and mobile cranes' rigs (src/craneModel.ts), ported step for step: chassis, the house on its slew
// axis with the boom on its foot pin, the hook block (a body of its own), and the outriggers with their beams,
// jack rams and pads.
//
// Machine frame: +Z forward, +X to the left, Y up; origin at axle height between the tandem axles (on the
// rear axle of a two-axle carrier).
#pragma once

#include "machines/ropes.hpp"
#include "machines/wheeled_rigs.hpp"

namespace machines {

/// One crane model's measurements (craneModel.ts CraneGeometry; the parts the model needs).
struct CraneGeometry {
    double scale, axle_y, z0, ground_y;
    struct {
        double front_x, front_z, front_width;
        double rear_x;
        std::vector<double> rear_z;
        double rear_width, radius, kingpin;
    } wheels;
    struct {
        double slew[3], boom[3], tip[3], luff_block[3], house_sheave[3], hook[3];
    } pin;
    double hook_top, hook_throat;
    struct {
        double x, y, z_front, z_rear, stroke, beam_y0, beam_y1, beam_w;
    } out;
    double hue0, hue1, paint_v, grey;
    /// Colliders' boxes (source): house (about its centre) and boom (as drawn at rest).
    struct { double centre[3], half[3]; } house_box, boom_box;
    /// What it is, and its weights, running gear and rating for the physics (machine frame, m, kg).
    struct Spec {
        std::string name, model;
        /// The fixed solids: carrier frame, deck, cab... each a convex outline (3 values a point) with its mass.
        struct Body { std::vector<double> hull; double mass; };
        std::vector<Body> bodies;
        double house, boom, hook_mass;
        struct { double k, c; } tyre_front, tyre_rear;
        struct { double max_speed, max_reverse, force, power, spool, engine_brake, brake, lock, wheel_mass; bool all_wheel; } drive;
        double frame_bottom, plough[2];
        /// Luffing above the rest (rad): most, and below `luff_clear` the house can't slew.
        double luff_max, luff_clear, hoist_max;
        /// t, t·m.
        double rating_max, rating_moment;
    } crane;
};

namespace crane_detail {
/// craneModel.ts `sides(h, pts)`: the outline (y, z) at x = −h and x = +h.
inline std::vector<double> sides(double h, std::initializer_list<std::array<double, 2>> pts) {
    std::vector<double> o;
    for (double x : {-h, h})
        for (const auto& p : pts) o.insert(o.end(), {x, p[0], p[1]});
    return o;
}
/// craneModel.ts `box(cx, cy, cz, hx, hy, hz)`: the eight corners.
inline std::vector<double> box(double cx, double cy, double cz, double hx, double hy, double hz) {
    std::vector<double> o;
    for (double a : {-1.0, 1.0})
        for (double b : {-1.0, 1.0})
            for (double c : {-1.0, 1.0}) o.insert(o.end(), {cx + a * hx, cy + b * hy, cz + c * hz});
    return o;
}
}  // namespace crane_detail

/// The truck crane on the six-wheeled truck chassis (CRANE_TC16).
inline CraneGeometry crane_tc16() {
    return {0.9, 1.2915, -2.918, 0.585,
            {1.406, 4.3845, 0.426, 1.3365, {-1.9795, -3.8565}, 0.875, 0.7065, 1.111},
            {{0, 2.5, -3.3745}, {0.013, 4.083, -2.808}, {0.007, 5.17, 9.93}, {0.013, 5.1, -0.2}, {-0.25, 5.07, -6.44}, {0.0065, 3.112, 7.822}},
            3.6, 2.33,
            {1.577, 1.104, -0.471, -5.795, 1.05, 1.55, 1.85, 0.2},
            22, 70, 0.7, 0.8,
            {{0, 3.83, -4.5}, {1.6, 1.25, 2.4}},
            {{0, 4.65, 3.7}, {0.42, 0.32, 6.4}},
            {"TRUCK CRANE", "TC-16",
             {{crane_detail::sides(0.55, {{-0.2, 6.6}, {-0.2, -1.6}, {0.15, -2.75}, {0.62, -2.75}, {0.62, 6.6}}), 5200},
              {crane_detail::box(0, 1.0, 0.45, 1.5, 0.22, 2.9), 1600},
              {crane_detail::sides(1.4, {{0.0, 4.5}, {0.0, 7.3}, {0.4, 7.9}, {2.5, 7.7}, {2.5, 4.5}}), 3600}},
             14000, 1800, 320,
             {750000, 76000}, {1000000, 100000},
             {11, 2.5, 125000, 125000, 1.2, 2200, 150000, 50000, 450, false},
             -0.2, {-2.4, 6.4},
             72 * (3.141592653589793 / 180), 7 * (3.141592653589793 / 180), 26,
             16, 70}};
}
/// The mobile crane on its two-axle carrier (CRANE_MC25).
inline CraneGeometry crane_mc25() {
    return {1, 0.69, -2.645, 0,
            {1.38, 2.755, 0.82, 1.38, {-2.645}, 0.82, 0.68, 0.98},
            {{0, 1.72, 0}, {0, 1.873, 1.086}, {0, 3.401, 22.932}, {0, 3.5, 20.0}, {0, 4.04, -2.28}, {0, 17.84, 6.58}},
            17.7, 16.5,
            {1.655, 0.75, 2.12, -1.95, 1.25, 0.9, 1.4, 0.3},
            22, 70, 0.7, 0.6,
            {{0.07, 2.83, -1.41}, {1.65, 1.42, 2.6}},
            {{0, 2.64, 12.0}, {0.6, 0.4, 11.0}},
            {"MOBILE CRANE", "MC-60",
             {{crane_detail::sides(1.7, {{-0.25, -1.0}, {-0.25, 6.2}, {0.0, 6.9}, {0.83, 6.9}, {0.83, -1.0}}), 10500}},
             62000, 3200, 650,
             {3.2e6, 260000}, {3.4e6, 280000},
             {5.5, 2, 330000, 210000, 1.3, 9000, 450000, 130000, 700, true},
             -0.25, {-0.9, 5.8},
             72 * (3.141592653589793 / 180), 2 * (3.141592653589793 / 180), 24,
             60, 330}};
}

struct CranePose {
    double steer_l = 0, steer_r = 0, slew = 0, luff = 0, beam = 0;
    double rams[4] = {0, 0, 0, 0};
};

struct CraneRig {
    Rig rig;
    Rig hook;  // the hook block: not part of the model; it hangs on its ropes
    Rig ropes = rope_rig(6, 0.016);  // world space: two falls to the hook block, four luffing ropes
    std::vector<WheelNode> wheels;
    int house = -1, boom = -1, pads = -1;
    struct Outrigger {
        Vec3 jack;
        bool left = false, front = false;
        int obj = -1, ram = -1, pad = -1;
    };
    std::vector<Outrigger> outriggers;
    Vec3 slew_axis, boom_pivot, tip, luff_block, house_sheave;
    struct Box { Vec3 centre, half; };
    Box house_box, boom_box;
    /// What the crane is: name, weights, running gear and rating.
    CraneGeometry::Spec spec;
    double boom_rest = 0, hook_top = 0, hook_throat = 0, stroke = 0, kingpin_x = 0, scale = 1, out_stroke = 0;

    double ram_more = 0;  // how much farther the jacks go down than the browser's

    /// The game's MC-60 for rough ground: wheels `k` times as tall and `kw` as wide, their axles `drop` lower under the
    /// carrier, which so stands `drop` and the wheels' growth higher; the jacks reach down as much farther.
    void bigger_wheels(double k, double kw, double drop) {
        const double was = wheels[0].radius;
        for (auto& w : wheels) {
            rig.at(w.steer >= 0 ? w.steer : w.obj).position.y -= drop;
            for (int m : rig.at(w.obj).children) rig.at(m).scale.set(kw, k, k);
            w.centre.y -= drop;
            w.radius *= k;
            w.width *= kw;
        }
        ram_more = drop + wheels[0].radius - was;
    }

    void pose(const CranePose& p) {
        for (const auto& w : wheels)
            if (w.steer >= 0) rig.set_rotation_y(w.steer, w.left ? p.steer_l : p.steer_r);
        rig.set_rotation_y(house, p.slew);
        rig.set_rotation_x(boom, -p.luff);
        if (pads >= 0) rig.at(pads).visible = p.rams[0] < 0.05 && p.rams[1] < 0.05 && p.rams[2] < 0.05 && p.rams[3] < 0.05;
        for (size_t i = 0; i < outriggers.size(); ++i) {
            const auto& o = outriggers[i];
            rig.at(o.obj).position.x = o.jack.x + (o.left ? 1 : -1) * p.beam * out_stroke * scale;
            const double r = three::jmax(0.02, p.rams[i]);
            rig.at(o.ram).scale.y = r + 0.1;
            rig.at(o.ram).position.y = 0.05 - (r + 0.1) / 2;
            rig.at(o.ram).visible = p.beam > 0.98;
            rig.at(o.pad).visible = p.beam > 0.98;
            rig.at(o.pad).position.y = -r - 0.035;
        }
    }
};

inline std::optional<CraneRig> load_crane_rig(const std::string& path, const CraneGeometry& G0, std::string* err = nullptr) {
    const double S = G0.scale, AXLE_Y = G0.axle_y, Z0 = G0.z0;
    auto M = [&](double x, double y, double z) { return Vec3{x * S, (y - AXLE_Y) * S, (z - Z0) * S}; };
    auto Mp = [&](const double* p) { return M(p[0], p[1], p[2]); };
    const Mat4 G = Mat4{}.make_translation(0, -AXLE_Y, -Z0).premultiply(Mat4{}.make_scale(S, S, S));
    const bool tandem = G0.wheels.rear_z.size() == 2;
    std::vector<std::string> rear_names = tandem ? std::vector<std::string>{"M", "R"} : std::vector<std::string>{"R"};
    std::vector<std::string> need = {"chassis", "house", "boom", "hook", "outFL", "outFR", "outRL", "outRR", "wheelFL", "wheelFR"};
    for (const auto& n : rear_names) {
        need.push_back("wheel" + n + "L");
        need.push_back("wheel" + n + "R");
    }
    auto parts = load_rig_parts(path, need, err);
    if (!parts) return std::nullopt;
    const Material paint = paint_material(), glass = glass_material(0.6);
    auto is_glass = [](const std::string& n) {
        std::string l = n;
        for (char& c : l) c = char(std::tolower(static_cast<unsigned char>(c)));
        return l.find("glass") != std::string::npos;
    };
    auto geo = [&](const std::string& name, const Vec3& origin) {
        Geo g = raw_geo(parts->at(name));
        g.apply_matrix4(G);
        if (!is_glass(name)) {
            RepaintOptions o;
            o.hue0 = G0.hue0;
            o.hue1 = G0.hue1;
            o.paint_v = G0.paint_v;
            o.grey_scale = G0.grey;
            o.ground_y = (G0.ground_y - AXLE_Y) * S;
            o.dirt_height = 1.2;
            repaint(g, o);
        }
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return g;
    };
    CraneRig cr;
    cr.scale = S;
    cr.out_stroke = G0.out.stroke;
    auto mesh_in = [&](Rig& r, int parent, const std::string& name, const Vec3& origin = {}) {
        const bool gl = is_glass(name);
        return r.mesh(parent, geo(name, origin), gl ? glass : paint, !gl, true);
    };
    Rig& r = cr.rig;
    mesh_in(r, 0, "chassis");
    if (parts->has("glass")) mesh_in(r, 0, "glass");
    if (parts->has("pads")) cr.pads = mesh_in(r, 0, "pads");

    const Vec3 axis = Mp(G0.pin.slew);
    cr.house = r.group(0);
    r.at(cr.house).position = axis;
    mesh_in(r, cr.house, "house", axis);
    if (parts->has("houseGlass")) mesh_in(r, cr.house, "houseGlass", axis);
    const Vec3 pivot = Mp(G0.pin.boom);
    cr.boom = r.group(cr.house);
    {
        Vec3 p = pivot;
        r.at(cr.boom).position = p.sub(axis);
    }
    mesh_in(r, cr.boom, "boom", pivot);
    auto local = [&](const double* p, const Vec3& origin) {
        Vec3 v = Mp(p);
        return v.sub(origin);
    };

    const Vec3 hook_origin = Mp(G0.pin.hook);
    mesh_in(cr.hook, 0, "hook", hook_origin);
    cr.hook.meshes.back().cast_shadow = true;

    Material steel{hex_colour(0x3b3a37), 0.6, 0.3, 1, false, false, true, false, false};
    Material chrome{hex_colour(0xa9aaa6), 0.3, 0.8, 1, false, false, false, false, false};
    Material beam_mat = paint;
    beam_mat.vertex_colours = false;
    beam_mat.colour = {0.42, 0.29, 0.1};
    struct O {
        const char* name;
        bool left, front;
    };
    for (const O& o : {O{"outFL", true, true}, O{"outFR", false, true}, O{"outRL", true, false}, O{"outRR", false, false}}) {
        const double side = o.left ? 1 : -1;
        CraneRig::Outrigger out;
        out.jack = M(G0.out.x * side, G0.out.y, o.front ? G0.out.z_front : G0.out.z_rear);
        out.left = o.left;
        out.front = o.front;
        out.obj = r.group(0);
        r.at(out.obj).position = out.jack;
        mesh_in(r, out.obj, o.name, out.jack);
        const double bl = G0.out.stroke * S + 0.15;
        const int beam = r.mesh(out.obj, box_geometry(bl, (G0.out.beam_y1 - G0.out.beam_y0) * S, G0.out.beam_w * S), beam_mat, true, false);
        r.at(beam).position.set(-side * (bl / 2 + 0.05), ((G0.out.beam_y0 + G0.out.beam_y1) / 2 - G0.out.y) * S, 0);
        out.ram = r.mesh(out.obj, cylinder_geometry(0.065, 0.065, 1, 10), chrome, true, false);
        out.pad = r.mesh(out.obj, box_geometry(0.5, 0.07, 0.5), steel, true, true);
        cr.outriggers.push_back(out);
    }

    struct Axle {
        double z;
        std::string n;
        bool front;
    };
    std::vector<Axle> axles{{G0.wheels.front_z, "F", true}};
    for (size_t k = 0; k < G0.wheels.rear_z.size(); ++k) axles.push_back({G0.wheels.rear_z[k], rear_names[k], false});
    for (size_t k = 0; k < axles.size(); ++k) {
        const Axle& ax = axles[k];
        for (bool left : {true, false}) {
            const double side = left ? 1 : -1;
            const double wx = ax.front ? G0.wheels.front_x : G0.wheels.rear_x;
            const Vec3 c = M(wx * side, AXLE_Y, ax.z);
            WheelNode w;
            if (ax.front) {
                const Vec3 pin = M(G0.wheels.kingpin * side, AXLE_Y, ax.z);
                w.steer = r.group(0);
                r.at(w.steer).position = pin;
                w.obj = r.group(w.steer);
                Vec3 p = c;
                r.at(w.obj).position = p.sub(pin);
            } else {
                w.obj = r.group(0);
                r.at(w.obj).position = c;
            }
            mesh_in(r, w.obj, "wheel" + ax.n + (left ? "L" : "R"), c);
            w.front = ax.front;
            w.left = left;
            w.tandem = int(k) - 1;
            w.centre = c;
            w.radius = G0.wheels.radius * S;
            w.width = (ax.front ? G0.wheels.front_width : G0.wheels.rear_width) * S;
            cr.wheels.push_back(w);
        }
    }
    cr.pose({});
    cr.kingpin_x = G0.wheels.kingpin * S;
    cr.slew_axis = axis;
    cr.boom_pivot = pivot;
    cr.boom_pivot.sub(axis);
    cr.boom_rest = js::atan2(G0.pin.tip[1] - G0.pin.boom[1], G0.pin.tip[2] - G0.pin.boom[2]);
    cr.tip = local(G0.pin.tip, pivot);
    cr.luff_block = local(G0.pin.luff_block, pivot);
    cr.house_sheave = local(G0.pin.house_sheave, axis);
    cr.hook_top = (G0.hook_top - G0.pin.hook[1]) * S;
    cr.hook_throat = (G0.hook_throat - G0.pin.hook[1]) * S;
    cr.stroke = G0.out.stroke * S;
    cr.house_box = {local(G0.house_box.centre, axis), Vec3{G0.house_box.half[0], G0.house_box.half[1], G0.house_box.half[2]}.multiply_scalar(S)};
    cr.boom_box = {local(G0.boom_box.centre, pivot), Vec3{G0.boom_box.half[0], G0.boom_box.half[1], G0.boom_box.half[2]}.multiply_scalar(S)};
    cr.spec = G0.crane;
    return cr;
}

}  // namespace machines
