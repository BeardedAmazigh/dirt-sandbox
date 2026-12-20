// The machine transporter's rig (src/transporterModel.ts), ported step for step: the tractor with its eight
// wheels drawn as instanced copies of the two in the file, and the trailer (a rig of its own) with its deck
// boards, drawbar, instanced axles and the two ramps on their hinges.
//
// Machine frame: +Z forward, +X to the left, Y up; origin at axle height.
#pragma once

#include "machines/wheeled_rigs.hpp"

#include <cstdlib>
#include <map>

namespace machines {

/// The objects in the JSON list after `"key":` as name and numeric fields ({"name": "w1L", "x": 1.2, ...}).
struct JsonEntry {
    std::string name;
    std::map<std::string, double> num;
};
inline std::vector<JsonEntry> json_entries(const std::string& text, const std::string& key) {
    std::vector<JsonEntry> out;
    size_t i = text.find("\"" + key + "\"");
    if (i == std::string::npos) return out;
    i = text.find('[', i);
    if (i == std::string::npos) return out;
    const size_t end = text.find(']', i);
    while (true) {
        const size_t o = text.find('{', i);
        if (o == std::string::npos || o > end) break;
        const size_t c = text.find('}', o);
        JsonEntry e;
        size_t k = o + 1;
        while (k < c) {
            const size_t q0 = text.find('"', k);
            if (q0 == std::string::npos || q0 >= c) break;
            const size_t q1 = text.find('"', q0 + 1);
            const std::string name = text.substr(q0 + 1, q1 - q0 - 1);
            size_t v = text.find(':', q1) + 1;
            while (text[v] == ' ') ++v;
            if (text[v] == '"') {
                const size_t v1 = text.find('"', v + 1);
                if (name == "name") e.name = text.substr(v + 1, v1 - v - 1);
                k = v1 + 1;
            } else {
                char* stop = nullptr;
                e.num[name] = std::strtod(text.c_str() + v, &stop);
                k = size_t(stop - text.c_str());
            }
        }
        out.push_back(std::move(e));
        i = c + 1;
    }
    return out;
}

struct TransporterRig {
    static constexpr double AXLE_Y = 0.595, KINGPIN_X = 1.0, RAMP_STRETCH = 1.5, RAMP_OUTER = 1.56, RAMP_INNER = 0.32;
    static constexpr double RAMP_WIDEN = (RAMP_OUTER - RAMP_INNER) / 0.84;
    static constexpr double DECK_Y = 1.176, DECK_Z_FRONT = -3.30, DECK_Z_BACK = -13.30, DECK_HALF_W = 1.5, RAMP_Y = 0.92, RAMP_Z = -13.59;
    Rig rig, trailer;
    std::vector<WheelNode> wheels;
    std::vector<int> wheel_k;  // each wheel's copy among its side's instances
    int copies_l = -1, copies_r = -1, axle_copies = -1;
    int ramps[2] = {-1, -1};
    struct Axle {
        double z, y, r;
    };
    std::vector<Axle> axles;

    static std::array<float, 16> to_f(const Mat4& m) {
        std::array<float, 16> f;
        for (int i = 0; i < 16; ++i) f[size_t(i)] = float(m.e[size_t(i)]);
        return f;
    }
    void pose(double ramp_l, double ramp_r, double axle_spin) {
        trailer.set_rotation_x(ramps[0], -ramp_l);
        trailer.set_rotation_x(ramps[1], -ramp_r);
        Quat q;
        q.set_from_axis_angle(Vec3{1, 0, 0}, axle_spin);
        auto& inst = trailer.meshes[size_t(trailer.at(axle_copies).mesh)].instances;
        for (size_t i = 0; i < axles.size(); ++i) inst[i] = to_f(Mat4{}.compose(Vec3{0, axles[i].y, axles[i].z}, q, Vec3{1, 1, 1}));
    }
    void sync_wheels() {
        for (size_t i = 0; i < wheels.size(); ++i) {
            const WheelNode& w = wheels[i];
            rig.update_matrix(w.obj);
            Mat4 m4;
            if (w.steer >= 0) {
                rig.update_matrix(w.steer);
                m4.multiply_matrices(rig.at(w.steer).matrix, rig.at(w.obj).matrix);
            } else m4 = rig.at(w.obj).matrix;
            const int copies = w.left ? copies_l : copies_r;
            rig.meshes[size_t(rig.at(copies).mesh)].instances[size_t(wheel_k[i])] = to_f(m4);
        }
    }
};

inline std::optional<TransporterRig> load_transporter_rig(const std::string& path, std::string* err = nullptr) {
    using T = TransporterRig;
    auto parts = load_rig_parts(path, {"tractor", "glass", "trailer", "rampL", "rampR", "a1", "w1L", "w1R"}, err);
    if (!parts) return std::nullopt;
    const std::string extras = render::load_asset_extras(path);
    const auto wheels_x = json_entries(extras, "wheels"), axles_x = json_entries(extras, "axles");
    if (wheels_x.empty() || axles_x.empty()) {
        if (err) *err = path + ": transporter model has no wheel layout";
        return std::nullopt;
    }
    const double Y = T::AXLE_Y;
    const Material paint = paint_material(), glass = glass_material(0.6);
    auto finish = [&](Geo& g) {
        RepaintOptions o;
        o.hue0 = 25;
        o.hue1 = 60;
        o.paint_sat = 0.6;
        o.paint_v = 0.86;
        o.grey_scale = 0.95;
        o.ground_y = -Y;
        o.dirt_height = 1.1;
        repaint(g, o);
    };
    auto geo = [&](const std::string& name, const Vec3& origin = {}) {
        Geo g = raw_geo(parts->at(name));
        g.translate(0, -Y, 0);
        if (name != "glass") finish(g);
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return g;
    };
    T t;
    Rig& r = t.rig;
    r.mesh(0, geo("tractor"), paint, true, true);
    r.mesh(0, geo("glass"), glass, false, true);
    std::map<std::string, const JsonEntry*> by_name;
    for (const auto& w : wheels_x) by_name[w.name] = &w;
    auto entry = [&](const std::string& n) -> const JsonEntry& { return *by_name.at(n); };
    const auto &wl = entry("w1L"), &wr = entry("w1R");
    t.copies_l = r.mesh(0, geo("w1L", Vec3{wl.num.at("x"), wl.num.at("y") - Y, wl.num.at("z")}), paint, true, true);
    t.copies_r = r.mesh(0, geo("w1R", Vec3{wr.num.at("x"), wr.num.at("y") - Y, wr.num.at("z")}), paint, true, true);
    const std::array<float, 16> ident{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    for (int c : {t.copies_l, t.copies_r}) r.meshes[size_t(r.at(c).mesh)].instances.assign(4, ident);
    for (int axle = 1; axle <= 4; ++axle)
        for (bool left : {true, false}) {
            const auto& w = entry("w" + std::to_string(axle) + (left ? "L" : "R"));
            const Vec3 c{w.num.at("x"), w.num.at("y") - Y, w.num.at("z")};
            const bool front = axle <= 2;
            WheelNode wn;
            if (front) {
                wn.steer = r.group(0);
                r.at(wn.steer).position.set(left ? T::KINGPIN_X : -T::KINGPIN_X, c.y, c.z);
                wn.obj = r.group(wn.steer);
                Vec3 p = c;
                r.at(wn.obj).position = p.sub(r.at(wn.steer).position);
            } else {
                wn.obj = r.group(0);
                r.at(wn.obj).position = c;
            }
            wn.front = front;
            wn.left = left;
            wn.tandem = front ? -1 : axle - 3;
            wn.centre = c;
            wn.radius = w.num.at("r");
            wn.width = w.num.at("w");
            t.wheels.push_back(wn);
            t.wheel_k.push_back(axle - 1);
        }

    // ---- trailer
    Rig& tr = t.trailer;
    tr.mesh(0, geo("trailer"), paint, true, true);
    {  // deck boards and cross plates
        Geo g;
        auto lin = [](double c) { return c <= 0.04045 ? c / 12.92 : js::pow((c + 0.055) / 1.055, 2.4); };
        auto box = [&](double x0, double x1, double y0, double y1, double z0, double z1, std::array<double, 3> rgb) {
            const double c[3] = {lin(rgb[0]), lin(rgb[1]), lin(rgb[2])};
            const double v[8][3] = {{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}};
            const int faces[5][4] = {{3, 7, 6, 2}, {0, 3, 2, 1}, {4, 5, 6, 7}, {0, 4, 7, 3}, {1, 2, 6, 5}};
            for (const auto& f : faces)
                for (int k : {0, 1, 2, 0, 2, 3})
                    for (int a = 0; a < 3; ++a) {
                        g.position.push_back(float(v[f[k]][a]));
                        g.colour.push_back(float(c[a]));
                    }
        };
        const double y = T::DECK_Y - Y;
        double seed = 7;
        auto rnd = [&]() {
            seed = std::fmod(seed * 16807, 2147483647);
            return seed / 2147483647;
        };
        const double W = 0.2;
        const int n = int(std::floor((2 * (T::DECK_HALF_W - 0.08)) / W));
        const double x0 = -n * W / 2;
        for (int i = 0; i < n; ++i) {
            double z = T::DECK_Z_BACK + 0.02;
            while (z < T::DECK_Z_FRONT - 0.05) {
                const double len = three::jmin(T::DECK_Z_FRONT - 0.02 - z, 2.2 + rnd() * 1.6);
                const double k = 0.85 + rnd() * 0.3;
                box(x0 + i * W + 0.008, x0 + (i + 1) * W - 0.008, y, y + 0.025, z, z + len - 0.01, {0.42 * k, 0.31 * k, 0.21 * k});
                z += len;
            }
        }
        for (double z = T::DECK_Z_BACK + 0.6; z < T::DECK_Z_FRONT - 0.3; z += 1.25)
            box(-T::DECK_HALF_W + 0.06, T::DECK_HALF_W - 0.06, y + 0.012, y + 0.03, z, z + 0.09, {0.36, 0.35, 0.33});
        finish(g);
        g.compute_vertex_normals();
        tr.mesh(0, std::move(g), paint_material(), false, true);
    }
    {  // drawbar
        const Vec3 eye{0, 0.74 - Y, -1.85};
        Geo all;
        auto add = [&](const Geo& g) { all.position.insert(all.position.end(), g.position.begin(), g.position.end()); };
        auto beam = [&](const Vec3& a, const Vec3& b, double w, double h) {
            Geo g = box_geometry(w, h, a.distance_to(b));
            Vec3 dir = b;
            dir.sub(a);
            Mat4 m1;
            m1.look_at(dir, Vec3{}, Vec3{0, 1, 0});
            Quat q;
            q.set_from_rotation_matrix(m1);
            g.apply_matrix4(Mat4{}.compose(Vec3{}, q, Vec3{1, 1, 1}));
            g.translate((a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2);
            add(g);
        };
        const double zt = T::DECK_Z_FRONT + 0.25, yt = 0.86 - Y;
        for (double s : {1.0, -1.0}) {
            Vec3 e = eye;
            beam(Vec3{0.75 * s, yt, zt}, e.add(Vec3{0.06 * s, 0, -0.35}), 0.12, 0.14);
        }
        {
            Vec3 e = eye;
            beam(Vec3{0, yt, zt}, e.add(Vec3{0, 0, -0.12}), 0.16, 0.16);
        }
        beam(Vec3{0.8, yt, zt + 0.02}, Vec3{-0.8, yt, zt + 0.02}, 0.12, 0.16);
        Geo ring = torus_positions(0.09, 0.03, 6, 10);
        ring.rotate_x(3.141592653589793 / 2);
        ring.translate(eye.x, eye.y, eye.z);
        add(ring);
        all.colour.assign(all.position.size(), 0.075f);
        finish(all);
        all.compute_vertex_normals();
        tr.mesh(0, std::move(all), paint_material(), true, true);
    }
    const JsonEntry* a1 = nullptr;
    for (const auto& a : axles_x)
        if (a.name == "a1") a1 = &a;
    if (!a1) {
        if (err) *err = path + ": transporter model has no axle a1";
        return std::nullopt;
    }
    t.axle_copies = tr.mesh(0, geo("a1", Vec3{0, a1->num.at("y") - Y, a1->num.at("z")}), paint, true, true);
    tr.meshes.back().instances.assign(axles_x.size(), ident);
    for (const auto& a : axles_x) t.axles.push_back({a.num.at("z"), a.num.at("y") - Y, a.num.at("r")});
    for (int i = 0; i < 2; ++i) {
        const char* n = i == 0 ? "rampL" : "rampR";
        const int g = tr.group(0);
        tr.at(g).position.set(0, T::RAMP_Y - Y, T::RAMP_Z);
        const Vec3 gp = tr.at(g).position;
        const int m = tr.mesh(g, geo(n, gp), paint, true, true);
        tr.at(m).scale.y = T::RAMP_STRETCH;
        const double side = i == 0 ? 1 : -1;
        tr.at(m).scale.x = T::RAMP_WIDEN;
        tr.at(m).position.x = side * T::RAMP_OUTER * (1 - T::RAMP_WIDEN);
        t.ramps[i] = g;
    }
    t.pose(0, 0, 0);
    t.sync_wheels();
    return t;
}

}  // namespace machines
