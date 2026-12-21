// The recovery crane's rig (src/recoveryModel.ts), ported step for step: hull and running gear, the track
// shoes built round the belt loop (beltGeometry) and run by Belt, the house on its slew axis with the A-frame
// boom, and the two hook blocks (bodies of their own).
//
// Machine frame: +Z forward, +X to the left, Y up; origin on the ground's plane raised by `ride`.
#pragma once

#include "machines/dozer_rig.hpp"
#include "machines/ropes.hpp"

namespace machines {

/// The numbers in the JSON value after `"key":` (searched from `from`): a number, or a (nested) list of them.
inline std::vector<double> json_numbers(const std::string& text, const std::string& key, size_t from = 0) {
    std::vector<double> out;
    size_t i = text.find("\"" + key + "\"", from);
    if (i == std::string::npos) return out;
    i = text.find(':', i);
    if (i == std::string::npos) return out;
    ++i;
    int depth = 0;
    while (i < text.size()) {
        const char c = text[i];
        if (c == '[') ++depth;
        else if (c == ']') {
            if (--depth <= 0) break;
        } else if (c == '-' || c == '.' || (c >= '0' && c <= '9')) {
            char* end = nullptr;
            out.push_back(std::strtod(text.c_str() + i, &end));
            i = size_t(end - text.c_str());
            if (depth == 0) break;
            continue;
        } else if (depth == 0 && c != ' ' && c != '\n') break;
        ++i;
    }
    return out;
}

struct RecoveryRig {
    static constexpr double RIDE = 0.6;
    Rig rig;
    std::vector<Rig> hooks;
    Rig ropes = rope_rig(4, 0.018);  // world space: two falls to each hook block
    int house = -1, boom = -1;
    std::vector<Belt> belts;
    std::vector<int> belt_meshes;
    Vec3 slew_axis, boom_foot, head, house_centre, boom_centre;
    double boom_slope = 0;
    std::vector<Vec3> sheaves;
    std::vector<double> throat;

    void pose(double slew, double luff) {
        rig.set_rotation_y(house, slew);
        rig.set_rotation_x(boom, -luff);
    }
    void tracks(const double* travel) {
        for (size_t i = 0; i < belts.size(); ++i)
            if (belts[i].set(travel[i])) {
                auto& m = rig.meshes[size_t(rig.at(belt_meshes[i]).mesh)];
                belts[i].expand(m.geo.position);
                ++m.version;
            }
    }
};

/// recoveryModel.ts beltGeometry: track shoes round the loop, indexed (each shoe's pieces their own vertices).
inline void recovery_belt_geometry(const std::vector<std::pair<double, double>>& loop, double x, double width, double thick, std::vector<float>& pos,
                                   std::vector<float>& col, std::vector<uint32_t>& idx) {
    const size_t n = loop.size();
    std::vector<double> cum{0};
    for (size_t k = 0; k < n; ++k) {
        const auto &a = loop[k], &b = loop[(k + 1) % n];
        cum.push_back(cum[k] + js::hypot({b.first - a.first, b.second - a.second}));
    }
    const double len = cum[n], q = len / 0.165;
    const double fl = std::floor(q);
    const int N = int(q - fl >= 0.5 ? fl + 1 : fl);
    const double pitch = len / N;
    struct P {
        double y, z, ty, tz;
    };
    auto at = [&](double s) {
        size_t k = 0;
        while (k < n - 1 && cum[k + 1] < s) k++;
        const auto &a = loop[k], &b = loop[(k + 1) % n];
        const double t = (s - cum[k]) / three::jmax(1e-9, cum[k + 1] - cum[k]);
        const double dy = b.first - a.first, dz = b.second - a.second;
        double l = js::hypot({dy, dz});
        if (l == 0 || std::isnan(l)) l = 1;
        return P{a.first + dy * t, a.second + dz * t, dy / l, dz / l};
    };
    const double h = thick / 2;
    const double pieces[3][6] = {{-0.46, 0.46, -0.3 * h, 0.5 * h, -width / 2, width / 2},
                                 {-0.13, 0.13, 0.5 * h, h, -width * 0.47, width * 0.47},
                                 {-0.2, 0.2, -h, -0.3 * h, -0.05, 0.05}};
    for (int i = 0; i < N; ++i) {
        const P p = at((i + 0.5) * pitch);
        const double ny = -p.tz, nz = p.ty;
        const double shade = 0.26 + 0.04 * js::sin(i * 12.9898) * js::sin(i * 78.233);
        for (const auto& pc : pieces) {
            const uint32_t base = uint32_t(pos.size() / 3);
            for (double u : {pc[0] * pitch, pc[1] * pitch})
                for (double v : {pc[2], pc[3]})
                    for (double xx : {pc[4], pc[5]}) {
                        pos.insert(pos.end(), {float(x + xx), float(p.y + p.ty * u + ny * v), float(p.z + p.tz * u + nz * v)});
                        const double c = js::pow(shade, 2.2);
                        col.insert(col.end(), {float(c * 1.04), float(c), float(c * 0.94)});
                    }
            auto f = [&](uint32_t a, uint32_t b, uint32_t c, uint32_t d) { idx.insert(idx.end(), {base + a, base + b, base + c, base + a, base + c, base + d}); };
            f(0, 1, 3, 2);
            f(4, 6, 7, 5);
            f(0, 4, 5, 1);
            f(2, 3, 7, 6);
            f(0, 2, 6, 4);
            f(1, 5, 7, 3);
        }
    }
}

inline std::optional<RecoveryRig> load_recovery_rig(const std::string& path, std::string* err = nullptr) {
    using R = RecoveryRig;
    auto parts = load_rig_parts(path, {"hull", "gear", "house", "boom", "hookL", "hookR"}, err);
    if (!parts) return std::nullopt;
    auto M = [](double x, double y, double z) { return Vec3{x, y - R::RIDE, z}; };
    const Material paint = paint_material();
    auto mesh = [&](Rig& r, int parent, const std::string& name, const Vec3& origin) {
        Geo g = raw_geo(parts->at(name));
        g.translate(0, -R::RIDE, 0);
        RepaintOptions o;
        o.hue0 = 25;
        o.hue1 = 60;
        o.paint_v = 0.86;
        o.grey_scale = 0.95;
        o.ground_y = -R::RIDE;
        o.dirt_height = 1.1;
        repaint(g, o);
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return r.mesh(parent, std::move(g), paint, true, true);
    };
    R rc;
    Rig& r = rc.rig;
    const Vec3 zero{};
    mesh(r, 0, "hull", zero);
    mesh(r, 0, "gear", zero);

    const std::string extras = render::load_asset_extras(path);
    const size_t bpos = extras.find("\"belt\"");
    if (bpos != std::string::npos) {
        const auto flat = json_numbers(extras, "loop", bpos), xs = json_numbers(extras, "x", bpos);
        const auto width = json_numbers(extras, "width", bpos), thick = json_numbers(extras, "thickness", bpos);
        if (flat.size() >= 6 && xs.size() == 2 && width.size() == 1 && thick.size() == 1) {
            std::vector<std::pair<double, double>> loop;
            for (size_t k = 0; k + 1 < flat.size(); k += 2) loop.emplace_back(flat[k], flat[k + 1]);
            for (double x : {xs[1], xs[0]}) {
                Geo g;
                std::vector<uint32_t> idx;
                recovery_belt_geometry(loop, x, width[0], thick[0], g.position, g.colour, idx);
                g.translate(0, -R::RIDE, 0);
                std::vector<std::pair<double, double>> l2;
                for (const auto& p : loop) l2.emplace_back(p.first - R::RIDE, p.second);
                Belt belt(g.position, idx, l2);
                Geo drawn;
                for (uint32_t i : idx)
                    for (int k = 0; k < 3; ++k) drawn.colour.push_back(g.colour[size_t(i) * 3 + size_t(k)]);
                belt.expand(drawn.position);
                rc.belt_meshes.push_back(r.mesh(0, std::move(drawn), paint, true, true));
                r.meshes.back().dynamic = true;
                rc.belts.push_back(std::move(belt));
            }
        }
    }

    const Vec3 axis = M(0.005, 1.67, -0.32);
    rc.house = r.group(0);
    r.at(rc.house).position = axis;
    mesh(r, rc.house, "house", axis);
    const Vec3 foot = M(0, 2.415, 0.435);
    rc.boom = r.group(rc.house);
    {
        Vec3 p = foot;
        r.at(rc.boom).position = p.sub(axis);
    }
    mesh(r, rc.boom, "boom", foot);

    const double head_y = 5.4, head_z = 4.045;
    struct Hook {
        double x, top_y, top_z, throat;
    };
    const Hook hooks[2] = {{1.06, 3.61, 4.11, 3.12}, {-0.935, 3.61, 4.11, 3.12}};
    for (int i = 0; i < 2; ++i) {
        const Hook& h = hooks[i];
        const Vec3 top = M(h.x, h.top_y, h.top_z);
        Rig hr;
        const int g = hr.group(0);
        mesh(hr, g, i == 0 ? "hookL" : "hookR", top);
        rc.hooks.push_back(std::move(hr));
        Vec3 s = M(h.x, head_y - 0.12, h.top_z);
        rc.sheaves.push_back(s.sub(foot));
        rc.throat.push_back(h.throat - h.top_y);
    }
    rc.head = M(0, head_y, head_z);
    rc.head.sub(foot);
    rc.boom_slope = js::atan2(rc.head.y, rc.head.z);
    rc.pose(0, 0);
    const double zero2[2] = {0, 0};
    rc.tracks(zero2);
    rc.slew_axis = axis;
    rc.boom_foot = foot;
    rc.boom_foot.sub(axis);
    rc.house_centre = M(0.045, 2.63, -0.32);
    rc.house_centre.sub(axis);
    rc.boom_centre = rc.head;
    rc.boom_centre.multiply_scalar(0.5);
    return rc;
}

}  // namespace machines
