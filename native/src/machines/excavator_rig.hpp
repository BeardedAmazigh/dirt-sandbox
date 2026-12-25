// The excavator's rig (src/excavatorModel.ts), ported step for step: the file's 267 meshes classified into
// undercarriage, house, boom, stick, bucket, rocker and link; baked into the machine frame (scaled, turned
// and centred on the undercarriage, which is then enlarged), merged per part, the four hydraulic cylinders
// stretched between their pins, the bucket's four-bar linkage, and the animated undercarriage: spinning wheels
// and a chain of instanced track shoes round the loop.
//
// Machine frame: +Z forward, +X to the left, Y up; the track bottoms at y = -0.5.
#pragma once

#include "machines/wheeled_rigs.hpp"

#include <algorithm>
#include <set>

namespace machines {
using three::Vec2;

struct ExcavatorRig {
    static constexpr double TRACK_LENGTH_M = 4.45, TRACK_BOTTOM_Y = -0.5, UC_INNER = 0.85, UC_WIDEN = 1.3, UC_LONG = 1.12, UC_TALL = 1.12;
    Rig rig;
    int under = -1, house = -1, boom = -1, stick = -1, bucket = -1, rocker = -1, hlink = -1;
    struct Cyl {
        int obj = -1, parent = -1, end_obj = -1;
        Vec3 base, end_local;
        double len0 = 0;
        int rod = -1;  // a rod of its own, reaching back from the far pin (else the one mesh stretches between the pins)
    };
    std::vector<Cyl> cyls;
    Vec3 pS, rS, b0_local, j_prev;
    double r_rock = 0, r_link = 0, rock_ang0 = 0, link_ang0 = 0;
    Vec3 tip_local;
    // In bucket-local space: the cavity's centre (moved towards the lip) and the way the open face
    // points; the bucket's width (excavatorModel.ts mouthLocal, openingLocal, bucketWidth).
    Vec3 mouth_local, opening_local;
    double bucket_width = 0;
    // The bucket as the earth meets it, where not its own mesh: triangles in its frame (x, y, z a vertex).
    std::vector<double> bucket_shell;
    // The tracks as the physics sees them (RigTracks): ground contacts (machine space, y 0) under each
    // roller, idler and sprocket; the shoe's width; the idler (front) and sprocket (rear) centres and the
    // track's outer radius round them.
    struct Round {
        double y = 0, z = 0, r = 0;
    };
    std::vector<Vec3> contacts;
    double shoe_width = 0;
    Round idler, sprocket;
    double rest_boom = 0, rest_stick = 0, rest_bucket = 0;
    // The undercarriage.
    struct Wheel {
        int obj = -1;
        double r = 0;
        bool left = false;
    };
    std::vector<Wheel> wheels;
    std::vector<Vec2> loop;
    std::vector<double> cum;
    double loop_len = 0, pitch = 0, half_span = 0;
    int n_shoes = 0, chain = -1;
    /// A hydraulic breaker in the bucket's place (breaker_rig.hpp): its chisel, a part of its own that is driven `stroke` up
    /// into the housing and struck down again; and a tool's two hoses from the stick, laid as they hang between their ends.
    struct Breaker {
        int chisel = -1;
        Vec3 chisel_at;           // in the tool's frame, struck out
        double stroke = 0, up = 0;  // m; how far up it is now, 0..1
    };
    std::optional<Breaker> breaker;
    struct Hoses {
        struct Hose { Vec3 a, b; std::vector<int> pieces; };  // ends: on the stick, on the tool
        std::array<Hose, 2> hoses;
        Vec3 leave, arrive;       // the ways they leave the stick and reach the tool, each in its frame
        double slack = 0;
        std::array<double, 2> throb{0, 0};  // how far each is kicked out by the oil's pulse (m)
    };
    std::optional<Hoses> hoses;
    /// A mount for one of two grapples in the bucket's place (rock_handler_rig.hpp): the rock grapple, the sorting grapple.
    struct Grapple {
        struct Tool {
            int root = -1, rotor = -1;  // the coupling; what the rotator turns, with
            std::array<int, 2> jaw{-1, -1};  // its jaws: the forward one and the one towards the cab, at rotation 0 closed,
            std::array<Vec3, 2> hinge;       // each at its hinge (the rotor's frame)
            Vec3 tip;            // the forward jaw's points, from its hinge
            double open = 0;     // rad: as far as a jaw opens
            double half_w = 0;
            std::vector<std::vector<float>> housing;                // convex solids, in the rotor's frame, and
            std::array<std::vector<std::vector<float>>, 2> solids;  // each jaw's, in its own
        };
        std::array<Tool, 2> tools;
        int on = 0;        // the one it carries
        double turn = 0;   // the rotator
        std::array<double, 2> open{0.45, 0.45};  // how far each jaw is open (rad)
        const Tool& tool() const { return tools[size_t(on)]; }
    };
    std::optional<Grapple> grapple;
    /// The part the tool's body in the physics follows.
    int tool_node() const { return grapple ? grapple->tool().rotor : bucket; }
    void pose_grapple() {
        if (!grapple) return;
        for (int k = 0; k < 2; ++k) {
            const auto& t = grapple->tools[size_t(k)];
            rig.at(t.root).visible = k == grapple->on;
            rig.set_rotation_y(t.rotor, grapple->turn);
            rig.set_rotation_x(t.jaw[0], -three::jmin(grapple->open[0], t.open));
            rig.set_rotation_x(t.jaw[1], three::jmin(grapple->open[1], t.open));
        }
    }
    bool links = false;  // the shoes are chain links, each from pin to pin with its outside up (else centred on the loop, outside down)

    static double pitch_of(const Vec3& v) { return js::atan2(v.y, v.z); }
    static Vec3& enlarge(Vec3& v) {
        const double ax = std::fabs(v.x);
        if (ax > UC_INNER) v.x = three::sign(v.x) * (UC_INNER + (ax - UC_INNER) * UC_WIDEN);
        v.y = TRACK_BOTTOM_Y + (v.y - TRACK_BOTTOM_Y) * UC_TALL;
        v.z *= UC_LONG;
        return v;
    }
    static void enlarge(Geo& g) {
        for (size_t i = 0; i + 3 <= g.position.size(); i += 3) {
            Vec3 v{g.position[i], g.position[i + 1], g.position[i + 2]};
            enlarge(v);
            g.position[i] = float(v.x);
            g.position[i + 1] = float(v.y);
            g.position[i + 2] = float(v.z);
        }
    }
    /// Joints: the bucket's linkage, then every cylinder between its pins (update()).
    void update() {
        Vec3 bS = b0_local;
        bS.apply_quaternion(Quat{}.set_from_axis_angle(Vec3{1, 0, 0}, rig.at(bucket).euler.x));
        bS.add(pS);
        const double dz = bS.z - rS.z, dy = bS.y - rS.y, d = js::hypot({dz, dy});
        if (d > 1e-6 && d < r_rock + r_link && d > std::fabs(r_rock - r_link)) {
            const double a = (r_rock * r_rock - r_link * r_link + d * d) / (2 * d);
            const double h = std::sqrt(three::jmax(0, r_rock * r_rock - a * a));
            const double mz = rS.z + (a * dz) / d, my = rS.y + (a * dy) / d;
            const Vec3 c1{0, my + (h * dz) / d, mz - (h * dy) / d}, c2{0, my - (h * dz) / d, mz + (h * dy) / d};
            auto d2 = [](const Vec3& p, const Vec3& q) {
                const double x = p.x - q.x, y = p.y - q.y, z = p.z - q.z;
                return x * x + y * y + z * z;
            };
            const Vec3 j = d2(c1, j_prev) < d2(c2, j_prev) ? c1 : c2;
            j_prev = j;
            Vec3 jr = j;
            rig.set_rotation_x(rocker, -(pitch_of(jr.sub(rS)) - rock_ang0));
            rig.at(hlink).position = bS;
            Vec3 jb = j;
            rig.set_rotation_x(hlink, -(pitch_of(jb.sub(bS)) - link_ang0));
        }
        if (breaker) {
            rig.at(breaker->chisel).position = breaker->chisel_at;
            rig.at(breaker->chisel).position.y += breaker->stroke * breaker->up;
        }
        if (hoses) lay_hoses();
        pose_grapple();
        rig.update_world();
        for (const auto& cy : cyls) {
            Vec3 t = cy.end_local;
            t.apply_matrix4(rig.at(cy.end_obj).world);
            Mat4 inv = rig.at(cy.parent).world;
            inv.invert();
            t.apply_matrix4(inv);
            Vec3 t2 = t;
            t2.sub(cy.base);
            const double len = t2.length();
            Node& o = rig.at(cy.obj);
            o.position = cy.base;
            o.quaternion.set_from_unit_vectors(Vec3{0, 0, 1}, t2.normalize());
            if (cy.rod >= 0) {
                rig.at(cy.rod).position = t;
                rig.at(cy.rod).quaternion = o.quaternion;
            } else {
                o.scale.set(1, 1, len / cy.len0);
            }
        }
    }
    void lay_hoses() {
        Hoses& b = *hoses;
        const Quat turn = Quat{}.set_from_axis_angle(Vec3{1, 0, 0}, rig.at(bucket).euler.x);
        Vec3 da = b.leave, db = b.arrive;
        da.normalize();
        db.apply_quaternion(turn).normalize();
        for (size_t s = 0; s < 2; ++s) {
            const Hoses::Hose& h = b.hoses[s];
            Vec3 end = h.b;
            end.apply_quaternion(turn).add(pS);
            const double d = end.distance_to(h.a), k = three::jmax(0.45 * d, b.slack - 0.35 * d);
            Vec3 c1 = h.a, c2 = end;
            c1.add_scaled(da, k * 0.9);
            c2.add_scaled(db, -k * 0.75);
            const size_t n = h.pieces.size();
            auto at = [&](size_t i) {
                const double t = double(i) / double(n), u = 1 - t;
                Vec3 p{0, 0, 0};
                p.add_scaled(h.a, u * u * u).add_scaled(c1, 3 * t * u * u).add_scaled(c2, 3 * t * t * u).add_scaled(end, t * t * t);
                p.x += b.throb[s] * 4 * t * u;
                return p;
            };
            Vec3 from = at(0);
            for (size_t i = 0; i < n; ++i) {
                const Vec3 to = at(i + 1);
                Vec3 way = to;
                way.sub(from);
                const double len = way.length();
                Node& o = rig.at(h.pieces[i]);
                o.position = from;
                o.position.add(to).multiply_scalar(0.5);
                o.quaternion.set_from_unit_vectors(Vec3{0, 1, 0}, way.divide_scalar(three::jmax(len, 1e-6)));
                o.scale.set(1, len * 1.06, 1);
                from = to;
            }
        }
    }
    void sample(double u, Vec2& out, Vec2& tan) const {
        u = std::fmod(std::fmod(u, loop_len) + loop_len, loop_len);
        size_t lo = 0, hi = cum.size() - 1;
        while (hi - lo > 1) {
            const size_t mid = (lo + hi) >> 1;
            if (cum[mid] <= u) lo = mid;
            else hi = mid;
        }
        const double f = (u - cum[lo]) / three::jmax(1e-9, cum[hi] - cum[lo]);
        out = loop[lo];
        out.x += (loop[hi].x - out.x) * f;
        out.y += (loop[hi].y - out.y) * f;
        tan = loop[hi];
        tan.sub(loop[lo]).normalize();
    }
    /// The track shoes round their loops and the wheels turned, for each side's phase (m).
    void tracks(double phase_left, double phase_right) {
        auto& inst = rig.meshes[size_t(rig.at(chain).mesh)].instances;
        size_t i = 0;
        for (bool left : {true, false}) {
            const double ph = left ? phase_left : phase_right, x = left ? half_span : -half_span;
            for (int k = 0; k < n_shoes; ++k) {
                Vec2 p2, t2;
                sample(k * pitch + ph, p2, t2);
                double ang = js::atan2(t2.y, -t2.x);
                if (links) {
                    Vec2 q2;
                    sample((k + 1) * pitch + ph, q2, t2);
                    ang = -js::atan2(q2.y - p2.y, q2.x - p2.x);
                    p2.add(q2).multiply_scalar(0.5);
                }
                Quat q;
                q.set_from_axis_angle(Vec3{1, 0, 0}, ang);
                Mat4 m;
                m.compose(Vec3{x, p2.y, p2.x}, q, Vec3{1, 1, 1});
                for (int e = 0; e < 16; ++e) inst[i][size_t(e)] = float(m.e[size_t(e)]);
                ++i;
            }
            for (const auto& w : wheels)
                if (w.left == left) rig.set_rotation_x(w.obj, ph / w.r);
        }
    }
};

namespace excavator_detail {
struct Box {
    Vec3 min{INFINITY, INFINITY, INFINITY}, max{-INFINITY, -INFINITY, -INFINITY};
    bool empty() const { return max.x < min.x || max.y < min.y || max.z < min.z; }
    void expand(const Vec3& p) {
        min.set(three::jmin(min.x, p.x), three::jmin(min.y, p.y), three::jmin(min.z, p.z));
        max.set(three::jmax(max.x, p.x), three::jmax(max.y, p.y), three::jmax(max.z, p.z));
    }
    void unite(const Box& b) {
        min.set(three::jmin(min.x, b.min.x), three::jmin(min.y, b.min.y), three::jmin(min.z, b.min.z));
        max.set(three::jmax(max.x, b.max.x), three::jmax(max.y, b.max.y), three::jmax(max.z, b.max.z));
    }
    Vec3 centre() const {
        if (empty()) return {};
        Vec3 c;
        c.add_vectors(min, max);
        return c.multiply_scalar(0.5);
    }
};
/// Box3.setFromObject for a mesh: its geometry's box (every vertex) through its world matrix.
inline Box object_box(const render::RawPart& m) {
    Box g;
    const auto& p = m.vertex_position;
    for (size_t i = 0; i + 3 <= p.size(); i += 3) g.expand(Vec3{p[i], p[i + 1], p[i + 2]});
    if (g.empty()) return g;
    Mat4 w;
    for (int k = 0; k < 16; ++k) w.e[size_t(k)] = m.world[size_t(k)];
    Box out;
    for (int c = 0; c < 8; ++c) {
        Vec3 v{c & 4 ? g.max.x : g.min.x, c & 2 ? g.max.y : g.min.y, c & 1 ? g.max.z : g.min.z};
        out.expand(v.apply_matrix4(w));
    }
    Box r;
    r.unite(out);
    return r;
}
inline std::vector<int> range(int a, int b) {
    std::vector<int> r;
    for (int i = a; i <= b; ++i) r.push_back(i);
    return r;
}
inline Geo merge(const std::vector<Geo>& gs) {
    Geo m;
    for (const auto& g : gs) {
        m.position.insert(m.position.end(), g.position.begin(), g.position.end());
        m.colour.insert(m.colour.end(), g.colour.begin(), g.colour.end());
        m.normal.insert(m.normal.end(), g.normal.begin(), g.normal.end());
    }
    return m;
}
}  // namespace excavator_detail

inline std::optional<ExcavatorRig> load_excavator_rig(const std::string& path, std::string* err = nullptr) {
    using X = ExcavatorRig;
    using namespace excavator_detail;
    auto loaded = render::load_parts(path, err);
    if (!loaded) return std::nullopt;
    const auto& meshes = *loaded;
    if (meshes.size() != 267) {
        if (err) *err = path + ": unexpected excavator model (" + std::to_string(meshes.size()) + " meshes)";
        return std::nullopt;
    }
    enum Part { UNDER, HOUSE, BOOM, STICK, BUCKET, ROCKER, HLINK, CYL_BOOM_L, CYL_BOOM_R, CYL_STICK, CYL_BUCKET, NONE };
    std::vector<Part> part_of(meshes.size(), NONE);
    auto set = [&](std::initializer_list<int> ids, Part p) {
        for (int i : ids) part_of[size_t(i)] = p;
    };
    set({2, 26, 28, 84, 27, 41, 42, 51, 52, 46, 34, 35, 92, 93, 222, 265, 266}, BOOM);
    set({30, 37, 38, 96, 95, 53, 223, 224, 54, 57, 58, 60, 94}, STICK);
    set({33, 59}, BUCKET);
    set({29, 39}, ROCKER);
    set({40, 55, 56}, HLINK);
    set({31, 99, 167}, CYL_BOOM_L);
    set({49, 98, 166}, CYL_BOOM_R);
    set({36, 97}, CYL_STICK);
    set({32, 100}, CYL_BUCKET);
    Box under_box;
    for (size_t i = 0; i < meshes.size(); ++i) {
        const Box b = object_box(meshes[i]);
        const Vec3 c = b.centre();
        if (part_of[i] == NONE) {
            if (c.z < -12 && c.y < 3.3) part_of[i] = BUCKET;
            else if (c.z < -13.5) part_of[i] = STICK;
            else if (c.y < 1.0) part_of[i] = UNDER;
            else part_of[i] = HOUSE;
        }
        if (part_of[i] == UNDER) under_box.unite(b);
    }
    const double s = X::TRACK_LENGTH_M / (under_box.max.z - under_box.min.z);
    const double cx = (under_box.min.x + under_box.max.x) / 2, cz = (under_box.min.z + under_box.max.z) / 2;
    const double y_off = X::TRACK_BOTTOM_Y - s * under_box.min.y;
    const Mat4 G = Mat4{}
                       .make_translation(0, y_off, 0)
                       .multiply(Mat4{}.make_rotation_y(3.141592653589793))
                       .multiply(Mat4{}.make_scale(s, s, s))
                       .multiply(Mat4{}.make_translation(-cx, 0, -cz));
    auto P = [&](double y, double z, double x = 0) {
        Vec3 v{x, y, z};
        return v.apply_matrix4(G);
    };
    Vec3 swing_pivot{-0.06, 1.38, 8.15};
    swing_pivot.apply_matrix4(G);
    const Vec3 foot = P(5.5, 7.4), bs = P(19.51, -16.51), pb = P(4.45, -15.29);
    const Vec3 R = P(8.26, -15.99), J0 = P(6.73, -18.15), B0 = P(3.62, -17.45);

    X x;
    Rig& r = x.rig;
    x.under = r.group(0);
    x.house = r.group(0);
    {
        Node& h = r.at(x.house);
        h.position = swing_pivot;
        h.position.y += (X::UC_TALL - 1) * (swing_pivot.y - X::TRACK_BOTTOM_Y);
    }
    auto offset = [](const Vec3& a, const Vec3& b) {
        Vec3 v = a;
        return v.sub(b);
    };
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
    const Vec3 pivot_of[7] = {Vec3{}, swing_pivot, foot, bs, pb, R, B0};
    const int group_of[7] = {x.under, x.house, x.boom, x.stick, x.bucket, x.rocker, x.hlink};

    auto baked = [&](const render::RawPart& m) {
        Geo g;
        g.position = m.position;
        g.normal = m.normal;
        Mat4 w;
        for (int k = 0; k < 16; ++k) w.e[size_t(k)] = m.world[size_t(k)];
        g.apply_matrix4(w).apply_matrix4(G);
        if (g.normal.empty()) g.compute_vertex_normals();
        const size_t n = g.position.size() / 3;
        g.colour.resize(n * 3);
        for (size_t i = 0; i < n * 3; ++i) g.colour[i] = m.colour.empty() ? 1.f : m.colour[i];
        RepaintOptions o;
        o.hue0 = 30;
        o.hue1 = 70;
        o.paint_v = 0.95;
        o.grey_scale = 0.55;
        o.ground_y = X::TRACK_BOTTOM_Y;
        o.dirt_height = 1.4;
        o.tint = Rgb{m.base_colour[0], m.base_colour[1], m.base_colour[2]};
        repaint(g, o);
        return g;
    };
    const Material paint = paint_material();
    auto add_merged = [&](int parent, const std::vector<Geo>& list) {
        if (list.empty()) return -1;
        return r.mesh(parent, merge(list), paint, true, true);
    };

    std::set<int> track_only;
    for (int i : range(62, 83)) track_only.insert(i);
    for (int i : range(101, 128)) track_only.insert(i);
    for (int i : range(170, 219)) track_only.insert(i);
    struct WheelSet {
        std::vector<int> ids;
        int kind;  // 0 sprocket, 1 idler, 2 roller, 3 carrier
    };
    std::vector<WheelSet> wheel_sets;
    {
        std::vector<int> a{130, 131};
        for (int i : range(154, 161)) a.push_back(i);
        a.push_back(231);
        wheel_sets.push_back({a, 0});
        std::vector<int> b{221, 246};
        for (int i : range(249, 256)) b.push_back(i);
        b.push_back(262);
        wheel_sets.push_back({b, 0});
        wheel_sets.push_back({{129, 261}, 1});
        wheel_sets.push_back({{220, 232}, 1});
        std::vector<int> rollers = range(145, 151);
        for (int i : range(236, 242)) rollers.push_back(i);
        for (int i : rollers) wheel_sets.push_back({{i}, 2});
        for (int i : {4, 233, 234, 235}) wheel_sets.push_back({{i}, 3});
    }
    for (const auto& w : wheel_sets)
        for (int i : w.ids) track_only.insert(i);

    std::vector<std::vector<Geo>> lists(11);
    for (size_t i = 0; i < meshes.size(); ++i) {
        if (track_only.count(int(i))) continue;
        Geo g = baked(meshes[i]);
        if (part_of[i] == UNDER) X::enlarge(g);
        lists[size_t(part_of[i])].push_back(std::move(g));
    }
    for (int part = 0; part < 7; ++part) {
        const Vec3& pv = pivot_of[part];
        for (auto& g : lists[size_t(part)]) g.translate(-pv.x, -pv.y, -pv.z);
        add_merged(group_of[part], lists[size_t(part)]);
    }

    // Bucket tip (bucket-local), for the rest angles.
    double far_d = -1;
    for (const auto& g : lists[BUCKET])
        for (size_t i = 0; i + 3 <= g.position.size(); i += 3) {
            const double d = js::pow(g.position[i + 1], 2) + js::pow(g.position[i + 2], 2);
            if (d > far_d) {
                far_d = d;
                x.tip_local = Vec3{0, g.position[i + 1], g.position[i + 2]};
            }
        }

    // The bucket's box, its cavity and opening (excavatorModel.ts).
    {
        Box bb;
        for (const auto& g : lists[BUCKET]) {
            Box gb;
            for (size_t i = 0; i + 3 <= g.position.size(); i += 3) gb.expand(Vec3{g.position[i], g.position[i + 1], g.position[i + 2]});
            bb.unite(gb);
        }
        x.mouth_local = bb.centre();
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
        x.bucket_width = bb.max.x - bb.min.x;
    }

    struct CylDef {
        Part key;
        double cx;
        int parent;
        Vec3 parent_pivot;
        double base[2];
        int end_obj;
        Vec3 end_pivot;
        double end[2];
    };
    const CylDef defs[4] = {{CYL_BOOM_L, 1.85, x.house, swing_pivot, {3.11, 3.95}, x.boom, foot, {15.81, -0.5}},
                            {CYL_BOOM_R, -0.79, x.house, swing_pivot, {3.11, 3.95}, x.boom, foot, {15.81, -0.5}},
                            {CYL_STICK, 0.52, x.boom, foot, {18.92, -2.91}, x.stick, bs, {23.11, -18.47}},
                            {CYL_BUCKET, 0.39, x.stick, bs, {19.49, -19.43}, x.rocker, R, {6.73, -18.15}}};
    for (const auto& d : defs) {
        const Vec3 a = P(d.base[0], d.base[1], d.cx), e = P(d.end[0], d.end[1], d.cx);
        Vec3 d0 = e;
        d0.sub(a);
        const double len0 = d0.length();
        Vec3 dn = d0;
        dn.normalize();
        Quat q0inv;
        q0inv.set_from_unit_vectors(dn, Vec3{0, 0, 1});
        auto& list = lists[size_t(d.key)];
        for (auto& g : list) {
            g.translate(-a.x, -a.y, -a.z);
            g.apply_quaternion(q0inv);
        }
        X::Cyl cy;
        cy.obj = r.group(d.parent);
        add_merged(cy.obj, list);
        cy.parent = d.parent;
        cy.base = offset(a, d.parent_pivot);
        cy.end_obj = d.end_obj;
        cy.end_local = offset(e, d.end_pivot);
        cy.len0 = len0;
        x.cyls.push_back(cy);
    }
    {
        const Vec3 boom_vec = offset(bs, foot), stick_vec = offset(pb, bs);
        x.rest_boom = X::pitch_of(boom_vec);
        x.rest_stick = X::pitch_of(stick_vec) - X::pitch_of(boom_vec);
        x.rest_bucket = X::pitch_of(x.tip_local) - X::pitch_of(stick_vec);
    }
    x.pS = offset(pb, bs);
    x.rS = offset(R, bs);
    x.b0_local = offset(B0, pb);
    const Vec3 j0S = offset(J0, bs), b0S = offset(B0, bs);
    x.r_rock = j0S.distance_to(x.rS);
    x.r_link = j0S.distance_to(b0S);
    x.rock_ang0 = X::pitch_of(offset(j0S, x.rS));
    x.link_ang0 = X::pitch_of(offset(j0S, b0S));
    x.j_prev = j0S;

    // ---- the undercarriage
    struct Info {
        double x, y, z, r;
    };
    std::vector<Info> kinds[4];
    for (const auto& w : wheel_sets) {
        Box b;
        b.unite(object_box(meshes[size_t(w.ids[0])]));
        Vec3 c = b.centre();
        c.apply_matrix4(G);
        X::enlarge(c);
        const double rr = (b.max.y - b.min.y) * s / 2 * X::UC_TALL;
        X::Wheel wh;
        wh.obj = r.group(x.under);
        r.at(wh.obj).position = c;
        std::vector<Geo> list;
        for (int i : w.ids) {
            Geo g = baked(meshes[size_t(i)]);
            X::enlarge(g);
            g.translate(-c.x, -c.y, -c.z);
            list.push_back(std::move(g));
        }
        add_merged(wh.obj, list);
        wh.r = rr;
        wh.left = c.x > 0;
        x.wheels.push_back(wh);
        kinds[w.kind].push_back({c.x, c.y, c.z, rr});
    }
    Geo shoe = baked(meshes[110]);
    X::enlarge(shoe);
    Box sb;
    for (size_t i = 0; i + 3 <= shoe.position.size(); i += 3) sb.expand(Vec3{shoe.position[i], shoe.position[i + 1], shoe.position[i + 2]});
    const Vec3 sc = sb.centre();
    shoe.translate(-sc.x, -sc.y, -sc.z);
    const double half_thick = (sb.max.y - sb.min.y) / 2, shoe_y = sc.y;
    x.half_span = std::fabs(sc.x);
    auto first_left = [](const std::vector<Info>& v) {
        for (const auto& i : v)
            if (i.x > 0) return i;
        return v.front();
    };
    const Info spr = first_left(kinds[0]), idl = first_left(kinds[1]);
    std::vector<Info> carriers;
    for (const auto& c : kinds[3])
        if (c.x > 0) carriers.push_back(c);
    std::stable_sort(carriers.begin(), carriers.end(), [](const Info& a, const Info& b) { return a.z - b.z < 0; });
    const double RR = (spr.y + idl.y) / 2 - shoe_y;
    std::vector<Vec2> pts;
    auto arc = [&](double cz, double cy, double a0, double a1) {
        const int n = 28;
        for (int k = 0; k <= n; ++k) {
            const double a = a0 + (a1 - a0) * (double(k) / n);
            pts.push_back(Vec2{cz + js::sin(a) * RR, cy - js::cos(a) * RR});
        }
    };
    arc(spr.z, spr.y, -0.0001, -3.141592653589793);
    const std::vector<Vec2> spr_arc = pts;  // reversed twice in the browser: the same order
    pts.clear();
    x.loop.push_back(Vec2{idl.z, idl.y - RR});
    for (const auto& p : spr_arc) x.loop.push_back(p);
    for (const auto& c : carriers) x.loop.push_back(Vec2{c.z, c.y + c.r + half_thick});
    arc(idl.z, idl.y, 3.141592653589793, 0);
    for (const auto& p : pts) x.loop.push_back(p);
    auto dist = [](const Vec2& a, const Vec2& b) {
        const double dx = a.x - b.x, dy = a.y - b.y;
        return std::sqrt(dx * dx + dy * dy);
    };
    x.cum.push_back(0);
    for (size_t k = 1; k < x.loop.size(); ++k) x.cum.push_back(x.cum[k - 1] + dist(x.loop[k], x.loop[k - 1]));
    x.loop_len = x.cum.back() + dist(x.loop.back(), x.loop.front());
    x.loop.push_back(x.loop.front());
    x.cum.push_back(x.loop_len);
    {
        const double q = x.loop_len / (0.82 * s), fl = std::floor(q);
        x.n_shoes = int(q - fl >= 0.5 ? fl + 1 : fl);
    }
    x.pitch = x.loop_len / x.n_shoes;
    // The contacts: rollers, idlers, sprockets (buildTracks' order), and the outer radius round the ends.
    for (int k : {2, 1, 0})
        for (const auto& o : kinds[k]) x.contacts.push_back(Vec3{o.x, 0, o.z});
    // The shoe's size as the browser reads it: its box recomputed after the shoe is centred (translate).
    Box sz;
    for (size_t i = 0; i + 3 <= shoe.position.size(); i += 3) sz.expand(Vec3{shoe.position[i], shoe.position[i + 1], shoe.position[i + 2]});
    x.shoe_width = sz.max.x - sz.min.x;
    const double bottom = shoe_y - (sz.max.y - sz.min.y) / 2;
    x.idler = {idl.y, idl.z, idl.y - bottom};
    x.sprocket = {spr.y, spr.z, spr.y - bottom};
    x.chain = r.mesh(x.under, std::move(shoe), paint, true, true);
    r.meshes.back().instances.assign(size_t(x.n_shoes) * 2, std::array<float, 16>{});
    x.tracks(0, 0);
    x.update();
    return x;
}

}  // namespace machines
