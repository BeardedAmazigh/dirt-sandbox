// The crawler dozers (src/dozer.ts: the BZ-24 bulldozer and the CZ-7 crawler dozer), ported step for step: a
// Crawler (crawler.hpp) with a straight blade on push arms. The blade's joints (lift, pitch, tilt) ramp to the
// commanded speed; with the lift key off, automatic blade control holds the cut depth below the native ground
// ahead and eases the blade up when the tracks slip under a cut. The blade works the ground directly
// (Terrain::blade_cut): what stands above its edge is shoved into a heap ahead that slumps, spills off the ends
// and over the top, and the machine feels the edge cutting, the heap dragged and rock under the edge. Clods
// break off the heap's crest as grains; stones in the soil turned up come through Stones (stones.hpp). The
// blade meeting another machine pushes it (tool_push.hpp), and a kinematic blade body follows the blade.
// The same doubles in the same order as the browser and the same f32 values into Rapier (tests/dozer_tests.cpp).
//
// Boulders (and, once the native world has them, logs) push back on the blade through its contact pairs
// (propReaction: the blade's collider meets only props, particles and debris); the stones come up as boulders
// through Stones::spawn_boulder where the world has them (scenery/boulders.hpp). Not here yet: track prints (drawing).
#pragma once

#include "machines/crawler.hpp"
#include "machines/dozer_rig.hpp"
#include "machines/stones.hpp"
#include "machines/tool_push.hpp"

#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace machines {

namespace dozer_detail {
constexpr double DEG = crawler_detail::DEG;
struct JointSpec { double min, max, speed, accel; };
/// Specific cutting resistance of native soil and of loose fill at the edge (Pa = N per m² of cut).
constexpr double CUT_NATIVE = 28000, CUT_LOOSE = 3000;
/// The heap ahead of the blade dragged over the ground: friction × its weight (N per m³).
constexpr double HEAP_N = 0.3 * 1600 * 9.81;

/// dozerGeometry: the dozer's tracks in the machine frame.
inline TrackLayout layout(const DozerSpec& s) {
    return {s.ride, s.half_span, s.shoe_w, {s.idler.y - s.ride, s.idler.z - s.z_mid, s.idler.r},
            {s.sprocket.y - s.ride, s.sprocket.z - s.z_mid, s.sprocket.r}};
}
inline double total_mass(const DozerSpec& s) {
    double m = s.frame_mass + s.blade_mass;
    double hull = 0;
    for (const auto& h : s.hull) hull += h.mass;
    return m + hull;
}
}  // namespace dozer_detail

class Dozer : public Crawler {
    friend struct DozerProbe;  // tests/dozer_tests.cpp reads the private state the browser's reference writes out

public:
    std::vector<sim::Bucket*> tools() override { return {&blade_h}; }
    DozerRig& rig;
    const DozerSpec& spec;
    /// The heap in front of the blade (m³), native ground cut (m³), stones turned up.
    double load = 0, moved = 0;
    int stones = 0;
    bool cutting = false;
    double relief = 0;
    /// The ripper (a dozer that has one): its arms below their raised rest and its shanks' lean (rad, rad/s); how deep its
    /// deepest tooth runs in the ground (m); native ground it has loosened (m³).
    std::array<double, 2> rip_j{0, 0}, rip_v{0, 0};
    double rip_depth = 0, ripped = 0;
    /// Joint angles and speeds: lift, pitch, tilt (rad, rad/s).
    std::array<double, 3> j{6 * dozer_detail::DEG, 0, 0}, jv{0, 0, 0};
    sim::Bucket& blade_h;
    DirtBody blade_body = DIRT_NONE;
    DirtCollider blade_collider = DIRT_NONE;

    Dozer(sim::World& world, Stones& stones_src, DozerRig& r, double x, double z, double yaw = 0)
        : Crawler(world, dozer_detail::layout(r.spec), {r.spec.travel.max_speed, r.spec.travel.turn_speed, r.spec.travel.motor_force,
                                                        r.spec.travel.power},
                  dozer_detail::total_mass(r.spec), r.spec.frame_mass, x, z, yaw),
          rig(r), spec(r.spec), blade_h(first_pose_and_attach(world, r)), grains_(world.grains()), stone_src_(stones_src) {
        using namespace dozer_detail;
        const DozerSpec& S = spec;
        joint_[0] = {S.lift_min * DEG, S.lift_max * DEG, S.lift_speed * DEG, 60 * DEG};
        joint_[1] = {S.pitch_min * DEG, S.pitch_max * DEG, S.pitch_speed * DEG, 40 * DEG};
        joint_[2] = {-S.tilt_max * DEG, S.tilt_max * DEG, S.tilt_speed * DEG, 30 * DEG};
        if (S.ripper) {
            rip_joint_[0] = {(S.ripper->min - S.ripper->max) * DEG, 0, S.ripper->speed * DEG, 50 * DEG};
            rip_joint_[1] = {-S.ripper->tilt * DEG, S.ripper->tilt * DEG, S.ripper->tilt_speed * DEG, 30 * DEG};
        }
        trunnion_ = Vec3{0, S.trunnion[0] - S.ride, S.trunnion[1] - S.z_mid};
        pin_ = Vec3{0, S.pin[0] - S.trunnion[0], S.pin[1] - S.trunnion[1]};
        edge_ = Vec3{0, S.edge[0] - S.pin[0], S.edge[1] - S.pin[1]};
        for (const auto& h : S.hull) {
            DirtColliderDesc c{DIRT_SHAPE_CUBOID, {float(h.half[0]), float(h.half[1]), float(h.half[2])},
                               {float(h.at[0]), float(h.at[1] - S.ride), float(h.at[2] - S.z_mid)}, {0, 0, 0, 1}, 1, 0.4f, 0,
                               DIRT_MASS_GIVEN, float(h.mass), 1, groups::crawler, nullptr, 0, 0};
            frames_.push_back(must(phys_.add_collider(body, c)));
        }
        // Mass only (the blade has its own collider).
        const double bz = trunnion_.z + pin_.z;
        DirtColliderDesc bm{DIRT_SHAPE_CUBOID, {float(S.blade_half_w * 0.7), 0.5f, 0.35f}, {0, float(trunnion_.y + pin_.y + 0.3), float(bz)},
                            {0, 0, 0, 1}, 1, 0.4f, 0, DIRT_MASS_GIVEN, float(S.blade_mass), 1, 0, nullptr, 0, 0};
        must(phys_.add_collider(body, bm));
        // The bucket shape was taken at the machine's first pose (syncVisual before attachBucket).
        DirtBodyDesc kd{DIRT_BODY_KINEMATIC_POSITION, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        blade_body = must(phys_.add_body(kd));
        const auto hull = blade_h.hull_points();
        if (!r.blade_hulls.empty()) {
            for (const auto& h : r.blade_hulls) {
                DirtColliderDesc hd{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool,
                                    h.data(), uint32_t(h.size() / 3), 0};
                const DirtCollider c = must(phys_.add_collider(blade_body, hd));
                if (blade_collider == DIRT_NONE) blade_collider = c;
                else wing_colliders_.push_back(c);
            }
        } else if (!hull.empty()) {
            DirtColliderDesc hd{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool,
                                hull.data(), uint32_t(hull.size() / 3), 0};
            blade_collider = must(phys_.add_collider(blade_body, hd));
        } else {
            DirtColliderDesc cd{DIRT_SHAPE_CUBOID, {float(S.blade_half_w), 0.9f, 0.3f}, {0, 0.9f, -0.2f}, {0, 0, 0, 1}, 1, 0.5f, 0,
                                DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool, nullptr, 0, 0};
            blade_collider = must(phys_.add_collider(blade_body, cd));
        }
        must(read_body());
        sync_visual();
        move_blade_body();
        prev_edge_ = edge_world();
    }

    Rig& model() override { return rig.rig; }
    double bucket_capacity() const { return spec.capacity; }
    const ToolPush* push() const { return push_ ? &*push_ : nullptr; }
    /// Share of the boulders' and stones' push-back on the blade that reaches the machine: 1 in the parity tests
    /// (the browser's); the native game's dozers take 0.45, so a pile of rocks in front of the blade no longer
    /// stalls them (a tuning the player asked for).
    double prop_relief = 1;
    /// The native game's settings (Driven): the tunings above and the ride fixes below. Off in the parity tests.
    void game_tuning() {
        prop_relief = 0.45;
        game_ = true;
        game_ride();
    }

    void step(double dt, const Input& in) override {
        must(read_body());
        const auto saved = j;
        const auto rip_saved = rip_j;
        if (spec.ripper) {
            drive(rip_joint_[0], rip_j[0], rip_v[0], in.aux2, dt);
            drive(rip_joint_[1], rip_j[1], rip_v[1], in.stick, dt);
        }
        drive(0, blade_control(in.boom, dt), dt);
        drive(1, -in.bucket, dt);
        drive(2, game_ && std::fabs(in.swing) < 0.05 ? level_blade() : in.swing, dt);
        relief = three::jmax(0, relief - dt);
        sync_visual();
        tracks(dt, in);
        bool stall = prop_reaction(dt);
        stall = machine_reaction(dt) || stall;
        const auto blade = blade_work(dt);
        stall = stall || blade.stall;
        cutting = blade.cutting;
        if (spec.ripper && rip(dt)) {  // on rock: no deeper
            rip_j = rip_saved;
            rip_v = {0, 0};
            sync_visual();
        }
        if (rip_depth > 0.05 && speed() > 0.05) cutting = true;
        if (stall) {
            j = saved;
            for (double& v : jv) v *= 0.3;
            relief = 0.15;
            sync_visual();
        }
        prev_edge_ = edge_world();
        move_blade_body();
        blade_h.world = blade_world();  // the grains read the blade's world matrix as it stands
    }

    void update_visual() override {
        (void)read_body();
        sync_visual();
        rig.tracks(belt_travel.data());
        rig.rig.update_world(&root);
        blade_h.world = blade_world();
    }

    void reset_contacts() {
        reset_tracks();
        prev_pen_ = 0;
        hold_ref_.reset();
    }

    void state(StateIo& io) override { io(j, jv, rip_j, rip_v); io.tally(moved, ripped, stones); }
    void restored() override {
        update_visual();
        place_tool(phys_, blade_body, blade_world());
        prev_edge_ = edge_world();
    }

private:
    struct Work { bool stall, cutting; };

    /// syncVisual and root.updateMatrixWorld(true) at the body's pose as read last.
    void sync_visual() {
        root_q_ = rotation();
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, root_q_, Vec3{1, 1, 1});
        rig.pose({j[0], j[1], j[2], rip_j[0], rip_j[1]});
        rig.rig.update_world(&root);
    }
    /// The blade's grains shape at the machine's first pose (the Crawler body is made, the joints at rest).
    sim::Bucket& first_pose_and_attach(sim::World& world, DozerRig& r) {
        must(read_body());
        j = {6 * dozer_detail::DEG, 0, 0};
        sync_visual();
        Mat4 inv = r.rig.at(r.blade).world;
        inv.invert();
        if (!r.blade_shell.empty()) return world.grains().attach_bucket(r.rig.at(r.blade).world, r.blade_shell, true);
        std::vector<double> tris;
        std::vector<int> stack{r.blade};
        while (!stack.empty()) {
            const int i = stack.back();
            stack.pop_back();
            const Node& n = r.rig.at(i);
            if (n.mesh >= 0 && r.rig.meshes[size_t(n.mesh)].instances.empty()) {
                Mat4 m;
                m.multiply_matrices(inv, n.world);
                const auto& pos = r.rig.meshes[size_t(n.mesh)].geo.position;
                for (size_t k = 0; k + 3 <= pos.size(); k += 3) {
                    Vec3 v{pos[k], pos[k + 1], pos[k + 2]};
                    v.apply_matrix4(m);
                    tris.insert(tris.end(), {v.x, v.y, v.z});
                }
            }
            for (size_t c = n.children.size(); c-- > 0;) stack.push_back(n.children[c]);
        }
        return world.grains().attach_bucket(r.rig.at(r.blade).world, tris, true);
    }
    const Mat4& blade_world() const { return rig.rig.at(rig.blade).world; }
    Vec3 blade_point(double x, double y, double z) const {
        Vec3 v{x, y, z};
        return v.apply_matrix4(blade_world());
    }
    Vec3 edge_world() const { return blade_point(0, 0, 0.1); }
    Vec3 arms() const {
        Vec3 a = trunnion_;
        return a.apply_matrix4(root);
    }
    void move_blade_body() {
        Vec3 p, s;
        Quat q;
        blade_world().decompose(p, q, s);
        const auto& e = blade_world().e;
        const float d[7] = {float(e[12]), float(e[13]), float(e[14]), float(q.x), float(q.y), float(q.z), float(q.w)};
        must(phys_.set_next_kinematic(std::span(&blade_body, 1), d));
    }

    void drive(int k, double cmd, double dt) {
        drive(joint_[size_t(k)], j[size_t(k)], jv[size_t(k)], cmd, dt);
    }
    static void drive(const dozer_detail::JointSpec& J, double& a, double& v, double cmd, double dt) {
        const double target = a + cmd * 10;
        const double want = three::clamp((target - a) * 6, -J.speed, J.speed);
        v += three::clamp(want - v, -J.accel * dt, J.accel * dt);
        a += v * dt;
        if (a < J.min) { a = J.min; v = 0; }
        if (a > J.max) { a = J.max; v = 0; }
    }
    /// How far ahead of the edge's middle a U-blade's edge is at `side` (0 on a straight blade).
    double wing(double side) const {
        const double o = std::fabs(side) - spec.wing_from;
        return o > 0 ? three::jmin(1, o / (spec.blade_half_w - spec.wing_from)) * spec.wing_out : 0;
    }

    /// The game's cross-slope control (as grade control on a real dozer): with the tilt keys off, the blade is tilted
    /// back to level. Otherwise a machine leaning a little cuts deeper on its low side, leans more, and pass after
    /// pass digs itself over on one track.
    double level_blade() const {
        const double drop = blade_point(spec.blade_half_w, 0, 0.1).y - blade_point(-spec.blade_half_w, 0, 0.1).y;
        const double off = drop / (2 * spec.blade_half_w);  // rad, about
        return std::fabs(off) < 0.004 ? 0 : three::clamp(LEVEL_SIGN * off / 0.6, -1, 1);
    }
    static constexpr double LEVEL_SIGN = -1;

    /// Automatic blade control: the lift command to use.
    double blade_control(double boom, double dt) {
        if (std::fabs(boom) > 0.05) { hold_ref_.reset(); return boom; }
        const auto ref = ground_ahead();
        if (!ref) { hold_ref_.reset(); return 0; }
        const double h = prev_edge_.y - *ref;
        if (!hold_ref_) { hold_ref_ = h; return 0; }
        const double slip_max = three::jmax(slip[0], slip[1]);
        if (slip_max > 0.25 && cut_.area_native > 0.05 && speed() < 1.2) *hold_ref_ += three::jmin(0.3, (slip_max - 0.25) * 0.6) * dt;
        const double err = h - *hold_ref_;
        if (std::fabs(err) < 0.01) return 0;
        const double arm = pin_.length() + edge_.length();
        return three::clamp((-err / arm) * 5 / 60, -1, 1);
    }

    /// Native ground (under any loose earth) a little ahead of the blade's edge, across its width.
    std::optional<double> ground_ahead() const {
        const Terrain& T = terrain_;
        const Vec3& e = prev_edge_;
        Vec3 f{0, 0, 1};
        f.apply_quaternion(root_q_);
        f.y = 0;
        if (f.length_sq() < 1e-6) return std::nullopt;
        f.normalize();
        const double a = 0.9, w = spec.blade_half_w * 0.6;
        double sum = 0;
        int n = 0;
        for (double o : {-w, 0.0, w}) {
            const double x = e.x + f.x * a - f.z * o, z = e.z + f.z * a + f.x * o;
            if (!Terrain::in_bounds(x, z, 2)) continue;
            const size_t i = T.index(int(js::round(Terrain::to_grid(x))), int(js::round(Terrain::to_grid(z))));
            sum += double(T.rock(i)) + double(T.soil(i));
            n++;
        }
        if (n == 0) return std::nullopt;
        return sum / n;
    }

    /// How much more the cylinders may lever the machine (1 level with the ground … 0 at 18° off it).
    double liftable() const {
        Vec3 up{0, 1, 0};
        up.apply_quaternion(rotation());
        const Terrain& T = terrain_;
        const double tx = pose_[0], tz = pose_[2], e = 3;
        Vec3 n{T.height_at(tx - e, tz) - T.height_at(tx + e, tz), 2 * e, T.height_at(tx, tz - e) - T.height_at(tx, tz + e)};
        n.normalize();
        return three::clamp(1 - js::acos(three::clamp(up.dot(n), -1, 1)) / 0.31, 0, 1);
    }

    Work blade_work(double dt);
    bool prop_reaction(double dt);
    bool rip(double dt);
    bool machine_reaction(double dt);
    bool tool_reaction(Vec3 force, const Vec3& at, double dt);
    void stone(double x, double z, double size, const Vec3& f, double v);

    double front_reach() const override { return trunnion_.z + pin_.z - D_.idler.z; }

    sim::GranularSim<Terrain>& grains_;
    Stones& stone_src_;
    std::array<dozer_detail::JointSpec, 3> joint_{};
    std::array<dozer_detail::JointSpec, 2> rip_joint_{};
    std::vector<DirtCollider> wing_colliders_;  // a U-blade's wings, beside blade_collider
    Vec3 trunnion_, pin_, edge_;
    terrain::BladeCut cut_{};
    Vec3 prev_edge_;
    Quat root_q_;
    double prev_pen_ = 0, blade_f_ = 0, spill_debt_ = 0;
    std::optional<double> hold_ref_;
    bool game_ = false;
    std::optional<ToolPush> push_;
    std::vector<PushShape> push_shapes_;
};

inline Dozer::Work Dozer::blade_work(double dt) {
    using namespace dozer_detail;
    Terrain& T = terrain_;
    const double idt = 1 / three::jmax(dt, 1e-4);
    const Vec3 edge = edge_world();
    Vec3 vel = edge;
    vel.sub(prev_edge_).multiply_scalar(idt);
    const Vec3 left = blade_point(spec.blade_half_w, 0, 0.1);
    const Vec3 right_p = blade_point(-spec.blade_half_w, 0, 0.1);
    const double top = blade_point(0, spec.blade_h, 0).y;
    Vec3 f{0, 0, 1};
    f.transform_direction(blade_world());
    f.y = 0;
    if (f.length_sq() < 1e-6) return {false, false};
    f.normalize();
    const double sx = -f.z, sz = f.x;
    const double sL = (left.x - edge.x) * sx + (left.z - edge.z) * sz, sR = (right_p.x - edge.x) * sx + (right_p.z - edge.z) * sz;
    const double slope = std::fabs(sL - sR) > 1e-3 ? (left.y - right_p.y) / (sL - sR) : 0;
    const double vf = vel.x * f.x + vel.z * f.z;
    terrain::BladeCut& out = cut_;
    const double ground = Terrain::in_bounds(edge.x, edge.z, 6) ? T.height_at(edge.x, edge.z) : -1e9;
    if (edge.y > ground + 2.5 || !Terrain::in_bounds(edge.x, edge.z, 6)) {
        out.heap = 0;
        load = 0;
        return {false, false};
    }
    T.blade_cut(edge.x, edge.z, f.x, f.z, spec.blade_half_w, 0.55, edge.y, slope, top, vf < -0.03 ? -1 : 1, out, spec.wing_from, spec.wing_out);
    load = out.heap;
    moved += out.native;
    bool stall = false;
    const Vec3 at_arms = arms();
    if (vf > 0.01) {
        const double ramp = three::jmin(1, vf / 0.15);
        const double F = (CUT_NATIVE * out.area_native + CUT_LOOSE * out.area_loose) * ramp + HEAP_N * out.heap * three::jmin(1, vf / 0.25);
        blade_f_ = F;
        impulse(-f.x * F * dt, 0, -f.z * F * dt, at_arms);
    } else if (vf < -0.01 && out.loose > 0) {
        const double F = HEAP_N * 0.3 * out.loose * idt * 0.5;
        impulse(f.x * three::jmin(F, 60000) * dt, 0, f.z * three::jmin(F, 60000) * dt, at_arms);
    }
    const double vy = vel.y;
    if (jv[0] < -0.01 && vy < -0.05 && out.area_native > 0.12 && vf < 0.25) {
        stall = true;
        const double Fb = three::jmin(0.55 * total_mass * 9.81, (-vy - 0.05) * 600000 + 0.2 * total_mass * 9.81);
        impulse(0, Fb * dt, 0, edge);
    }
    const double pen = out.on_rock;
    if (pen > 0) {
        const double up = three::jmin(three::jmin(pen, 0.15) * 2500000, spec.arm_force);
        const double back = vf > 0 ? three::jmin(pen * 4000000, spec.arm_force * 1.5) : 0;
        impulse(0, up * dt * liftable(), 0, edge);
        impulse(-f.x * back * dt, 0, -f.z * back * dt, at_arms);
        if (pen > 0.04 && pen > prev_pen_ + 1e-4) stall = true;
    }
    prev_pen_ = pen;

    // Stones in the soil the edge cut: out onto the heap.
    if (out.nv > 0) {
        const int n = stone_src_.due(out.nx / out.nv, out.nz / out.nv, out.nv);
        for (int k = 0; k < n; ++k) {
            const double size = stone_src_.size();
            const double s = (r_() * 2 - 1) * (spec.blade_half_w - 0.3);
            const double a = 0.45 + size + r_() * 0.4 + wing(s);
            stone(edge.x + f.x * a + sx * s, edge.z + f.z * a + sz * s, size, f, three::jmax(0, vf));
        }
    }
    // Clods breaking off the heap's crest and rolling down its face.
    if (vf > 0.15 && out.heap > 0.4) {
        spill_debt_ += three::jmin(1.5, out.heap / 4) * vf * 24 * dt;
        constexpr double CELL_AREA = Terrain::CELL * Terrain::CELL;
        while (spill_debt_ >= 1) {
            spill_debt_ -= 1;
            const double s = (r_() * 2 - 1) * (spec.blade_half_w - 0.3);
            const double a = 0.35 + r_() * 0.7 + wing(s);
            const double x = edge.x + f.x * a + sx * s, z = edge.z + f.z * a + sz * s;
            const int ix = int(js::round(Terrain::to_grid(x))), iz = int(js::round(Terrain::to_grid(z)));
            const size_t i = T.index(ix, iz);
            if (double(T.loose(i)) * CELL_AREA < sim::grain::VOL * 1.5) continue;
            const double h = T.height_at(x, z);
            if (h < edge.y + 0.5) continue;
            const double r1 = r_(), r2 = r_(), r3 = r_();
            if (!grains_.spill(x, h + sim::grain::R * 1.3, z, f.x * (vf + 0.5 + r1 * 0.6), 0.3 + r2 * 0.5, f.z * (vf + 0.5 + r3 * 0.6))) break;
            T.take(ix, iz, sim::grain::VOL / CELL_AREA);
        }
    }
    return {stall, out.native + out.loose > 0.002 || pen > 0};
}

inline void Dozer::stone(double x, double z, double size, const Vec3& f, double v) {
    Terrain& T = terrain_;
    if (!Terrain::in_bounds(x, z, 4)) return;
    const double y = T.height_at(x, z) + size * 1.05;
    const double kick = v + 0.3 + r_() * 0.5;
    const double up = 0.6 + r_() * 0.6;
    if (stone_src_.spawn(x, y, z, size, f.x * kick, up, f.z * kick)) stones++;
}

/// propReaction: boulders and logs the blade pushes push back, through its cylinders (capped: relief valves).
inline bool Dozer::prop_reaction(double dt) {
    Vec3 imp, at;
    int n = 0;
    for (size_t k = 0; k <= wing_colliders_.size(); ++k)
    for (const auto& c : tool_contacts(phys_, k == 0 ? blade_collider : wing_colliders_[k - 1])) {
        const double sgn = c.flipped ? -1 : 1, ji = c.impulse;
        if (ji <= 0) continue;
        imp.x -= double(c.normal[0]) * ji * sgn;
        imp.y -= double(c.normal[1]) * ji * sgn;
        imp.z -= double(c.normal[2]) * ji * sgn;
        at.x += c.point[0];
        at.y += c.point[1];
        at.z += c.point[2];
        ++n;
    }
    if (imp.length_sq() < 1e-6 || !n) return false;
    imp.multiply_scalar(prop_relief);
    return tool_reaction(imp.divide_scalar(three::jmax(dt, 1e-4)), at.divide_scalar(n), dt);
}

/// The ripper's shanks (as the grader's, MotorGrader::rip): below the native surface they break it loose, a furrow that
/// narrows with depth, and drag on the machine by how deep they run. The blade then moves the loose earth easily. On rock
/// they go no deeper (returns true).
inline bool Dozer::rip(double dt) {
    Terrain& T = terrain_;
    const Mat4& frame = rig.rig.at(rig.ripper_frame).world;
    rip_depth = 0;
    must(read_vel());
    const double sp = js::hypot({vel_[0], vel_[2]});
    Vec3 left{1, 0, 0};
    left.apply_quaternion(root_q_);
    double draft = 0;
    bool on_rock = false;
    int in_ground = 0;
    Vec3 at;
    for (const Vec3& tip : rig.ripper_tips) {
        Vec3 p = tip;
        p.apply_matrix4(frame);
        if (!Terrain::in_bounds(p.x, p.z, 3)) continue;
        // Moving, a tooth meets the ground just ahead of it: where it is, it has broken it already.
        const double a = sp < 0.05 ? 0 : 0.3 / sp;
        const size_t i = T.index(int(js::round(Terrain::to_grid(p.x + vel_[0] * a))), int(js::round(Terrain::to_grid(p.z + vel_[2] * a))));
        const double rock = T.rock(i), soil = T.soil(i), depth = rock + soil - p.y;
        if (depth <= 0) continue;
        if (p.y < rock - 0.02) on_rock = true;
        draft += spec.ripper->draft * three::jmin(depth, soil + 0.2);
        rip_depth = three::jmax(rip_depth, depth);
        at.add(p);
        in_ground++;
        if (sp < 0.05) continue;  // standing, a tooth only sinks in
        for (int o = -2; o <= 2; ++o) {
            const double d = o * Terrain::CELL;
            ripped += T.loosen(p.x + left.x * d, p.z + left.z * d, p.y + std::fabs(d) * 0.9);
        }
    }
    if (draft > 0 && sp > 0.02) {
        at.divide_scalar(in_ground);
        const double f = draft * three::jmin(1, sp / 0.2) * dt / sp;
        impulse(-vel_[0] * f, 0, -vel_[2] * f, at);
        must(read_vel());
    }
    return on_rock && rip_v[0] < 0;
}

inline bool Dozer::machine_reaction(double dt) {
    if (push_shapes_.empty()) {
        push_shapes_ = {PushShape{"blade", {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, blade_collider, {}, {}}, {}, {}}};
        for (DirtCollider c : wing_colliders_) push_shapes_.push_back({"wing" + std::to_string(c), {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, c, {}, {}}, {}, {}});
        push_.emplace(phys_, pushed, spec.arm_force, std::vector<DirtBody>{body, blade_body});
    }
    PushShape& b = push_shapes_[0];
    Vec3 sc;
    blade_world().decompose(b.pos, b.rot, sc);
    const auto& e = blade_world().e;
    b.pos = Vec3{e[12], e[13], e[14]};
    for (size_t k = 1; k < push_shapes_.size(); ++k) { push_shapes_[k].pos = b.pos; push_shapes_[k].rot = b.rot; }
    const PushResult r = push_->step(push_shapes_, dt);
    if (r.force.length_sq() < 1e-6) return false;
    return tool_reaction(r.force, r.at, dt) || r.stall;
}

inline bool Dozer::tool_reaction(Vec3 force, const Vec3& at, double dt) {
    const double f = force.length();
    bool stall = false;
    if (f > spec.arm_force) { force.multiply_scalar(spec.arm_force / f); stall = true; }
    impulse(force.x * dt, 0, force.z * dt, arms());
    const double up = three::clamp(force.y, -0.15 * total_mass * 9.81, 0.33 * total_mass * 9.81) * liftable();
    impulse(0, up * dt, 0, at);
    return stall;
}

}  // namespace machines
