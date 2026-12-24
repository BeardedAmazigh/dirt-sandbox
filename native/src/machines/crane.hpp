// The wheeled cranes (src/crane.ts: the TC-16 truck crane and the MC-60 mobile crane), ported step for step: the
// carrier drives as the dump truck does (Chassis); the house slews about its turntable and the boom luffs about
// its foot, both colliders on the carrier's body placed each step where they point (so they move its centre of
// mass); the hook block a body of its own hung from the boom head on a rope joint (taut or slack, never
// stretched) that the winch pays out or reels in, made afresh when its length has changed; the hook taking hold
// of a loose body it is lowered onto (a ball joint where it touches it, over its balance point when in reach);
// the load-moment limiter (the boom's own rating, and a margin of the load that would tip the crane over the
// edge of its footing, on outriggers or on its tyres) stopping the motions that would overload it; the
// outriggers sliding out and their jacks pressing pads onto the ground, each a stiff damped spring that holds its
// spot sideways, levelling the crane with its tyres off the ground. The same doubles in the same order as the
// browser's JavaScript and the same f32 values into Rapier (tests/crane_tests.cpp).
//
// Not here yet: loose things to lift (props): the hook takes hold of any dynamic body
// it is allowed to, as in the browser.
//
// Machine frame: +Z forward, +X to the left, Y up; origin at axle height between the tandem axles (on the rear
// axle of a two-axle carrier).
#pragma once

#include "machines/chassis.hpp"
#include "machines/crane_rig.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_pow.hpp"
#include "terrain/js_trig.hpp"

#include <array>
#include <cmath>
#include <optional>
#include <span>
#include <unordered_set>
#include <vector>

namespace machines {

namespace crane_detail {
constexpr double DEG = 3.141592653589793 / 180;
/// Running gear (ChassisSpec) from a crane's measurements (crane.ts specFor).
inline ChassisSpec spec_for(const CraneGeometry::Spec& c) {
    ChassisSpec s;
    s.tyre = {{c.tyre_front.k, c.tyre_front.c}, {c.tyre_rear.k, c.tyre_rear.c}, 0.25, 0.4};
    const auto& d = c.drive;
    s.drive = {d.max_speed, d.max_reverse, d.force, d.power, d.spool, d.engine_brake, d.brake, d.lock, 300000, 200000, d.wheel_mass, d.all_wheel};
    s.frame_bottom = c.frame_bottom;
    s.plough[0] = c.plough[0];
    s.plough[1] = c.plough[1];
    s.corner_g = 0.18;
    return s;
}
struct Slew { double speed = 11 * DEG, accel = 9 * DEG; };
constexpr Slew SLEW{};
struct Luff { double up = 5 * DEG, down = 6 * DEG, accel = 10 * DEG; };
constexpr Luff LUFF{};
struct Hoist { double speed = 0.8, accel = 1.6, min = 1.3; };
constexpr Hoist HOIST{};
struct Outrigger {
    double beam_speed = 0.3, ram_speed = 0.14, ram_max = 0.9, clear = 0.08, pad = 0.07, k = 3.0e6, c = 2.4e5, mu = 0.7, k_lat = 1.5e6,
           c_lat = 1.2e5;
};
constexpr Outrigger OUTRIGGER{};
struct Rating { double outriggers = 0.85, tyres = 0.6; };
constexpr Rating RATING{};
constexpr double GRAB_RADIUS = 0.55;
inline Quat axis_angle(double x, double y, double z, double a) { Quat q; q.set_from_axis_angle(Vec3{x, y, z}, a); return q; }
inline double sign(double v) { return v > 0 ? 1 : v < 0 ? -1 : v; }
}  // namespace crane_detail

class TruckCrane : public Chassis {
    friend struct CraneProbe;  // tests/crane_tests.cpp reads the private state the browser's reference writes out

public:
    double swing_speed() const override { return slew_vel; }
    struct Leg {
        double ram = 0, n = 0, comp = 0;
        std::optional<double> comp_prev;
        double comp_rate = 0;
        std::optional<Vec3> anchor;
        bool hit = false;
        double reach = 0;
    };

    CraneRig& rig;
    DirtBody hook = DIRT_NONE;
    /// The load on the hook, if any.
    DirtBody load_body = DIRT_NONE;
    /// Bodies the hook will not take hold of (the machines).
    std::unordered_set<DirtBody> no_lift;
    std::vector<Leg> legs;
    double slew = 0, slew_vel = 0;
    double luff = 0, luff_vel = 0;
    /// Rope from the head sheaves to the hook block (m), and the winch's speed.
    double hoist = crane_detail::HOIST.min + 0.6, hoist_vel = 0;
    double beam = 0;
    /// What the limiter allows now (t) and whether it is stopping motions.
    double capacity = 0;
    bool overload = false;
    /// The hook block's pose as the visuals last read it (x, y, z, qx, qy, qz, qw).
    std::array<double, 7> hook_pose{0, 0, 0, 0, 0, 0, 1};
    Mat4 hook_world;

    TruckCrane(sim::World& world, CraneRig& r, double x, double z, double yaw = 0)
        : Chassis(world, crane_detail::spec_for(r.spec), r.kingpin_x, x, world.terrain().height_at(x, z) + r.wheels[0].radius - r.wheels[0].centre.y + 0.2, z, yaw),
          rig(r) {
        using namespace crane_detail;
        // The carrier's fixed solids (frame, deck, cab...), shaped for its approach and departure.
        for (const auto& b : r.spec.bodies) {
            std::vector<float> pts(b.hull.begin(), b.hull.end());
            add_hull(pts, float(b.mass), 0.5f, groups::vehicle);
        }
        // House and boom: placed each step where they point. The boom meets props and machines but not the ground.
        const Vec3 hb = r.house_box.half, bb = r.boom_box.half;
        DirtColliderDesc hd{DIRT_SHAPE_CUBOID, {float(hb.x), float(hb.y), float(hb.z)}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN,
                            float(r.spec.house), 1, groups::vehicle, nullptr, 0, 0};
        house_collider_ = must(phys_.add_collider(body, hd));
        DirtColliderDesc bd{DIRT_SHAPE_CUBOID, {float(bb.x), float(bb.y), float(bb.z)}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.4f, 0, DIRT_MASS_GIVEN,
                            float(r.spec.boom), 1, groups::vehicle_no_ground, nullptr, 0, 0};
        boom_collider_ = must(phys_.add_collider(body, bd));
        add_wheels(r.wheels);
        legs.resize(r.outriggers.size());
        sync_visual();
        update_crane_colliders();

        // The hook block hangs under the head on its ropes.
        const Vec3 tip = tip_world();
        const double hy = tip.y - hoist - r.hook_top;
        DirtBodyDesc kd{DIRT_BODY_DYNAMIC, {float(tip.x), float(hy), float(tip.z)}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0.15f, 1.5f, 0, 0};
        hook = must(phys_.add_body(kd));
        const double half = (r.hook_top - r.hook_throat) / 2 - 0.15;
        DirtColliderDesc cd{DIRT_SHAPE_CAPSULE, {float(half), 0.2f, 0}, {0, float((r.hook_top + r.hook_throat) / 2), 0}, {0, 0, 0, 1}, 1, 0.6f, 0,
                            DIRT_MASS_GIVEN, float(r.spec.hook_mass), 1, groups::vehicle, nullptr, 0, 0};
        must(phys_.add_collider(hook, cd));
        make_rope();
        update_visual();
    }

    Rig& model() override { return rig.rig; }
    /// Hook load (t), and what the limiter allows at this reach (t), for the panel.
    double load() { return load_body != DIRT_NONE ? body_mass(load_body) / 1000 : 0; }
    double bucket_capacity() const { return three::jmax(0.1, capacity); }
    /// Tonnes set down.
    double moved() const { return delivered_; }
    /// Set up on outriggers: beams out and every jack has been down on the ground (until they come up again).
    bool on_outriggers() const { return set_up_; }
    /// Horizontal reach from the slew axis to the head (m).
    double radius() const {
        const Vec3 t = tip_local();
        return js::hypot({t.x - rig.slew_axis.x, t.z - rig.slew_axis.z});
    }

    void step(double dt, const Input& in) override {
        using namespace crane_detail;
        must(read_body());
        steer_step(dt, in);
        limiter();
        // Slew: the boom must be up off its rest, clear of the cab.
        const auto& L = rig.spec;
        const bool can_slew = luff >= L.luff_clear - 1e-3;
        double swing = can_slew ? in.swing : 0;
        if (swing != 0 && blocked(slew + sign(swing) * (js::pow(slew_vel, 2) / (2 * SLEW.accel) + 2 * DEG), luff)) swing = 0;
        auto a = actuate(slew, slew_vel, slew + swing * 10, SLEW.speed, SLEW.accel, dt, -1e9, 1e9);
        slew = a[0]; slew_vel = a[1];
        if (!can_slew) slew_vel = 0;
        // Luff: down onto the rest only with the house facing forward.
        const bool fwd = std::fabs(js::atan2(js::sin(slew), js::cos(slew))) < 2 * DEG;
        const double min_luff = fwd ? 0 : three::jmin(L.luff_clear, luff);
        double boom_cmd = in.boom;
        if (boom_cmd < 0 && blocked(slew, luff - (js::pow(luff_vel, 2) / (2 * LUFF.accel) + 1 * DEG))) boom_cmd = 0;
        a = actuate(luff, luff_vel, luff + boom_cmd * 10, boom_cmd >= 0 ? LUFF.up : LUFF.down, LUFF.accel, dt, min_luff, L.luff_max);
        luff = a[0]; luff_vel = a[1];
        // Hoist: J reels in, L pays out. The winch takes up slack as it reels in.
        const double hoist_cmd = overload && load_body != DIRT_NONE && in.stick < 0 ? 0 : in.stick;
        const double want = hoist_cmd * HOIST.speed;
        hoist_vel += three::clamp(want - hoist_vel, -HOIST.accel * dt, HOIST.accel * dt);
        hoist = three::clamp(hoist + hoist_vel * dt, HOIST.min, L.hoist_max);
        if (hoist == HOIST.min || hoist == L.hoist_max) hoist_vel = 0;
        // Paying out onto the ground, the rope goes no slacker than this; reeling in takes up the slack at once.
        const double slack_to = hook_distance() + 0.3;
        if (hoist > slack_to && hoist_vel != 0) hoist = three::jmax(HOIST.min, slack_to);
        // Outriggers: T puts them out (beams, then jacks down); G brings them in (jacks, then beams).
        outrigger_control(dt, in.aux1);
        grab(in.bucket);

        sync_visual();
        update_wheel_colliders();
        update_crane_colliders();
        make_rope();
        tyres(dt, in);
        outrigger_forces(dt);
    }

    void update_visual() override {
        (void)read_body();
        sync_visual();
        wheel_visuals(rig.rig);
        rig.rig.update_world(&root);
        float hp[7];
        must(phys_.read_poses(std::span(&hook, 1), hp));
        for (int k = 0; k < 7; ++k) hook_pose[size_t(k)] = hp[k];
        hook_world.compose(Vec3{hp[0], hp[1], hp[2]}, Quat{hp[3], hp[4], hp[5], hp[6]}, Vec3{1, 1, 1});
        rig.hook.update_world(&hook_world);
        // Falls: from the head sheaves (either side) down to the hook block's sheave.
        const Vec3 tip = tip_local();
        const Quat hqm = house_quat();
        Vec3 across{1, 0, 0};
        across.apply_quaternion(hqm);
        const Vec3 hook_top = hook_point(rig.hook_top - 0.08);
        const Quat hq{hp[3], hp[4], hp[5], hp[6]};
        for (int k = 0; k < 2; ++k) {
            const double s = k ? 1 : -1;
            Vec3 a = tip;
            a.add_scaled(across, s * 0.27).apply_matrix4(root);
            Vec3 b{s * 0.1, 0, 0};
            b.apply_quaternion(hq).add(hook_top);
            set_rope(rig.ropes, k, a, b);
        }
        // Luffing ropes: back of the house to the block on the boom.
        const Vec3 lb = on_boom(rig.luff_block);
        for (int k = 0; k < 4; ++k) {
            const double x = -0.36 + k * 0.24;
            Vec3 a = rig.house_sheave;
            a.add(Vec3{x * 0.8 + 0.1, 0, 0}).apply_quaternion(hqm).add(rig.slew_axis).apply_matrix4(root);
            Vec3 b = lb;
            b.add_scaled(across, x).apply_matrix4(root);
            set_rope(rig.ropes, 2 + k, a, b);
        }
    }

    /// resetContacts: the tyres and pads forget their contacts, the load is let go, the hook comes back under the head.
    void reset_contacts() {
        Chassis::reset_contacts();
        if (sling_) {
            must(phys_.remove_joint(*sling_, true));
            sling_.reset();
            load_body = DIRT_NONE;
        }
        for (auto& l : legs) { l.comp_prev.reset(); l.comp_rate = 0; l.anchor.reset(); }
        const Vec3 tip = tip_world();
        const float pose[7] = {float(tip.x), float(tip.y - hoist - rig.hook_top), float(tip.z), 0, 0, 0, 1};
        must(phys_.set_poses(std::span(&hook, 1), pose, true));
        const float zero[6] = {0, 0, 0, 0, 0, 0};
        must(phys_.set_velocities(std::span(&hook, 1), zero, true));
    }

    /// What hung on the hook is let go in a saved game: the sling is not part of it.
    void state(StateIo& io) override {
        Chassis::state(io);
        for (auto& l : legs) io(l.ram, l.reach, l.hit);
        io(slew, slew_vel, luff, luff_vel, hoist, hoist_vel, beam);
        io.tally(delivered_);
        io(set_up_);
    }
    std::vector<DirtBody> moving_bodies() const override { return {body, hook}; }
    void let_go() override {
        grab(0);
        grab(1);
        grab(0);
        reset_contacts();
    }
    void restored() override {
        update_visual();
        update_wheel_colliders();
        update_crane_colliders();
        make_rope();
    }

    /// Rated net load (t) with the boom slewed and luffed as given.
    double capacity_at(double s, double l) {
        using namespace crane_detail;
        const Vec3 tip = tip_local(s, l);
        const double R = three::jmax(1, js::hypot({tip.x - rig.slew_axis.x, tip.z - rig.slew_axis.z}));
        double cap = three::jmin(rig.spec.rating_max, rig.spec.rating_moment / R) * 1000;
        // Footing, as a convex outline in the machine's ground plane (x, z): left front, round by the back.
        std::vector<std::array<double, 2>> foot;
        if (on_outriggers()) {
            for (int i : {0, 2, 3, 1}) {  // FL RL RR FR
                const Vec3 p = jack_local(size_t(i));
                foot.push_back({p.x, p.z});
            }
        } else {
            // Each tyre carries its load along its centre line (twin tyres: between the pair).
            const ChassisWheel* f0 = nullptr;
            const ChassisWheel* r0 = nullptr;
            double rz = std::numeric_limits<double>::infinity();
            for (const auto& w : wheels) {
                if (w.front) { if (!f0) f0 = &w; }
                else {
                    if (!r0) r0 = &w;
                    rz = three::jmin(rz, w.local.z);
                }
            }
            const double fz = f0->local.z, fx = std::fabs(f0->local.x), rx = std::fabs(r0->local.x);
            foot = {{fx, fz}, {rx, rz}, {-rx, rz}, {-fx, fz}};
        }
        // Centre of mass with the house and boom moved to where they'd be.
        const auto mp = must(phys_.read_mass_props(body));
        const double M = mp[0];
        const double margin = on_outriggers() ? RATING.outriggers : RATING.tyres;
        const Vec3 h_now = house_centre(), b_now = on_boom(rig.boom_box.centre);
        Vec3 c{mp[1], mp[2], mp[3]};
        c.multiply_scalar(M)
            .add_scaled(h_now, -rig.spec.house)
            .add_scaled(b_now, -rig.spec.boom)
            .add_scaled(house_centre(s), rig.spec.house)
            .add_scaled(on_boom(rig.boom_box.centre, s, l), rig.spec.boom)
            .divide_scalar(M);
        for (size_t k = 0; k < foot.size(); ++k) {
            const double ax = foot[k][0], az = foot[k][1], bx = foot[(k + 1) % foot.size()][0], bz = foot[(k + 1) % foot.size()][1];
            const double ex = bx - ax, ez = bz - az, len = js::hypot({ex, ez});
            // Outward distance from the edge.
            auto out = [&](double x, double z) { return ((z - az) * ex - (x - ax) * ez) / len; };
            const double lever = out(tip.x, tip.z), arm = -out(c.x, c.z);
            if (lever > 0.05) cap = three::jmin(cap, arm > 0 ? (margin * M * arm) / lever : 0);
        }
        return three::jmax(0, cap - rig.spec.hook_mass) / 1000;
    }

    // ---- crane geometry (machine frame)
    Quat house_quat(std::optional<double> s = std::nullopt) const { return crane_detail::axis_angle(0, 1, 0, s.value_or(slew)); }
    Quat boom_quat(std::optional<double> s = std::nullopt, std::optional<double> l = std::nullopt) const {
        Quat q = house_quat(s);
        return q.multiply(crane_detail::axis_angle(1, 0, 0, -l.value_or(luff)));
    }
    /// Boom foot (machine frame).
    Vec3 pivot(std::optional<double> s = std::nullopt) const {
        Vec3 o = rig.boom_pivot;
        return o.apply_quaternion(house_quat(s)).add(rig.slew_axis);
    }
    /// A point on the boom (boom frame) in the machine frame, for the boom as it is or as given.
    Vec3 on_boom(const Vec3& p, std::optional<double> s = std::nullopt, std::optional<double> l = std::nullopt) const {
        const Vec3 pv = pivot(s);
        Vec3 o = p;
        return o.apply_quaternion(boom_quat(s, l)).add(pv);
    }
    /// House's centre of mass (machine frame).
    Vec3 house_centre(std::optional<double> s = std::nullopt) const {
        Vec3 o = rig.house_box.centre;
        return o.apply_quaternion(house_quat(s)).add(rig.slew_axis);
    }
    Vec3 tip_local(std::optional<double> s = std::nullopt, std::optional<double> l = std::nullopt) const { return on_boom(rig.tip, s, l); }
    Vec3 tip_world() const {
        Vec3 o = tip_local();
        return o.apply_quaternion(rotation()).add(Vec3{pose_[0], pose_[1], pose_[2]});
    }

private:
    double body_mass(DirtBody b) { return must(phys_.read_mass_props(b))[0]; }

    void update_crane_colliders() {
        const Vec3 hc = house_centre();
        const Quat hq = house_quat();
        const float t[3] = {float(hc.x), float(hc.y), float(hc.z)}, q[4] = {float(hq.x), float(hq.y), float(hq.z), float(hq.w)};
        must(phys_.set_collider_local(house_collider_, t, q));
        Quat bq = boom_quat();
        const Vec3 c = on_boom(rig.boom_box.centre);
        bq.multiply(crane_detail::axis_angle(1, 0, 0, -rig.boom_rest));
        const float bt[3] = {float(c.x), float(c.y), float(c.z)}, bqf[4] = {float(bq.x), float(bq.y), float(bq.z), float(bq.w)};
        must(phys_.set_collider_local(boom_collider_, bt, bqf));
    }

    /// The hook block's pose as Rapier has it now.
    std::array<float, 7> hook_now() {
        std::array<float, 7> p{};
        must(phys_.read_poses(std::span(&hook, 1), p));
        return p;
    }
    /// A point on the hook block's axis (its frame y), world.
    Vec3 hook_point(double y) {
        const auto p = hook_now();
        Vec3 o{0, y, 0};
        return o.apply_quaternion(Quat{p[3], p[4], p[5], p[6]}).add(Vec3{p[0], p[1], p[2]});
    }
    double hook_distance() {
        const Vec3 tip = tip_world();
        return tip.distance_to(hook_point(rig.hook_top));
    }

    /// The rope joint between the head and the hook block: made afresh when the winch has moved it; the anchor on
    /// the boom follows the boom.
    void make_rope() {
        const Vec3 tip = tip_local();
        const float a1[3] = {float(tip.x), float(tip.y), float(tip.z)};
        if (rope_ && std::fabs(rope_len_ - hoist) < 0.004) {
            must(phys_.set_joint_anchors(*rope_, a1));
            return;
        }
        if (rope_) must(phys_.remove_joint(*rope_, true));
        rope_len_ = hoist;
        DirtJointDesc d{0, {a1[0], a1[1], a1[2]}, {0, float(rig.hook_top), 0}, {0, 0, 0}, float(hoist), 0, 0};
        rope_ = must(phys_.add_joint(d, body, hook, true));
    }

    /// U takes hold of what the hook is resting on or against; O lets it go.
    void grab(double cmd) {
        using namespace crane_detail;
        const bool pressed = cmd <= -0.5 && grab_prev_ > -0.5, released = cmd >= 0.5 && grab_prev_ < 0.5;
        grab_prev_ = cmd;
        if (released && sling_) {
            if (load_body != DIRT_NONE) delivered_ += body_mass(load_body) / 1000;
            must(phys_.remove_joint(*sling_, true));
            sling_.reset();
            load_body = DIRT_NONE;
            return;
        }
        if (!pressed || sling_) return;
        const Vec3 throat = hook_point(rig.hook_throat);
        std::vector<DirtBody> skip{body, hook};
        skip.insert(skip.end(), no_lift.begin(), no_lift.end());
        const float tc[3] = {float(throat.x), float(throat.y), float(throat.z)};
        const auto hits = must(phys_.ball_bodies(tc, float(GRAB_RADIUS), skip));
        const DirtBallHit* best = nullptr;
        double best_d = 0;
        Vec3 p;
        for (const auto& h : hits) {
            const Vec3 q{h.point[0], h.point[1], h.point[2]};
            const double d = q.distance_to(throat);
            if (!best || d < best_d) { best = &h; best_d = d; p = q; }
        }
        if (!best) return;
        const DirtBody b = best->body;
        // Slung over its balance point, as riggers would, when that is within reach of the hook.
        const Vec3 top{best->world_com[0], three::jmax(p.y, double(best->world_com[1])), best->world_com[2]};
        if (top.distance_to(throat) < 1.6) p = top;
        // Both ends of the sling start where they are: on the hook, the point's place in the hook block's frame.
        float bp[7];
        must(phys_.read_poses(std::span(&b, 1), bp));
        Vec3 at = p;
        at.sub(Vec3{bp[0], bp[1], bp[2]}).apply_quaternion(Quat{bp[3], bp[4], bp[5], bp[6]}.invert());
        const auto hp = hook_now();
        Vec3 on_hook = p;
        on_hook.sub(Vec3{hp[0], hp[1], hp[2]}).apply_quaternion(Quat{hp[3], hp[4], hp[5], hp[6]}.invert());
        DirtJointDesc d{1, {float(on_hook.x), float(on_hook.y), float(on_hook.z)}, {float(at.x), float(at.y), float(at.z)}, {0, 0, 0}, 0, 0, 0};
        sling_ = must(phys_.add_joint(d, hook, b, true));
        load_body = b;
    }

    /// Load-moment limiter: what the crane may lift where the boom points now.
    void limiter() {
        capacity = capacity_at(slew, luff);
        overload = load_body != DIRT_NONE && body_mass(load_body) / 1000 > capacity;
    }
    /// Whether a motion of the boom would take it where the load is more than it may lift.
    bool blocked(double s, double l) {
        if (load_body == DIRT_NONE) return false;
        const double ld = body_mass(load_body) / 1000, cap = capacity_at(s, l);
        return ld > cap && cap <= capacity + 1e-6;
    }

    // ---- outriggers
    /// T: the beams slide out, then the jacks come down until the tyres are clear, levelling it. G: jacks up, then beams in.
    void outrigger_control(double dt, double cmd) {
        using namespace crane_detail;
        bool all_bear = true, some_low = false, any_ram = false;
        for (const auto& l : legs) {
            all_bear = all_bear && l.n > 500;
            some_low = some_low || l.ram < 0.05;
            any_ram = any_ram || l.ram > 0.001;
        }
        if (beam > 0.99 && all_bear) set_up_ = true;
        if (beam < 0.99 || some_low) set_up_ = false;
        const double step = OUTRIGGER.ram_speed * dt;
        if (cmd > 0) {
            if (beam < 1) { beam = three::jmin(1, beam + OUTRIGGER.beam_speed * dt); return; }
            bool loaded = false;
            double gap = std::numeric_limits<double>::infinity();
            for (const auto& w : wheels) {
                loaded = loaded || w.n > 0;
                gap = three::jmin(gap, -w.comp);
            }
            const Quat rot = rotation();
            const Vec3 pos{pose_[0], pose_[1], pose_[2]};
            std::vector<double> ys(legs.size());
            for (size_t i = 0; i < legs.size(); ++i) {
                Vec3 p = jack_local(i);
                ys[i] = p.apply_quaternion(rot).add(pos).y;
            }
            double sum = 0;
            for (double y : ys) sum += y;
            const double mean = sum / double(ys.size());
            for (size_t i = 0; i < legs.size(); ++i) {
                Leg& l = legs[i];
                const bool touching = l.n > 500;
                bool ext = !touching || loaded || gap < OUTRIGGER.clear * cmd;
                if (touching && ys[i] > mean + 0.01) ext = false;  // high corner waits
                if (touching && ys[i] < mean - 0.01) ext = true;   // low corner comes up
                if (ext) l.ram = three::jmin(OUTRIGGER.ram_max + rig.ram_more, l.ram + step);
            }
        } else if (cmd < 0) {
            if (any_ram)
                for (auto& l : legs) l.ram = three::jmax(0, l.ram - step);
            else beam = three::jmax(0, beam - OUTRIGGER.beam_speed * dt);
        }
    }

    /// Jack barrel bottom (machine frame).
    Vec3 jack_local(size_t i) const {
        const auto& o = rig.outriggers[i];
        Vec3 out = o.jack;
        out.x = o.jack.x + (o.left ? 1 : -1) * beam * rig.stroke;
        return out;
    }

    /// Each jack presses its pad onto the ground: a stiff spring once the ram reaches it.
    void outrigger_forces(double dt) {
        using namespace crane_detail;
        const Vec3 pos{pose_[0], pose_[1], pose_[2]};
        const Quat rot = rotation();
        Vec3 up{0, 1, 0};
        up.apply_quaternion(rot);
        const Vec3 down{-up.x, -up.y, -up.z};
        for (size_t i = 0; i < legs.size(); ++i) {
            Leg& l = legs[i];
            const double reach = l.ram + OUTRIGGER.pad;
            Vec3 top = jack_local(i);
            top.apply_quaternion(rot).add(pos);
            Vec3 origin = top;
            origin.add_scaled(up, 0.1);
            const double len = 0.1 + reach + 0.4;
            float toi = -1;
            if (l.ram > 0.001) {
                const float ray[7] = {float(origin.x), float(origin.y), float(origin.z), float(down.x), float(down.y), float(down.z), float(len)};
                must(phys_.cast_rays_filtered(ray, true, groups::ground_query, body, std::span(&toi, 1)));
            }
            const bool hit = toi >= 0;
            const double dist = hit ? double(toi) - 0.1 : len;
            l.reach = three::jmin(reach, three::jmax(0, dist));
            l.comp = reach - dist;
            l.hit = hit && l.comp > 0;
            const double raw = l.hit && l.comp_prev ? (l.comp - *l.comp_prev) / dt : 0;
            l.comp_rate += (raw - l.comp_rate) * 0.5;
            if (l.hit) l.comp_prev = l.comp; else l.comp_prev.reset();
            if (!l.hit) {
                l.n = 0;
                l.anchor.reset();
                continue;
            }
            const double n = three::jmax(0, OUTRIGGER.k * l.comp + OUTRIGGER.c * l.comp_rate);
            l.n = n;
            Vec3 foot = top;
            foot.add_scaled(down, dist);
            // The pad holds its place on the ground sideways, up to its grip.
            if (!l.anchor) l.anchor = foot;
            float v[6];
            must(phys_.read_velocities(std::span(&body, 1), v));
            Vec3 rel = foot;
            rel.sub(pos);
            Vec3 w{v[3], v[4], v[5]};
            Vec3 vel{v[0], v[1], v[2]};
            vel.add(w.cross(rel));
            Vec3 lat = foot;
            lat.sub(*l.anchor).multiply_scalar(-OUTRIGGER.k_lat).add_scaled(vel, -OUTRIGGER.c_lat);
            lat.add_scaled(up, -lat.dot(up));
            const double lim = OUTRIGGER.mu * n;
            if (lat.length() > lim) {
                lat.normalize().multiply_scalar(lim);  // setLength
                l.anchor = foot;                       // it slides
            }
            Vec3 f = up;
            f.multiply_scalar(n).add(lat).multiply_scalar(dt);
            const float imp[6] = {float(f.x), float(f.y), float(f.z), float(foot.x), float(foot.y), float(foot.z)};
            must(phys_.apply_impulses(std::span(&body, 1), imp, true));
        }
    }

    // ---- visuals
    /// syncVisual: the root from the body and the rig posed (no world matrices).
    void sync_visual() {
        using namespace crane_detail;
        sync_root();
        const auto a = wheel_angles(steer);
        CranePose p;
        p.steer_l = a[0];
        p.steer_r = a[1];
        p.slew = slew;
        p.luff = luff;
        p.beam = beam;
        for (size_t i = 0; i < legs.size() && i < 4; ++i) p.rams[i] = legs[i].ram > 0.001 ? three::jmax(0, legs[i].reach - OUTRIGGER.pad) : 0;
        rig.pose(p);
    }

    DirtCollider house_collider_ = DIRT_NONE, boom_collider_ = DIRT_NONE;
    std::optional<DirtJoint> rope_, sling_;
    double rope_len_ = 0;
    double grab_prev_ = 0, delivered_ = 0;
    bool set_up_ = false;
};

}  // namespace machines
