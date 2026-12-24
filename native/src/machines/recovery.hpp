// The crawler recovery crane (src/recovery.ts: the RC-30), ported step for step: ~54 t on two tracks (Crawler),
// a house that slews right round and a short A-frame boom that luffs, both colliders on the body placed each step
// where they point (so they move its centre of mass); two hook blocks, bodies of their own, each on a rope joint
// from its sheaves (taut or slack, never stretched), both on the one winch; each hook taking hold of what its
// throat touches (hung level from both when both find the same thing; slung over its balance point when only one
// does and that is in reach); the load-moment limiter (the boom's rating, and a margin of what would tip the crane
// over the edge of its tracks) stopping the motions that would overload it. The same doubles in the same order as
// the browser's JavaScript and the same f32 values into Rapier (tests/recovery_tests.cpp).
//
// Not here yet: loose things to lift (props): the hooks take hold of any dynamic body
// they are allowed to, as in the browser.
//
// Machine frame: +Z forward, +X to the left, Y up; origin `ride` above the tracks' bottom.
#pragma once

#include "machines/crawler.hpp"
#include "machines/recovery_rig.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_pow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <span>
#include <limits>
#include <unordered_set>
#include <vector>

namespace machines {

namespace recovery_detail {
constexpr double DEG = 3.141592653589793 / 180;
/// RECOVERY_RC30 (recoveryModel.ts): what the rig does not carry.
struct Spec {
    double ride = 0.6, half_span = 1.29, shoe_w = 0.58;
    TrackLayout::Wheel idler{0.7, 2.85, 0.45}, sprocket{0.65, -2.72, 0.42};
    double luff_min = -27 * DEG, luff_max = 30 * DEG;
    struct Box { double half[3], at[3], mass; };
    Box hull[2] = {{{1.78, 0.36, 3.3}, {0, 1.17, -0.1}, 24000}, {{0.95, 0.2, 2.7}, {0, 0.66, 0}, 8000}};
    double frame_mass = 5500;
    Box house_box{{1.75, 0.98, 1.8}, {0.045, 2.63, -0.32}, 14000};
    double boom_half[3] = {1.2, 0.22, 2.35}, boom_mass = 2600;
    double hook_mass = 420;
    TrackDrive travel{2.4, 0.9, 340000, 280000};
    double hoist_min = 0.5, hoist_max = 10;
    double rating_max = 30, rating_moment = 100;
};
inline const Spec RC30{};
/// recoveryTracks: the tracks' layout in the machine frame.
inline TrackLayout tracks_of(const Spec& s) {
    return {s.ride, s.half_span, s.shoe_w, {s.idler.y - s.ride, s.idler.z, s.idler.r}, {s.sprocket.y - s.ride, s.sprocket.z, s.sprocket.r}};
}
inline double total_mass(const Spec& s) {
    double hull = 0;  // S.hull.reduce((m, h) => m + h.mass, 0)
    for (const auto& h : s.hull) hull += h.mass;
    return s.frame_mass + hull + s.house_box.mass + s.boom_mass;
}
struct Slew { double speed = 10 * DEG, accel = 8 * DEG; };
constexpr Slew SLEW{};
struct Luff { double up = 6 * DEG, down = 7 * DEG, accel = 12 * DEG; };
constexpr Luff LUFF{};
struct Hoist { double speed = 0.7, accel = 1.4; };
constexpr Hoist HOIST{};
constexpr double MARGIN = 0.75, GRAB_RADIUS = 0.6;
inline Quat axis_angle(double x, double y, double z, double a) { Quat q; q.set_from_axis_angle(Vec3{x, y, z}, a); return q; }
inline double sign(double v) { return v > 0 ? 1 : v < 0 ? -1 : v; }
}  // namespace recovery_detail

class RecoveryCrane : public Crawler {
    friend struct RecoveryProbe;  // tests/recovery_tests.cpp reads the private state the browser's reference writes out

public:
    double swing_speed() const override { return slew_vel; }
    struct Hook {
        DirtBody body = DIRT_NONE;
        std::optional<DirtJoint> rope;
        double rope_len = 0;
        std::optional<DirtJoint> sling;
        DirtBody load = DIRT_NONE;
        Mat4 world;  // the block's pose as the visuals last read it
    };

    RecoveryRig& rig;
    const recovery_detail::Spec& spec;
    /// Bodies the hooks will not take hold of (its own, and anything named by the game).
    std::unordered_set<DirtBody> no_lift;
    std::vector<Hook> hooks;
    double slew = 0, slew_vel = 0;
    double luff = 0, luff_vel = 0;
    /// Rope from the sheaves to each hook block (m), and the winch's speed.
    double hoist = 1.2, hoist_vel = 0;
    /// What the limiter allows now (t) and whether it is stopping motions.
    double capacity = 0;
    bool overload = false;

    RecoveryCrane(sim::World& world, RecoveryRig& r, double x, double z, double yaw = 0)
        : Crawler(world, recovery_detail::tracks_of(recovery_detail::RC30), recovery_detail::RC30.travel,
                  recovery_detail::total_mass(recovery_detail::RC30), recovery_detail::RC30.frame_mass, x, z, yaw, groups::vehicle),
          rig(r), spec(recovery_detail::RC30) {
        using namespace recovery_detail;
        const Spec& S = spec;
        // Its tracks are twice as long as their gauge: their ends bear lightly so it can still turn.
        turn_ease_ = 0.3;
        belly_w_ = 0.9;
        belly_y_ = 0.45 - S.ride;
        belly_z_ = {-2.4, -1.2, 0, 1.2, 2.4};
        const uint32_t vg = groups::vehicle;
        for (const auto& h : S.hull) {
            DirtColliderDesc c{DIRT_SHAPE_CUBOID, {float(h.half[0]), float(h.half[1]), float(h.half[2])},
                               {float(h.at[0]), float(h.at[1] - S.ride), float(h.at[2])}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN,
                               float(h.mass), 1, vg, nullptr, 0, 0};
            must(phys_.add_collider(body, c));
        }
        // House and boom: placed each step where they point. The boom meets props and machines but not the ground.
        const auto& hb = S.house_box.half;
        DirtColliderDesc hd{DIRT_SHAPE_CUBOID, {float(hb[0]), float(hb[1]), float(hb[2])}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN,
                            float(S.house_box.mass), 1, vg, nullptr, 0, 0};
        house_collider_ = must(phys_.add_collider(body, hd));
        DirtColliderDesc bd{DIRT_SHAPE_CUBOID, {float(S.boom_half[0]), float(S.boom_half[1]), float(S.boom_half[2])}, {0, 0, 0}, {0, 0, 0, 1}, 1,
                            0.4f, 0, DIRT_MASS_GIVEN, float(S.boom_mass), 1, groups::vehicle_no_ground, nullptr, 0, 0};
        boom_collider_ = must(phys_.add_collider(body, bd));
        must(read_body());
        sync_visual();
        update_crane_colliders();
        no_lift.insert(body);

        // The hook blocks hang under their sheaves.
        for (size_t i = 0; i < r.hooks.size(); ++i) {
            const Vec3 s = sheave_world(i);
            DirtBodyDesc kd{DIRT_BODY_DYNAMIC, {float(s.x), float(s.y - hoist), float(s.z)}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0.15f, 1.5f, 0, 0};
            Hook h;
            h.body = must(phys_.add_body(kd));
            const double th = r.throat[i];
            DirtColliderDesc cd{DIRT_SHAPE_CAPSULE, {float(three::jmax(0.05, -th / 2 - 0.12)), 0.16f, 0}, {0, float(th / 2), 0}, {0, 0, 0, 1}, 1,
                                0.6f, 0, DIRT_MASS_GIVEN, float(S.hook_mass), 1, vg, nullptr, 0, 0};
            must(phys_.add_collider(h.body, cd));
            no_lift.insert(h.body);
            hooks.push_back(h);
        }
        for (size_t i = 0; i < hooks.size(); ++i) make_rope(i);
        update_visual();
    }

    Rig& model() override { return rig.rig; }
    /// Hook bodies (for the game's lists of things that are part of a machine).
    std::vector<DirtBody> hook_bodies() const {
        std::vector<DirtBody> out;
        for (const auto& h : hooks) out.push_back(h.body);
        return out;
    }
    /// Load on the hooks (t), and what the limiter allows here (t), for the panel.
    double load() {
        double m = 0;
        for (DirtBody b : loads()) m += body_mass(b);
        return m / 1000;
    }
    double bucket_capacity() const { return three::jmax(0.1, capacity); }
    /// Tonnes set down.
    double moved() const { return delivered_; }
    /// Horizontal reach from the slew axis to the head (m).
    double radius() const {
        const Vec3 t = tip_local();
        return js::hypot({t.x - rig.slew_axis.x, t.z - rig.slew_axis.z});
    }

    void step(double dt, const Input& in) override {
        using namespace recovery_detail;
        must(read_body());
        // Parked, the hooks sleep with the crane (they hang still); running, they swing on their ropes.
        for (const auto& h : hooks) must(phys_.wake_up(std::span(&h.body, 1), true));
        limiter();
        const Spec& S = spec;
        // Slew: right round. Towards less capacity only within the rating.
        double swing = in.swing;
        if (swing != 0 && blocked(slew + sign(swing) * (js::pow(slew_vel, 2) / (2 * SLEW.accel) + 2 * DEG), luff)) swing = 0;
        auto a = actuate(slew, slew_vel, slew + swing * 10, SLEW.speed, SLEW.accel, dt, -1e9, 1e9);
        slew = a[0]; slew_vel = a[1];
        // Luff: lowering reaches further out.
        double boom_cmd = in.boom;
        if (boom_cmd < 0 && blocked(slew, luff - (js::pow(luff_vel, 2) / (2 * LUFF.accel) + 1 * DEG))) boom_cmd = 0;
        a = actuate(luff, luff_vel, luff + boom_cmd * 10, boom_cmd >= 0 ? LUFF.up : LUFF.down, LUFF.accel, dt, S.luff_min, S.luff_max);
        luff = a[0]; luff_vel = a[1];
        // Hoist: J reels in, L pays out; both hooks on the one winch.
        const double hoist_cmd = overload && in.stick < 0 ? 0 : in.stick;
        hoist_vel += three::clamp(hoist_cmd * HOIST.speed - hoist_vel, -HOIST.accel * dt, HOIST.accel * dt);
        hoist = three::clamp(hoist + hoist_vel * dt, S.hoist_min, S.hoist_max);
        if (hoist == S.hoist_min || hoist == S.hoist_max) hoist_vel = 0;
        // Paying out onto the ground, the ropes go no slacker than this; reeling in takes up the slack at once.
        double far_hook = -std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < hooks.size(); ++i) far_hook = three::jmax(far_hook, hook_distance(i));
        const double slack_to = far_hook + 0.3;
        if (hoist > slack_to && hoist_vel != 0) hoist = three::jmax(S.hoist_min, slack_to);
        grab(in.bucket);

        sync_visual();
        update_crane_colliders();
        for (size_t i = 0; i < hooks.size(); ++i) make_rope(i);
        tracks(dt, in);
    }

    void update_visual() override {
        (void)read_body();
        sync_visual();
        rig.tracks(belt_travel.data());
        rig.rig.update_world(&root);
        for (size_t i = 0; i < hooks.size(); ++i) {
            float p[7];
            must(phys_.read_poses(std::span(&hooks[i].body, 1), p));
            hooks[i].world.compose(Vec3{p[0], p[1], p[2]}, Quat{p[3], p[4], p[5], p[6]}, Vec3{1, 1, 1});
            if (i < rig.hooks.size()) rig.hooks[i].update_world(&hooks[i].world);
            // Two falls: from the sheaves' front and back down to the block.
            if (i >= rig.sheaves.size() || 2 * i + 2 > rig.ropes.meshes.size()) continue;
            Vec3 along{0, 0, 1};
            along.apply_quaternion(house_quat());
            const Vec3 s = on_boom(rig.sheaves[i]);
            const Quat hq{p[3], p[4], p[5], p[6]};
            for (int k = 0; k < 2; ++k) {
                const double o = k ? 0.08 : -0.08;
                Vec3 a = s;
                a.add_scaled(along, o).apply_matrix4(root);
                Vec3 b{0, -0.02, o};
                b.apply_quaternion(hq).add(Vec3{p[0], p[1], p[2]});
                set_rope(rig.ropes, int(2 * i) + k, a, b);
            }
        }
    }

    /// resetContacts: the tracks forget their contacts, the loads are let go, the hooks come back under their sheaves.
    void reset_contacts() {
        reset_tracks();
        for (auto& h : hooks) {
            if (h.sling) must(phys_.remove_joint(*h.sling, true));
            h.sling.reset();
            h.load = DIRT_NONE;
        }
        for (size_t i = 0; i < hooks.size(); ++i) {
            const Vec3 s = sheave_world(i);
            const float pose[7] = {float(s.x), float(s.y - hoist), float(s.z), 0, 0, 0, 1};
            must(phys_.set_poses(std::span(&hooks[i].body, 1), pose, true));
            const float zero[6] = {0, 0, 0, 0, 0, 0};
            must(phys_.set_velocities(std::span(&hooks[i].body, 1), zero, true));
        }
    }

    /// What hung on the hooks is let go in a saved game: the slings are not part of it.
    void state(StateIo& io) override { io(slew, slew_vel, luff, luff_vel, hoist, hoist_vel); io.tally(delivered_); }
    void let_go() override {
        grab(0);
        grab(1);
        grab(0);
        reset_contacts();
    }
    std::vector<DirtBody> moving_bodies() const override {
        std::vector<DirtBody> out{body};
        for (const auto& h : hooks) out.push_back(h.body);
        return out;
    }
    void restored() override {
        update_visual();
        update_crane_colliders();
        for (size_t i = 0; i < hooks.size(); ++i) make_rope(i);
    }

    /// Rated load (t) with the boom slewed and luffed as given: within the boom's own rating, and a margin of what
    /// would tip the crane over the nearest edge of its tracks. Both hook blocks count against it.
    double capacity_at(double s, double l) {
        using namespace recovery_detail;
        const Spec& S = spec;
        const TrackLayout& D = D_;
        const Vec3 tip = tip_local(s, l);
        const double R = three::jmax(1, js::hypot({tip.x - rig.slew_axis.x, tip.z - rig.slew_axis.z}));
        double cap = three::jmin(S.rating_max, S.rating_moment / R) * 1000;
        // The tracks' bearing outline: outer edges, from the sprocket to the idler.
        const double xo = D.half_span + D.shoe_w / 2, zb = D.sprocket.z + 0.1, zf = D.idler.z - 0.1;
        const double foot[4][2] = {{xo, zf}, {xo, zb}, {-xo, zb}, {-xo, zf}};
        const auto mp = must(phys_.read_mass_props(body));
        const double M = mp[0];
        const Vec3 h_now = house_centre(), b_now = on_boom(rig.boom_centre);
        Vec3 c{mp[1], mp[2], mp[3]};
        c.multiply_scalar(M)
            .add_scaled(h_now, -S.house_box.mass)
            .add_scaled(b_now, -S.boom_mass)
            .add_scaled(house_centre(s), S.house_box.mass)
            .add_scaled(on_boom(rig.boom_centre, s, l), S.boom_mass)
            .divide_scalar(M);
        for (int k = 0; k < 4; ++k) {
            const double ax = foot[k][0], az = foot[k][1], bx = foot[(k + 1) % 4][0], bz = foot[(k + 1) % 4][1];
            const double ex = bx - ax, ez = bz - az, len = js::hypot({ex, ez});
            auto out = [&](double x, double z) { return ((z - az) * ex - (x - ax) * ez) / len; };
            const double lever = out(tip.x, tip.z), arm = -out(c.x, c.z);
            if (lever > 0.05) cap = three::jmin(cap, arm > 0 ? (MARGIN * M * arm) / lever : 0);
        }
        return three::jmax(0, cap - S.hook_mass * double(hooks.size())) / 1000;
    }

    // ---- geometry (machine frame)
    Quat house_quat(std::optional<double> s = std::nullopt) const { return recovery_detail::axis_angle(0, 1, 0, s.value_or(slew)); }
    Quat boom_quat(std::optional<double> s = std::nullopt, std::optional<double> l = std::nullopt) const {
        Quat q = house_quat(s);
        return q.multiply(recovery_detail::axis_angle(1, 0, 0, -l.value_or(luff)));
    }
    /// A point on the boom (boom frame, as drawn) in the machine frame, for the boom as it is or as given.
    Vec3 on_boom(const Vec3& p, std::optional<double> s = std::nullopt, std::optional<double> l = std::nullopt) const {
        Vec3 foot = rig.boom_foot;
        foot.apply_quaternion(house_quat(s)).add(rig.slew_axis);
        Vec3 o = p;
        return o.apply_quaternion(boom_quat(s, l)).add(foot);
    }
    Vec3 house_centre(std::optional<double> s = std::nullopt) const {
        Vec3 o = rig.house_centre;
        return o.apply_quaternion(house_quat(s)).add(rig.slew_axis);
    }
    Vec3 tip_local(std::optional<double> s = std::nullopt, std::optional<double> l = std::nullopt) const { return on_boom(rig.head, s, l); }
    /// What hangs from its hooks.
    std::vector<DirtBody> loads() const {
        std::vector<DirtBody> out;
        for (const auto& h : hooks)
            if (h.load != DIRT_NONE && std::find(out.begin(), out.end(), h.load) == out.end()) out.push_back(h.load);
        return out;
    }

private:
    double body_mass(DirtBody b) { return must(phys_.read_mass_props(b))[0]; }
    Vec3 to_world(Vec3 p) const { return p.apply_quaternion(rotation()).add(Vec3{pose_[0], pose_[1], pose_[2]}); }
    Vec3 sheave_world(size_t i) const { return to_world(on_boom(rig.sheaves[i])); }

    void update_crane_colliders() {
        const Vec3 hc = house_centre();
        const Quat hq = house_quat();
        const float t[3] = {float(hc.x), float(hc.y), float(hc.z)}, q[4] = {float(hq.x), float(hq.y), float(hq.z), float(hq.w)};
        must(phys_.set_collider_local(house_collider_, t, q));
        Quat bq = boom_quat();
        const Vec3 c = on_boom(rig.boom_centre);
        bq.multiply(recovery_detail::axis_angle(1, 0, 0, -rig.boom_slope));
        const float bt[3] = {float(c.x), float(c.y), float(c.z)}, bqf[4] = {float(bq.x), float(bq.y), float(bq.z), float(bq.w)};
        must(phys_.set_collider_local(boom_collider_, bt, bqf));
    }

    std::array<float, 7> hook_now(size_t i) {
        std::array<float, 7> p{};
        must(phys_.read_poses(std::span(&hooks[i].body, 1), p));
        return p;
    }
    double hook_distance(size_t i) {
        const Vec3 s = sheave_world(i);
        const auto t = hook_now(i);
        return s.distance_to(Vec3{t[0], t[1], t[2]});
    }
    /// A point on a hook block's axis (its frame y; 0 is the block's top), world.
    Vec3 hook_point(size_t i, double y) {
        const auto p = hook_now(i);
        Vec3 o{0, y, 0};
        return o.apply_quaternion(Quat{p[3], p[4], p[5], p[6]}).add(Vec3{p[0], p[1], p[2]});
    }

    /// A hook's rope joint, made afresh when the winch has moved its length; its anchor follows the boom.
    void make_rope(size_t i) {
        Hook& h = hooks[i];
        const Vec3 s = on_boom(rig.sheaves[i]);
        const float a1[3] = {float(s.x), float(s.y), float(s.z)};
        if (h.rope && std::fabs(h.rope_len - hoist) < 0.004) {
            must(phys_.set_joint_anchors(*h.rope, a1));
            return;
        }
        if (h.rope) must(phys_.remove_joint(*h.rope, true));
        h.rope_len = hoist;
        DirtJointDesc d{0, {a1[0], a1[1], a1[2]}, {0, 0, 0}, {0, 0, 0}, float(hoist), 0, 0};
        h.rope = must(phys_.add_joint(d, body, h.body, true));
    }

    // ---- hooking on
    void grab(double cmd) {
        using namespace recovery_detail;
        const bool pressed = cmd <= -0.5 && grab_prev_ > -0.5, released = cmd >= 0.5 && grab_prev_ < 0.5;
        grab_prev_ = cmd;
        if (released) {
            for (DirtBody b : loads()) delivered_ += body_mass(b) / 1000;
            for (auto& h : hooks) {
                if (h.sling) must(phys_.remove_joint(*h.sling, true));
                h.sling.reset();
                h.load = DIRT_NONE;
            }
            return;
        }
        if (!pressed) return;
        // What each free hook's throat touches.
        struct Found { DirtBody body; double d; Vec3 p, com; };
        std::vector<std::optional<Found>> found(hooks.size());
        std::vector<DirtBody> skip(no_lift.begin(), no_lift.end());
        for (size_t i = 0; i < hooks.size(); ++i) {
            if (hooks[i].sling) continue;
            const Vec3 throat = hook_point(i, rig.throat[i]);
            const float tc[3] = {float(throat.x), float(throat.y), float(throat.z)};
            for (const auto& hit : must(phys_.ball_bodies(tc, float(GRAB_RADIUS), skip))) {
                const Vec3 p{hit.point[0], hit.point[1], hit.point[2]};
                const double d = p.distance_to(throat);
                if (!found[i] || d < found[i]->d) found[i] = Found{hit.body, d, p, Vec3{hit.world_com[0], hit.world_com[1], hit.world_com[2]}};
            }
        }
        for (size_t i = 0; i < hooks.size(); ++i) {
            if (!found[i]) continue;
            const Found& f = *found[i];
            bool both = true;
            for (const auto& o : found) both = both && o && o->body == f.body;
            Vec3 p = f.p;
            if (!both) {
                // One hook: slung over its balance point, as riggers would, when that is within reach.
                const Vec3 top{f.com.x, three::jmax(p.y, f.com.y), f.com.z};
                const Vec3 throat = hook_point(i, rig.throat[i]);
                if (top.distance_to(throat) < 1.6) p = top;
            }
            sling(i, f.body, p);
        }
    }

    /// Join hook `i` to `b` at world point `p`, both ends where they are (no snap).
    void sling(size_t i, DirtBody b, const Vec3& p) {
        Hook& h = hooks[i];
        float bp[7];
        must(phys_.read_poses(std::span(&b, 1), bp));
        Vec3 at = p;
        at.sub(Vec3{bp[0], bp[1], bp[2]}).apply_quaternion(Quat{bp[3], bp[4], bp[5], bp[6]}.invert());
        const auto hp = hook_now(i);
        Vec3 on_hook = p;
        on_hook.sub(Vec3{hp[0], hp[1], hp[2]}).apply_quaternion(Quat{hp[3], hp[4], hp[5], hp[6]}.invert());
        DirtJointDesc d{1, {float(on_hook.x), float(on_hook.y), float(on_hook.z)}, {float(at.x), float(at.y), float(at.z)}, {0, 0, 0}, 0, 0, 0};
        h.sling = must(phys_.add_joint(d, h.body, b, true));
        h.load = b;
        must(phys_.wake_up(std::span(&b, 1), false));
    }

    // ---- load-moment limiter
    void limiter() {
        capacity = capacity_at(slew, luff);
        overload = load() > capacity;
    }
    /// Whether moving the boom there would take a load past what it may lift (moves towards more are free).
    bool blocked(double s, double l) {
        const double ld = load();
        if (ld <= 0) return false;
        const double cap = capacity_at(s, l);
        return ld > cap && cap <= capacity + 1e-6;
    }

    // ---- visuals
    void sync_visual() {
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, rotation(), Vec3{1, 1, 1});
        rig.pose(slew, luff);
    }

    DirtCollider house_collider_ = DIRT_NONE, boom_collider_ = DIRT_NONE;
    double grab_prev_ = 0, delivered_ = 0;
};

}  // namespace machines
