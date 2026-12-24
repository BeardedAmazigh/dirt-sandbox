// The articulated wheel loader (src/loader.ts, the WL-19), ported step for step: one Rapier body (the rear frame)
// whose front frame, front axle and loader linkage turn about the centre hinge (rate-limited steering), four
// ray-contact tyres with stiff springs (the rear axle oscillates, so the rear tyres share their load), a
// hydrostatic drive holding each tyre's surface speed to the command (scaled for its path in a turn) up to its
// share of the force, soil-shear grip with slip damping kept under what the body takes at the contact, the arm,
// bucket and load weighing on the front frame (their tipping moment held below the machine's own), the bucket
// cutting the ground into grains (GranularSim.excavate) and the earth resisting the machine, the ground bearing
// a bucket pressed into it, rock under the edge, the bucket meeting other machines (tool_push.hpp), and a
// kinematic bucket body that follows the bucket. The same doubles in the same order as the browser's
// JavaScript and the same f32 values into Rapier (tests/loader_tests.cpp).
//
// Boulders push back on the bucket through its contact pairs (propReaction: the bucket's collider meets only
// props, particles and debris). Not here yet (as in the browser, they come from other systems): loads pressed
// into props and moving decks under a tyre (the tyre rays meet only the ground), tyre prints (drawing).
//
// Machine frame: +Z forward, +X to the left, Y up; origin on the articulation hinge at axle height.
#pragma once

#include "machines/chassis.hpp"
#include "machines/loader_rig.hpp"
#include "machines/machine.hpp"
#include "machines/tool_push.hpp"
#include "sim/granular.hpp"
#include "sim/world.hpp"
#include "terrain/js_exp.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <array>
#include <cmath>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace machines {

namespace loader_detail {
constexpr double DEG = 3.141592653589793 / 180;
struct Mass { double rear = 9500, cab = 1000, front = 5500, arm = 1800, bucket = 1400; };
constexpr Mass MASS{};
struct Tyre { double k = 800000, c = 70000, ray_up = 0.2, ray_extra = 0.45; };
constexpr Tyre TYRE{};
struct Drive {
    double max_speed = 3.1, ramp = 0.7, decel = 1.3, force = 125000, brake = 240000, stiffness = 300000, hold = 200000,
           wheel_mass = 700, roll = 0.02;
};
constexpr Drive DRIVE{};
struct Steer { double max = 37 * DEG, speed = 20 * DEG, accel = 45 * DEG; };
constexpr Steer STEER{};
struct Arm { double min = -3 * DEG, max = 66 * DEG, up = 11 * DEG, down = 17 * DEG, accel = 28 * DEG; };
constexpr Arm ARM{};
struct Tilt { double min = -118 * DEG, max = 48 * DEG, frame_min = -55 * DEG, speed = 34 * DEG, accel = 70 * DEG; };
constexpr Tilt TILT{};
/// Ground under a tyre: friction coefficient, shear deformation modulus K (m).
struct Ground { double mu, K; };
constexpr Ground COMPACT{0.8, 0.025}, LOOSE{0.6, 0.04}, ROCK{0.75, 0.01};
constexpr double SHEAR_SAT = 4, LATERAL = 0.9;
constexpr double CUT_N = 20000, PUSH_N = 60000, DIG_N_MAX = 115000;
constexpr double BEAR_C = 500000, BEAR_MAX = 0.9;
constexpr double PUSH_LIMIT = 4.5;
constexpr double ARM_FORCE = 140000;
inline Quat axis_angle(double x, double y, double z, double a) { Quat q; q.set_from_axis_angle(Vec3{x, y, z}, a); return q; }
}  // namespace loader_detail

class WheelLoader : public Machine {
    friend struct LoaderProbe;  // tests/loader_tests.cpp reads the private state the browser's reference writes out

public:
    double swing_speed() const override { return steer_vel * 2; }
    std::vector<sim::Bucket*> tools() override { return {bucket_h_}; }
    using Terrain = sim::World::Terrain;
    using Grains = sim::GranularSim<Terrain>;
    struct Wheel {
        Vec3 local;
        bool front = false, left = false;
        double r = 0, width = 0;
        double w = 0, hold = 0, jl = 0, jt = 0;
        std::optional<Vec3> prev;
        double spin = 0, comp = 0;
        std::optional<double> comp_prev;
        double comp_rate = 0, n = 0;
        int obj = -1;
        DirtCollider collider = DIRT_NONE;
    };

    LoaderRig& rig;
    double total_mass = 0;
    double steer = 0, steer_vel = 0;
    double arm = 5 * loader_detail::DEG, arm_vel = 0;
    /// Bucket angle relative to the front frame (rad): held as the arm lifts, so the load stays level.
    double tilt = 5 * loader_detail::DEG, tilt_vel = 0;
    bool cutting = false;
    double moved = 0;
    std::vector<Wheel> wheels;
    DirtBody bucket_body = DIRT_NONE;
    DirtCollider front_collider = DIRT_NONE, bucket_collider = DIRT_NONE;

    WheelLoader(sim::World& world, LoaderRig& r, double x, double z, double yaw = 0)
        : rig(r), phys_(world.physics()), terrain_(world.terrain()), grains_(world.grains()) {
        using namespace loader_detail;
        tip_local_ = r.tip_local;
        const double y = terrain_.height_at(x, z) + r.wheels[0].radius + 0.15;
        const Quat q = axis_angle(0, 1, 0, yaw);
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)},
                       {0, 0, 0}, {0, 0, 0}, 0.05f, 0.5f, 0, 0};
        body = must(phys_.add_body(d));
        auto box = [&](float hx, float hy, float hz, float tx, float ty, float tz, double mass) {
            DirtColliderDesc c{DIRT_SHAPE_CUBOID, {hx, hy, hz}, {tx, ty, tz}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN, float(mass), 1,
                               groups::vehicle, nullptr, 0, 0};
            return must(phys_.add_collider(body, c));
        };
        // Rear frame: engine, transmission and counterweight sit behind the rear axle.
        box(1.15f, 0.55f, 1.55f, 0, 0.35f, -2.2f, MASS.rear);
        box(0.85f, 0.8f, 0.95f, 0, 1.85f, -0.55f, MASS.cab);
        front_collider = box(0.75f, 0.5f, 0.9f, 0, 0.4f, 0.95f, MASS.front);
        total_mass = MASS.rear + MASS.cab + MASS.front + MASS.arm + MASS.bucket;
        const Quat tq = axis_angle(0, 0, 1, 3.141592653589793 / 2);
        for (const auto& w : r.wheels) {
            DirtColliderDesc c{DIRT_SHAPE_CYLINDER, {float(w.width / 2), float(w.radius), 0},
                               {float(w.centre.x), float(w.centre.y), float(w.centre.z)},
                               {float(tq.x), float(tq.y), float(tq.z), float(tq.w)}, 0, 0.8f, 0, DIRT_MASS_FROM_DENSITY, 0, 1,
                               groups::tyre, nullptr, 0, 0};
            Wheel wh;
            wh.collider = must(phys_.add_collider(body, c));
            wh.local = w.centre;
            wh.front = w.front; wh.left = w.left; wh.r = w.radius; wh.width = w.width;
            wh.obj = w.obj;
            wheels.push_back(wh);
        }
        DirtBodyDesc kd{DIRT_BODY_KINEMATIC_POSITION, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        bucket_body = must(phys_.add_body(kd));
        must(read_body());
        sync_visual();
        // The bucket's grains shape at the machine's first pose (syncVisual before attachBucket).
        bucket_h_ = &grains_.attach_bucket(bucket_world(), subtree_tris(rig.rig, rig.bucket));
        const auto hull = bucket_h_->hull_points();
        if (!hull.empty()) {
            DirtColliderDesc hd{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool,
                                hull.data(), uint32_t(hull.size() / 3), 0};
            bucket_collider = must(phys_.add_collider(bucket_body, hd));
        } else {
            DirtColliderDesc cd{DIRT_SHAPE_CUBOID, {1.5f, 0.5f, 0.6f}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1,
                                groups::tool, nullptr, 0, 0};
            bucket_collider = must(phys_.add_collider(bucket_body, cd));
        }
        move_bucket_body();
        prev_tip_ = tip_world();
        prev_tip_.apply_matrix4(root.inverse());
        prev_bucket_w_ = world_pos(bucket_world());
    }

    Rig& model() override { return rig.rig; }
    std::array<double, 3> translation() const override { return {pose_[0], pose_[1], pose_[2]}; }
    Quat rotation() const { return Quat{pose_[3], pose_[4], pose_[5], pose_[6]}; }
    double speed() const override { return js::hypot({vel_[0], vel_[2]}); }
    double top_speed() const { return loader_detail::DRIVE.max_speed; }
    sim::Bucket& bucket_h() { return *bucket_h_; }
    double load() const { return bucket_h_->load; }
    double bucket_capacity() const { return bucket_h_->volume() != 0 ? bucket_h_->volume() : 3; }
    double cut_resist() const { return cut_resist_; }
    const ToolPush* push() const { return push_ ? &*push_ : nullptr; }

    void step(double dt, const Input& in) override {
        using namespace loader_detail;
        must(read_body());
        const double saved_arm = arm, saved_tilt = tilt;
        // Steering: the front frame turns about the hinge (steer + = right = front towards -X).
        auto s = actuate(steer, steer_vel, -in.steer * STEER.max, STEER.speed, STEER.accel, dt, -STEER.max, STEER.max);
        steer = s[0]; steer_vel = s[1];
        // Lift arm, and the bucket held at its angle to the frame while the arm moves.
        const double arm_speed = (in.boom >= 0 ? ARM.up : ARM.down) * cut_resist_;
        s = actuate(arm, arm_vel, arm + in.boom * 10, arm_speed, ARM.accel, dt, ARM.min, ARM.max);
        arm = s[0]; arm_vel = s[1];
        s = actuate(tilt, tilt_vel, tilt - in.bucket * 10, TILT.speed * cut_resist_, TILT.accel, dt, -1e9, 1e9);
        tilt = s[0]; tilt_vel = s[1];
        clamp_tilt();

        sync_visual();
        update_colliders();
        tyres(dt, in);
        arm_forces(dt);
        const bool prop_stall = prop_reaction(dt) || machine_reaction(dt);
        if (dig(dt) || prop_stall) {
            arm = saved_arm; tilt = saved_tilt;
            arm_vel *= 0.3; tilt_vel *= 0.3;
            sync_visual();
            prev_tip_ = tip_world();
            prev_tip_.apply_matrix4(root.inverse());
        }
        move_bucket_body();
        bucket_h_->world = bucket_world();  // the grains step next, with the bucket where it is now
    }

    void update_visual() override {
        (void)read_body();
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, rotation(), Vec3{1, 1, 1});
        rig.pose(steer, arm, tilt - arm);
        for (const auto& w : wheels) {
            rig.rig.set_rotation_x(w.obj, w.spin);
            rig.rig.at(w.obj).position.y = w.local.y + three::clamp(w.comp > 0 ? 0 : w.comp, -0.15, 0);
        }
        rig.rig.update_world(&root);
        bucket_h_->world = bucket_world();
    }

    /// resetContacts: forget the tyres' contacts and the drive.
    void reset_contacts() {
        for (auto& w : wheels) {
            w.prev.reset(); w.comp_prev.reset();
            w.comp_rate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0;
        }
        cmd_ = 0;
    }

    Vec3 bucket_pos() const { return world_pos(bucket_world()); }

    void state(StateIo& io) override { io(steer, steer_vel, arm, arm_vel, tilt, tilt_vel); io.tally(moved); }
    void restored() override {
        update_visual();
        update_colliders();
        place_tool(phys_, bucket_body, bucket_world());
        prev_tip_ = tip_world();
        prev_tip_.apply_matrix4(root.inverse());
        prev_bucket_w_ = world_pos(bucket_world());
    }

    /// The game's: boulders and pieces of rock lie in the bucket (hollow_bucket).
    void hollow() {
        bucket_plates_ = hollow_bucket(phys_, bucket_body, *bucket_h_, bucket_collider);
        push_shapes_.clear();
    }

private:
    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("loader: " + r.error().message);
        if constexpr (!std::is_void_v<T>) return std::move(*r);
    }
    dirt::Result<> read_body() {
        float p[7];
        if (auto r = phys_.read_poses(std::span(&body, 1), p); !r) return r;
        for (int k = 0; k < 7; ++k) pose_[k] = p[k];
        float v[6];
        if (auto r = phys_.read_velocities(std::span(&body, 1), v); !r) return r;
        for (int k = 0; k < 6; ++k) vel_[k] = v[k];
        return {};
    }
    void impulse(const Vec3& f, const Vec3& at) {
        const float d[6] = {float(f.x), float(f.y), float(f.z), float(at.x), float(at.y), float(at.z)};
        must(phys_.apply_impulses(std::span(&body, 1), d, true));
    }

    /// syncVisual and root.updateMatrixWorld(true).
    void sync_visual() {
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, rotation(), Vec3{1, 1, 1});
        rig.pose(steer, arm, tilt - arm);  // armRest is 0
        rig.rig.update_world(&root);
    }
    const Mat4& bucket_world() const { return rig.rig.at(rig.bucket).world; }
    Vec3 tip_world() const {
        Vec3 v = tip_local_;
        return v.apply_matrix4(bucket_world());
    }
    void move_bucket_body() {
        const Mat4& m = bucket_world();
        const Quat q = world_quat(m);
        const float d[7] = {float(m.e[12]), float(m.e[13]), float(m.e[14]), float(q.x), float(q.y), float(q.z), float(q.w)};
        must(phys_.set_next_kinematic(std::span(&bucket_body, 1), d));
    }

    void clamp_tilt() {
        using namespace loader_detail;
        if (tilt < TILT.frame_min) { tilt = TILT.frame_min; tilt_vel = three::jmax(0, tilt_vel); }
        const double rel = tilt - arm;
        if (rel < TILT.min) { tilt = arm + TILT.min; tilt_vel = three::jmax(tilt_vel, arm_vel); }
        if (rel > TILT.max) { tilt = arm + TILT.max; tilt_vel = three::jmin(tilt_vel, arm_vel); }
    }

    void update_colliders() {
        using namespace loader_detail;
        const Quat q = axis_angle(0, 1, 0, steer);
        Vec3 p{0, 0.4, 0.95};
        p.apply_quaternion(q);
        {
            const float t[3] = {float(p.x), float(p.y), float(p.z)}, rq[4] = {float(q.x), float(q.y), float(q.z), float(q.w)};
            must(phys_.set_collider_local(front_collider, t, rq));
        }
        const Quat tq = axis_angle(0, 0, 1, 3.141592653589793 / 2);
        for (auto& w : wheels) {
            if (!w.front) continue;
            Vec3 c = w.local;
            c.apply_quaternion(q);
            Quat wq = q;
            wq.multiply(tq);
            const float t[3] = {float(c.x), float(c.y), float(c.z)}, rq[4] = {float(wq.x), float(wq.y), float(wq.z), float(wq.w)};
            must(phys_.set_collider_local(w.collider, t, rq));
        }
    }

    /// Wheel centre (machine frame) with the front frame turned.
    Vec3 wheel_local(const Wheel& w) const {
        Vec3 out = w.local;
        if (w.front) out.apply_quaternion(loader_detail::axis_angle(0, 1, 0, steer));
        return out;
    }
    const Wheel& first(bool front) const {
        for (const auto& w : wheels)
            if (w.front == front) return w;
        throw std::runtime_error("loader: no wheel");
    }

    /// Commanded speed of each tyre relative to the machine's: in a turn the outer ones run faster.
    std::vector<double> turn_ratios() const {
        const double g = steer;
        std::vector<double> out(wheels.size(), 1.0);
        if (std::fabs(g) < 0.01) return out;
        // Instant centre: where the rear axle line meets the front axle line.
        const double a = first(true).local.z, b = -first(false).local.z;
        const double t = (a * js::cos(g) + b) / js::sin(g);
        const double icx = a * js::sin(g) + t * js::cos(g), icy = -b;
        std::vector<double> r(wheels.size());
        for (size_t i = 0; i < wheels.size(); ++i) {
            const Vec3 p = wheel_local(wheels[i]);
            r[i] = js::hypot({p.x - icx, p.z - icy});
        }
        double sum = 0;
        for (double x : r) sum += x;
        const double mean = sum / double(r.size());
        for (size_t i = 0; i < r.size(); ++i) out[i] = r[i] / mean;
        return out;
    }

    loader_detail::Ground ground_at(const Vec3& p) const {
        using namespace loader_detail;
        const Terrain& tr = terrain_;
        if (!Terrain::in_bounds(p.x, p.z, 1)) return COMPACT;
        const size_t i = tr.index(int(js::round(Terrain::to_grid(p.x))), int(js::round(Terrain::to_grid(p.z))));
        const double loose = tr.loose(i), soil = tr.soil(i);
        if (loose + soil < 0.03) return ROCK;
        if (loose > 0.12) return LOOSE;
        return COMPACT;
    }

    void tyres(double dt, const Input& in);
    void arm_forces(double dt);
    /// propReaction: boulders and logs the bucket pushes push back, through the rams (capped: relief valves).
    bool prop_reaction(double dt) {
        // The game's: rocks lying in the bucket only weigh on the arm.
        Carried carried;
        if (!bucket_plates_.empty()) carried = carried_in(phys_, *bucket_h_, bucket_plates_);
        if (carried.weight > 0) impulse(Vec3{0, -three::jmin(carried.weight, loader_detail::MASS.arm * 9.81 * 2) * liftable() * dt, 0}, carried.at);
        PropPush p = bucket_plates_.empty() ? prop_push(phys_, bucket_collider) : prop_push(phys_, bucket_plates_, &carried);
        if (p.imp.length_sq() < 1e-6) return false;
        return arm_reaction(p.imp.divide_scalar(three::jmax(dt, 1e-4)), p.at, dt);
    }
    bool machine_reaction(double dt);
    bool arm_reaction(Vec3 force, const Vec3& at, double dt);
    double liftable() const;
    bool dig(double dt);

    dirt::Physics& phys_;
    Terrain& terrain_;
    Grains& grains_;
    sim::Bucket* bucket_h_ = nullptr;
    Vec3 tip_local_, prev_tip_, prev_bucket_w_;
    double cmd_ = 0, cut_resist_ = 1, prev_pen_ = 0;
    double pose_[7] = {0, 0, 0, 0, 0, 0, 1};
    double vel_[6] = {0, 0, 0, 0, 0, 0};
    std::optional<ToolPush> push_;
    std::vector<PushShape> push_shapes_;
    std::vector<DirtCollider> bucket_plates_;
};

inline void WheelLoader::tyres(double dt, const Input& in) {
    using namespace loader_detail;
    using three::clamp;
    const double target = clamp(in.throttle, -1, 1) * DRIVE.max_speed;
    const bool slowing = std::fabs(target) < std::fabs(cmd_) || target * cmd_ < 0;
    const double rate = (slowing ? DRIVE.decel : DRIVE.ramp) * dt;
    cmd_ += clamp(target - cmd_, -rate, rate);
    const bool travelling = std::fabs(in.throttle) > 0.02 || std::fabs(cmd_) > 0.05;
    const Vec3 pos{pose_[0], pose_[1], pose_[2]};
    const Quat rot = rotation();
    Vec3 up{0, 1, 0};
    up.apply_quaternion(rot);
    const Vec3 down{-up.x, -up.y, -up.z};
    const Quat steer_q = axis_angle(0, 1, 0, steer);
    const std::vector<double> ratios = turn_ratios();

    struct St {
        Wheel* w;
        size_t i;
        Vec3 fwd, right, point;
        DirtCollider prop = DIRT_NONE;
        double normal = 0, vf = 0, vl = 0;
        Ground soil{};
        double fl = 0, ft = 0, cap_l = 0, cap_t = 0;
    };
    const size_t nw = wheels.size();
    std::vector<St> st(nw);
    std::vector<float> rays(nw * 7);
    std::vector<Vec3> origins(nw);
    std::vector<double> lens(nw);
    for (size_t i = 0; i < nw; ++i) {
        Wheel& w = wheels[i];
        Quat q = rot;
        if (w.front) q.multiply(steer_q);
        Vec3 fwd{0, 0, 1}, right{-1, 0, 0};
        fwd.apply_quaternion(q);
        right.apply_quaternion(q);
        Vec3 centre = wheel_local(w);
        centre.apply_quaternion(rot).add(pos);
        Vec3 origin = centre;
        origin.add_scaled(up, TYRE.ray_up);
        const double len = TYRE.ray_up + w.r + TYRE.ray_extra;
        st[i].w = &w;
        st[i].i = i;
        st[i].fwd = fwd;
        st[i].right = right;
        origins[i] = origin;
        lens[i] = len;
        const float ray[7] = {float(origin.x), float(origin.y), float(origin.z), float(down.x), float(down.y), float(down.z), float(len)};
        std::copy_n(ray, 7, rays.begin() + ptrdiff_t(i * 7));
    }
    std::vector<float> toi(nw);
    std::vector<DirtCollider> hit_c(nw, DIRT_NONE);
    must(phys_.cast_rays_filtered(rays, true, groups::ground_query, body, toi, hit_c));
    // The tyres' speed over the ground: the body's own velocity at each hit point (no impulse between them).
    std::vector<float> pts(nw * 3), bv(nw * 3);
    std::vector<Vec3> points(nw);
    for (size_t i = 0; i < nw; ++i) {
        const double dist = toi[i] >= 0 ? double(toi[i]) : lens[i];
        Vec3 point = origins[i];
        point.add_scaled(down, dist);
        points[i] = point;
        pts[i * 3] = float(point.x); pts[i * 3 + 1] = float(point.y); pts[i * 3 + 2] = float(point.z);
    }
    must(phys_.velocity_at_points(body, pts, bv));
    for (size_t i = 0; i < nw; ++i) {
        St& s = st[i];
        Wheel& w = *s.w;
        const bool hit = toi[i] >= 0;
        const double dist = hit ? double(toi[i]) : lens[i];
        const Vec3& point = points[i];
        Vec3 pv{bv[i * 3], bv[i * 3 + 1], bv[i * 3 + 2]};
        // Speed over what it stands on (a moving deck carries it).
        if (hit) {
            s.prop = hit_c[i];
            pv.sub(surface_vel(phys_, s.prop, points[i]));
        }
        w.prev = point;
        w.comp = TYRE.ray_up + w.r - dist;
        const double raw_rate = hit && w.comp_prev ? (w.comp - *w.comp_prev) / dt : 0;
        w.comp_rate += (raw_rate - w.comp_rate) * 0.35;
        const double comp_rate = w.comp_rate;
        if (hit) w.comp_prev = w.comp; else w.comp_prev.reset();
        s.point = point;
        s.normal = hit && w.comp > 0 ? three::jmax(0, TYRE.k * w.comp + TYRE.c * comp_rate) : 0;
        s.vf = pv.dot(s.fwd);
        s.vl = pv.dot(s.right);
        s.soil = ground_at(point);
    }
    // Oscillating rear axle: the rear tyres share their load.
    {
        St* rear[2];
        int n = 0;
        for (auto& s : st)
            if (!s.w->front) { if (n < 2) rear[n] = &s; ++n; }
        if (n == 2 && rear[0]->normal > 0 && rear[1]->normal > 0) {
            const double m = (rear[0]->normal + rear[1]->normal) / 2;
            rear[0]->normal = m;
            rear[1]->normal = m;
        }
    }
    for (auto& s : st) s.w->n = s.normal;
    // The tyres' slip damping acts at the ground, well below the centre of mass: kept under what the body can
    // take there in one step (all the tyres in contact pushing together).
    int touching = 0;
    for (const auto& s : st) touching += s.normal > 0 ? 1 : 0;
    if (touching > 0) {
        const BodyInertia bi = BodyInertia::read(phys_, body);
        for (auto& s : st) {
            if (s.normal <= 0) continue;
            s.cap_l = (0.6 * contact_mass(bi, s.point, s.fwd)) / (dt * touching);
            s.cap_t = (0.6 * contact_mass(bi, s.point, s.right)) / (dt * touching);
        }
    }

    constexpr int SUB = 8;
    const double h = dt / SUB;
    const double f_max = (travelling ? DRIVE.force : DRIVE.brake) / 4;
    for (int sub = 0; sub < SUB; ++sub) {
        for (auto& s : st) {
            Wheel& w = *s.w;
            double fl = 0, ft = 0;
            if (s.normal > 0) {
                const double fmax = s.normal * s.soil.mu, K = s.soil.K;
                const double slip_l = w.w - s.vf, slip_t = -s.vl;
                w.jl += slip_l * h;
                w.jt += slip_t * h;
                double m = js::hypot({w.jl, w.jt}) / K;
                if (m > SHEAR_SAT) {
                    const double k = SHEAR_SAT / m;
                    w.jl *= k;
                    w.jt *= k;
                    m = SHEAR_SAT;
                }
                if (m > 1e-9) {
                    const double mag = fmax * (1 - js::exp(-m));
                    fl = (mag * (w.jl / K)) / m;
                    ft = (LATERAL * mag * (w.jt / K)) / m;
                    if (m < SHEAR_SAT) {
                        const double cd = (0.1 * fmax) / K;
                        fl += three::jmin(cd, s.cap_l) * slip_l;
                        ft += three::jmin(LATERAL * cd, s.cap_t) * slip_t;
                        const double lim = js::hypot({fl, ft / LATERAL}) / fmax;
                        if (lim > 1) { fl /= lim; ft /= lim; }
                    }
                }
            } else {
                w.jl = 0;
                w.jt = 0;
            }
            s.fl += fl / SUB;
            s.ft += ft / SUB;
            // Hydrostatic drive holds this tyre's speed up to its share of the force; brakes when idle.
            const double e = cmd_ * ratios[s.i] - w.w;
            w.hold = clamp(w.hold + e * h, -f_max / DRIVE.hold, f_max / DRIVE.hold);
            const double motor = clamp(DRIVE.stiffness * e + DRIVE.hold * w.hold, -f_max, f_max);
            const double roll = DRIVE.roll * s.normal * js::tanh(w.w / 0.05);
            w.w += ((motor - roll - fl) / DRIVE.wheel_mass) * h;
        }
    }
    std::vector<DirtBody> ib;
    std::vector<float> imp;
    for (auto& s : st) {
        Wheel& w = *s.w;
        w.spin += (w.w * dt) / w.r;
        if (s.normal <= 0) continue;
        Vec3 f = up;
        f.multiply_scalar(s.normal).add_scaled(s.fwd, s.fl).add_scaled(s.right, s.ft);
        f.multiply_scalar(dt);
        ib.push_back(body);
        for (double v : {f.x, f.y, f.z, s.point.x, s.point.y, s.point.z}) imp.push_back(float(v));
        if ((std::fabs(s.vf) > 0.05 || std::fabs(w.w) > 0.05) && !on_deck(phys_, s.prop)) {
            terrain_.trample(s.point.x, s.point.z);
            tyre_ground(terrain_, traces, tyre_key(body, s.i), s.point, s.fwd, w.width, w.r, s.normal, dt);
        }
    }
    if (!ib.empty()) must(phys_.apply_impulses(ib, imp, true));
    if (planted) {
        Bearing b;
        for (const auto& s : st) b.add(phys_, s.normal, s.soil.mu, s.prop, s.point);
        Stance g;
        g.up = up;
        g.fwd = Vec3{0, 0, 1};
        g.right = Vec3{-1, 0, 0};
        g.fwd.apply_quaternion(rot);
        g.right.apply_quaternion(rot);
        g.axle = Vec3{0, 0, first(false).local.z};
        g.axle.apply_quaternion(rot).add(pos);
        g.mass = must(phys_.read_mass_props(body))[0];
        g.curve = js::sin(steer) / (first(true).local.z * js::cos(steer) - first(false).local.z);
        g.parked = !travelling && !(pushed && pushed->being_pushed(body));
        stands = Standing{b, g};
    }
}

inline void WheelLoader::arm_forces(double dt) {
    using namespace loader_detail;
    constexpr double g = 9.81;
    Vec3 arm_mid{0, -0.8, 1.4};
    arm_mid.apply_matrix4(rig.rig.at(rig.arm).world);
    const Vec3 bucket_at = world_pos(bucket_world());
    double bucket_mass = MASS.bucket + three::jmin(load(), 3.2) * 1700;
    const double ground = terrain_.height_at(bucket_at.x, bucket_at.z);
    bucket_mass *= three::clamp((bucket_at.y - ground - 0.2) / 0.6, 0, 1);
    const Quat rot = rotation();
    Vec3 fwd{0, 0, 1};
    fwd.apply_quaternion(rot);
    fwd.y = 0;
    fwd.normalize();
    Vec3 axle = wheel_local(first(true));
    axle.apply_quaternion(rot).add(Vec3{pose_[0], pose_[1], pose_[2]});
    auto ahead = [&](const Vec3& p) { return three::jmax(0, (p.x - axle.x) * fwd.x + (p.z - axle.z) * fwd.z); };
    float c[3];
    must(phys_.read_world_com(std::span(&body, 1), c));
    const Vec3 com{c[0], c[1], c[2]};
    const double behind = three::jmax(0.3, -((com.x - axle.x) * fwd.x + (com.z - axle.z) * fwd.z));
    const double moment = MASS.arm * ahead(arm_mid) + bucket_mass * ahead(bucket_at);
    const double limit = 0.7 * (MASS.rear + MASS.cab + MASS.front) * behind;
    const double k = moment > limit ? limit / moment : 1;
    const DirtBody b2[2] = {body, body};
    const float imp[12] = {0, float(-MASS.arm * g * dt * k), 0, float(arm_mid.x), float(arm_mid.y), float(arm_mid.z),
                           0, float(-bucket_mass * g * dt * k), 0, float(bucket_at.x), float(bucket_at.y), float(bucket_at.z)};
    must(phys_.apply_impulses(b2, imp, true));
}

inline bool WheelLoader::machine_reaction(double dt) {
    using namespace loader_detail;
    if (push_shapes_.empty()) {
        push_shapes_ = {PushShape{"bucket", {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, bucket_collider, {}, {}}, {}, {}}};
        push_.emplace(phys_, pushed, ARM_FORCE, std::vector<DirtBody>{body, bucket_body});
    }
    PushShape& b = push_shapes_[0];
    b.pos = world_pos(bucket_world());
    b.rot = world_quat(bucket_world());
    const PushResult r = push_->step(push_shapes_, dt);
    if (r.force.length_sq() < 1e-6) return false;
    return arm_reaction(r.force, r.at, dt) || r.stall;
}

inline bool WheelLoader::arm_reaction(Vec3 force, const Vec3& at, double dt) {
    using namespace loader_detail;
    const double f = force.length();
    bool stall = false;
    if (f > ARM_FORCE) { force.multiply_scalar(ARM_FORCE / f); stall = true; }
    impulse(force.multiply_scalar(dt * liftable()), at);
    return stall;
}

/// How much more the rams may lever the machine (1 level with the ground under it … 0 at 18° off it).
inline double WheelLoader::liftable() const {
    Vec3 up{0, 1, 0};
    up.apply_quaternion(rotation());
    const Terrain& T = terrain_;
    constexpr double e = 2.5;
    const double tx = pose_[0], tz = pose_[2];
    Vec3 n{T.height_at(tx - e, tz) - T.height_at(tx + e, tz), 2 * e, T.height_at(tx, tz - e) - T.height_at(tx, tz + e)};
    n.normalize();
    return three::clamp(1 - js::acos(three::clamp(up.dot(n), -1, 1)) / 0.31, 0, 1);
}

inline bool WheelLoader::dig(double dt) {
    using namespace loader_detail;
    const Vec3 tip = tip_world();
    Vec3 tip_l = tip;
    tip_l.apply_matrix4(root.inverse());
    // Arm-driven motion of the edge (machine frame), for what the rams are doing.
    const Quat rq = world_quat(root);
    Vec3 arm_v = tip_l;
    arm_v.sub(prev_tip_).divide_scalar(three::jmax(dt, 1e-4)).apply_quaternion(rq);
    prev_tip_ = tip_l;
    // The bucket's motion through the ground (machine travel included), for what the earth resists.
    const Vec3 bw = world_pos(bucket_world());
    Vec3 bucket_vel = bw;
    bucket_vel.sub(prev_bucket_w_).divide_scalar(three::jmax(dt, 1e-4));
    prev_bucket_w_ = bw;
    cutting = false;

    bucket_h_->world = bucket_world();
    const auto probe = grains_.excavate(*bucket_h_, false);
    const double cut_rate = probe.cut / three::jmax(dt, 1e-4), push_rate = probe.pushed / three::jmax(dt, 1e-4);
    bool stall = false;
    // The rams: the more the bucket shoves, the slower they go; far too much and they stall.
    const double arm_speed = arm_v.length();
    if (push_rate > 3 * PUSH_LIMIT && arm_speed > 0.02 && arm_v.y < 0.1) {
        stall = true;
        // Pressed down into firm ground, the bucket bears on it and lifts the front.
        if (arm_v.y < -0.05) arm_reaction(Vec3{0, total_mass * 9.81 * 0.4, 0}, tip, dt);
    }
    // The earth resists the bucket's travel into it (horizontally, at ground level): what the tyres push against.
    Vec3 horiz{bucket_vel.x, 0, bucket_vel.z};
    const double sp = horiz.length();
    if (sp > 0.02 && (cut_rate > 0 || push_rate > 0)) {
        const double f = three::jmin(DIG_N_MAX, CUT_N * cut_rate + PUSH_N * push_rate);
        impulse(horiz.divide_scalar(sp).multiply_scalar(-f * dt), tip);
    }
    // The ground bears the bucket: pressed down into it, the bucket is held up and the front rises instead.
    if (bucket_vel.y < -0.08 && (probe.cut + probe.pushed) > 0) {
        const double f = three::jmin(BEAR_MAX * total_mass * 9.81, (-bucket_vel.y - 0.08) * BEAR_C);
        impulse(Vec3{0, f * dt, 0}, tip);
    }
    bucket_h_->world = bucket_world();
    const auto dug = grains_.excavate(*bucket_h_, true);
    moved += dug.native;
    const double rate = (dug.cut + dug.pushed) / three::jmax(dt, 1e-4);
    cut_resist_ = rate > 0.02 ? three::jmax(0.8, 1 / (1 + rate / 10)) : 1;
    cutting = rate > 0.02;

    // Rock under the edge: the bucket bears on it (lifting the front), and the arm stalls going deeper.
    const Terrain& T = terrain_;
    const double rock_y = Terrain::in_bounds(tip.x, tip.z, 1) ? T.rock_at(tip.x, tip.z) : -1e9;
    const double pen = rock_y - tip.y;
    if (pen > 0) {
        constexpr double e = 0.35;
        Vec3 n{T.rock_at(tip.x - e, tip.z) - T.rock_at(tip.x + e, tip.z), 2 * e, T.rock_at(tip.x, tip.z - e) - T.rock_at(tip.x, tip.z + e)};
        n.normalize();
        arm_reaction(n.multiply_scalar(three::jmin(pen * 2000000, ARM_FORCE)), tip, dt);
        cutting = true;
        if (pen > 0.06 && pen > prev_pen_ + 1e-4) stall = true;
    }
    prev_pen_ = three::jmax(pen, 0);
    return stall;
}

}  // namespace machines
