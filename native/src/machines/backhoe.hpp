// The backhoe loader (src/backhoe.ts, the BL-8), ported step for step: one Rapier body on four ray-contact tyres
// with stiff springs (the front axle oscillates, so the front tyres share their load), four-wheel hydrostatic
// drive and Ackermann front steering, soil-shear grip with slip damping kept under what the body takes at the
// contact; a loader bucket on the front and a backhoe on a swing post at the back, each a Tool that digs into the
// grains as the other machines' buckets do, meets other machines through its rams (tool_push.hpp) and has a
// kinematic body following it; the seat turned round (C) to work one end or the other, the machine braked while
// facing back; the backhoe kept from folding into the machine; two stabiliser legs let down (T/G) until their
// pads bear and the rear tyres lift, each pad a stiff damped spring that holds its spot sideways. The same doubles
// in the same order as the browser's JavaScript and the same f32 values into Rapier (tests/backhoe_tests.cpp).
//
// Boulders push back on the buckets through their contact pairs (Tool.react: the buckets' colliders meet only
// props, particles and debris). The tyres press their loads into the props they
// stand on (pressProp). Not here yet: tyre prints (drawing).
//
// Machine frame: +Z forward, +X to the left, Y up; origin at the front axle's height above the ground.
#pragma once

#include "machines/backhoe_rig.hpp"
#include "machines/chassis.hpp"
#include "machines/machine.hpp"
#include "machines/tool_push.hpp"
#include "sim/granular.hpp"
#include "sim/world.hpp"
#include "terrain/js_exp.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace machines {

namespace backhoe_detail {
constexpr double DEG = 3.141592653589793 / 180;
struct Mass { double chassis = 5200, cab = 1500, arm = 650, ldr_bucket = 420, hoe = 1050; };
constexpr Mass MASS{};
struct Tyre { double k = 420000, c = 36000, ray_up = 0.2, ray_extra = 0.45; };
constexpr Tyre TYRE{};
struct Drive {
    double max_speed = 2.8, ramp = 1.0, decel = 1.8, force = 62000, brake = 100000, stiffness = 150000, hold = 100000,
           wheel_mass = 320, roll = 0.02;
};
constexpr Drive DRIVE{};
struct Steer { double max = 36 * DEG, speed = 30 * DEG, accel = 70 * DEG; };
constexpr Steer STEER{};
struct Arm { double min = -3 * DEG, max = 62 * DEG, up = 16 * DEG, down = 24 * DEG, accel = 40 * DEG; };
constexpr Arm ARM{};
struct Tilt { double min = -95 * DEG, max = 42 * DEG, ground_min = -60 * DEG, speed = 45 * DEG, accel = 90 * DEG; };
constexpr Tilt TILT{};
struct JointSpec { double min, max, speed, accel; };
constexpr JointSpec HOE_SWING{-88 * DEG, 88 * DEG, 32 * DEG, 60 * DEG}, HOE_BOOM{-85 * DEG, 25 * DEG, 26 * DEG, 60 * DEG},
                    HOE_DIPPER{-35 * DEG, 115 * DEG, 36 * DEG, 80 * DEG}, HOE_BUCKET{-150 * DEG, 60 * DEG, 55 * DEG, 110 * DEG};
struct Stab { double max = 0.68, speed = 0.2, k = 1.0e6, c = 2.5e4, mu = 0.7, k_lat = 4e5, c_lat = 2.5e4, clear = 0.05; };
constexpr Stab STAB{};
struct Ground { double mu, K; };
constexpr Ground COMPACT{0.8, 0.025}, LOOSE{0.6, 0.04}, ROCK{0.75, 0.01};
constexpr double SHEAR_SAT = 4, LATERAL = 0.9;
constexpr double CUT_N = 7000, PUSH_N = 20000, DIG_N_MAX = 32000;
constexpr double BEAR_C = 60000, BEAR_MAX = 0.15;
constexpr double PUSH_LIMIT = 4.0;
constexpr double LOADER_FORCE = 85000, HOE_FORCE = 80000;
inline Quat axis_angle(double x, double y, double z, double a) { Quat q; q.set_from_axis_angle(Vec3{x, y, z}, a); return q; }
}  // namespace backhoe_detail

class BackhoeLoader;

/// One bucket and what it meets: the ground (digging), loose things and other machines (through its rams).
class BackhoeTool {
public:
    std::vector<DirtCollider> plates;  // BackhoeLoader::hollow
    sim::Bucket* h = nullptr;
    DirtBody body = DIRT_NONE;
    DirtCollider collider = DIRT_NONE;
    int group = -1;
    Vec3 tip_local, prev_tip, prev_w;
    double prev_pen = 0, cut_resist = 1, force = 0;
    bool cutting = false;
    std::optional<ToolPush> push;
    std::vector<PushShape> shape;
    struct DigResult { bool stall; double moved; };
};

class BackhoeLoader : public Machine {
    friend struct BackhoeProbe;  // tests/backhoe_tests.cpp reads the private state the browser's reference writes out

public:
    double swing_speed() const override { return three::jmax(std::fabs(swing_vel) * 2.5, std::fabs(steer_vel)); }
    std::vector<sim::Bucket*> tools() override { return {loader.h, hoe.h}; }
    using Terrain = sim::World::Terrain;
    using Grains = sim::GranularSim<Terrain>;
    enum class Seat { loader, backhoe };
    struct Wheel {
        Vec3 local;
        bool front = false, left = false;
        double r = 0, width = 0;
        double angle = 0;  // steer angle (rad, + turns the wheel's front towards +X)
        double w = 0, hold = 0, jl = 0, jt = 0;
        std::optional<Vec3> prev;
        double spin = 0, comp = 0;
        std::optional<double> comp_prev;
        double comp_rate = 0, n = 0;
        int obj = -1, steer = -1;
        DirtCollider collider = DIRT_NONE;
    };

    BackhoeRig& rig;
    double total_mass = 0;
    BackhoeTool loader, hoe;
    /// Which way the operator faces: the loader end (drive) or the backhoe.
    Seat seat = Seat::loader;
    double steer = 0, steer_vel = 0;
    double arm = 12 * backhoe_detail::DEG, arm_vel = 0;
    /// Loader bucket angle relative to the machine (+ rolled back): held as the arm moves, so the load stays level.
    double bucket_f = 0, bucket_f_vel = 0;
    // The backhoe starts folded up for travel.
    double swing = 0, swing_vel = 0;
    double boom = 22 * backhoe_detail::DEG, boom_vel = 0;
    double dipper = -28 * backhoe_detail::DEG, dipper_vel = 0;
    double bucket = 15 * backhoe_detail::DEG, bucket_vel = 0;
    std::array<double, 2> stab{0, 0};
    double stab_vel = 0;
    /// Pad forces (N), last step.
    std::array<double, 2> pad_n{0, 0};
    double moved = 0;
    /// Steps the backhoe was held back from running into the machine.
    int hoe_held = 0;
    std::vector<Wheel> wheels;

    BackhoeLoader(sim::World& world, BackhoeRig& r, double x, double z, double yaw = 0)
        : rig(r), phys_(world.physics()), terrain_(world.terrain()), grains_(world.grains()) {
        using namespace backhoe_detail;
        const double y = terrain_.height_at(x, z) + BackhoeRig::OY + 0.15;
        const Quat q = axis_angle(0, 1, 0, yaw);
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)},
                       {0, 0, 0}, {0, 0, 0}, 0.05f, 0.5f, 0, 0};
        body = must(phys_.add_body(d));
        auto box = [&](float hx, float hy, float hz, float tx, float ty, float tz, double mass) {
            DirtColliderDesc c{DIRT_SHAPE_CUBOID, {hx, hy, hz}, {tx, ty, tz}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN, float(mass), 1,
                               groups::vehicle, nullptr, 0, 0};
            must(phys_.add_collider(body, c));
        };
        // Chassis with engine and the backhoe's mount (ground clearance ~0.45 m), and the cab.
        box(0.62f, 0.48f, 2.1f, 0, 0.4f, 0.2f, MASS.chassis);
        box(0.85f, 0.8f, 1.0f, 0, 1.75f, -0.2f, MASS.cab);
        total_mass = MASS.chassis + MASS.cab + MASS.arm + MASS.ldr_bucket + MASS.hoe;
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
            wh.obj = w.obj; wh.steer = w.steer;
            wheels.push_back(wh);
        }
        must(read_body());
        sync_visual();
        make_tool(loader, r.ldr_bucket, r.ldr_tip_local, LOADER_FORCE);
        make_tool(hoe, r.hoe_bucket, r.hoe_tip_local, HOE_FORCE);
    }

    Rig& model() override { return rig.rig; }
    std::array<double, 3> translation() const override { return {pose_[0], pose_[1], pose_[2]}; }
    Quat rotation() const { return Quat{pose_[3], pose_[4], pose_[5], pose_[6]}; }
    double speed() const override { return js::hypot({vel_[0], vel_[2]}); }
    double top_speed() const { return backhoe_detail::DRIVE.max_speed; }
    double tilt() const { return bucket_f - arm; }
    /// The game's: boulders and pieces of rock lie in its buckets (hollow_bucket).
    void hollow() {
        for (BackhoeTool* t : {&loader, &hoe}) {
            t->plates = hollow_bucket(phys_, t->body, *t->h, t->collider);
            t->shape = {PushShape{"bucket", {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, t->collider, {}, {}}, {}, {}}};
        }
    }
    const BackhoeTool& tool_in_use() const { return seat == Seat::loader ? loader : hoe; }
    double load() const { return tool_in_use().h->load; }
    double bucket_capacity() const {
        const double v = tool_in_use().h->volume();
        return v != 0 ? v : (seat == Seat::loader ? 1 : 0.25);
    }
    bool cutting() const { return loader.cutting || hoe.cutting; }
    /// Turn the seat round (C).
    bool seat_prev_ = false;
    void toggle_seat() { seat = seat == Seat::loader ? Seat::backhoe : Seat::loader; }

    void step(double dt, const Input& in) override;

    void update_visual() override {
        (void)read_body();
        pose_rig();
        for (const auto& w : wheels) {
            rig.rig.set_rotation_x(w.obj, w.spin);
            const double drop = three::clamp(w.comp > 0 ? 0 : w.comp, -0.12, 0);
            rig.rig.at(w.steer >= 0 ? w.steer : w.obj).position.y = w.local.y + drop;
        }
        rig.rig.update_world(&root);
        for (BackhoeTool* t : {&loader, &hoe}) t->h->world = rig.rig.at(t->group).world;
    }

    /// resetContacts: forget the tyres' contacts and the drive.
    void reset_contacts() {
        for (auto& w : wheels) {
            w.prev.reset(); w.comp_prev.reset();
            w.comp_rate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0;
        }
        pad_prev_ = {std::nullopt, std::nullopt};
        cmd_ = 0;
    }

    void state(StateIo& io) override {
        bool back = seat == Seat::backhoe;
        io(back, steer, steer_vel, arm, arm_vel, bucket_f, bucket_f_vel, swing, swing_vel, boom, boom_vel, dipper, dipper_vel, bucket, bucket_vel);
        io(stab, stab_vel);
        io.tally(moved);
        seat = back ? Seat::backhoe : Seat::loader;
    }
    void restored() override {
        update_visual();
        update_colliders();
        for (BackhoeTool* t : {&loader, &hoe}) {
            place_tool(phys_, t->body, rig.rig.at(t->group).world);
            tool_reset(*t);
        }
    }

private:
    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("backhoe: " + r.error().message);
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
    /// body.linvel() as it stands (the impulses so far this step included).
    Vec3 linvel() {
        float v[6];
        must(phys_.read_velocities(std::span(&body, 1), v));
        return {v[0], v[1], v[2]};
    }
    Vec3 velocity_at(const Vec3& p) {
        const float pt[3] = {float(p.x), float(p.y), float(p.z)};
        float out[3];
        must(phys_.velocity_at_points(body, pt, out));
        return {out[0], out[1], out[2]};
    }

    /// syncVisual: the root from the body and the rig posed (no world matrices).
    void pose_rig() {
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, rotation(), Vec3{1, 1, 1});
        BackhoePose p;
        const auto a = wheel_angles(steer);
        p.steer_l = a[0]; p.steer_r = a[1];
        p.arm = arm; p.tilt = tilt();
        p.swing = swing; p.boom = boom; p.dipper = dipper; p.bucket = bucket;
        p.stab_l = stab[0]; p.stab_r = stab[1];
        rig.pose(p);
    }
    /// syncVisual and root.updateMatrixWorld(true).
    void sync_visual() {
        pose_rig();
        rig.rig.update_world(&root);
    }

    // ---- the tools
    void make_tool(BackhoeTool& t, int group, const Vec3& tip_local, double force) {
        t.group = group;
        t.tip_local = tip_local;
        t.force = force;
        t.h = &grains_.attach_bucket(rig.rig.at(group).world, subtree_tris(rig.rig, group));
        DirtBodyDesc kd{DIRT_BODY_KINEMATIC_POSITION, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        t.body = must(phys_.add_body(kd));
        const auto hull = t.h->hull_points();
        if (!hull.empty()) {
            DirtColliderDesc hd{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool,
                                hull.data(), uint32_t(hull.size() / 3), 0};
            t.collider = must(phys_.add_collider(t.body, hd));
        } else {
            DirtColliderDesc cd{DIRT_SHAPE_CUBOID, {0.9f, 0.4f, 0.4f}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1,
                                groups::tool, nullptr, 0, 0};
            t.collider = must(phys_.add_collider(t.body, cd));
        }
        t.shape = {PushShape{"bucket", {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, t.collider, {}, {}}, {}, {}}};
        t.push.emplace(phys_, pushed, force, std::vector<DirtBody>{body, t.body});
        tool_move_body(t);
        tool_reset(t);
    }
    Vec3 tool_tip_world(const BackhoeTool& t) const {
        Vec3 v = t.tip_local;
        return v.apply_matrix4(rig.rig.at(t.group).world);
    }
    void tool_reset(BackhoeTool& t) {
        t.prev_tip = tool_tip_world(t);
        t.prev_tip.apply_matrix4(root.inverse());
        t.prev_w = world_pos(rig.rig.at(t.group).world);
    }
    void tool_move_body(const BackhoeTool& t) {
        const Mat4& m = rig.rig.at(t.group).world;
        const Quat q = world_quat(m);
        const float d[7] = {float(m.e[12]), float(m.e[13]), float(m.e[14]), float(q.x), float(q.y), float(q.z), float(q.w)};
        must(phys_.set_next_kinematic(std::span(&t.body, 1), d));
    }
    bool tool_react(BackhoeTool& t, double dt);
    BackhoeTool::DigResult tool_dig(BackhoeTool& t, double dt);

    // ---- the machine
    bool keep_hoe_clear(double s_swing, double s_boom, double s_dipper, double s_bucket);
    double hoe_inside();

    const Wheel& find_wheel(bool front, std::optional<bool> left = std::nullopt) const {
        for (const auto& w : wheels)
            if (w.front == front && (!left || w.left == *left)) return w;
        throw std::runtime_error("backhoe: no such wheel");
    }
    /// Per-wheel steer angles for the bicycle angle `d` (+ = left): the inner wheel turns more.
    std::array<double, 2> wheel_angles(double d) const {
        if (std::fabs(d) < 1e-4) return {0, 0};
        const Wheel& fl = find_wheel(true, true);
        const Wheel& rl = find_wheel(false);
        const double L = fl.local.z - rl.local.z, R = L / js::tan(d), x = fl.local.x;
        return {js::atan(L / (R - x)), js::atan(L / (R + x))};
    }
    void update_colliders() {
        using namespace backhoe_detail;
        const auto a = wheel_angles(steer);
        const Quat tq = axis_angle(0, 0, 1, 3.141592653589793 / 2);
        for (auto& w : wheels) {
            w.angle = w.front ? (w.left ? a[0] : a[1]) : 0;
            if (!w.front) continue;
            Quat q = axis_angle(0, 1, 0, w.angle);
            q.multiply(tq);
            // setRotationWrtParent: the translation stays where the collider was made.
            const float t[3] = {float(w.local.x), float(w.local.y), float(w.local.z)}, rq[4] = {float(q.x), float(q.y), float(q.z), float(q.w)};
            must(phys_.set_collider_local(w.collider, t, rq));
        }
    }
    /// Commanded speed of each tyre relative to the machine's: in a turn the outer ones run faster.
    std::vector<double> turn_ratios() const {
        std::vector<double> out(wheels.size(), 1.0);
        if (std::fabs(steer) < 0.01) return out;
        const Wheel& fl = find_wheel(true);
        const Wheel& rl = find_wheel(false);
        const double L = fl.local.z - rl.local.z, R = L / js::tan(steer);
        std::vector<double> r(wheels.size());
        double sum = 0;
        for (size_t i = 0; i < wheels.size(); ++i) {
            r[i] = js::hypot({wheels[i].local.x - R, wheels[i].local.z - rl.local.z});
            sum += r[i];
        }
        const double mean = sum / double(r.size());
        for (size_t i = 0; i < r.size(); ++i) out[i] = r[i] / mean;
        return out;
    }
    backhoe_detail::Ground ground_at(const Vec3& p) const {
        using namespace backhoe_detail;
        const Terrain& tr = terrain_;
        if (!Terrain::in_bounds(p.x, p.z, 1)) return COMPACT;
        const size_t i = tr.index(int(js::round(Terrain::to_grid(p.x))), int(js::round(Terrain::to_grid(p.z))));
        const double loose = tr.loose(i), soil = tr.soil(i);
        if (loose + soil < 0.03) return ROCK;
        if (loose > 0.12) return LOOSE;
        return COMPACT;
    }

    void tyres(double dt, double throttle, bool parked);
    void stab_control(double dt, double cmd);
    void stabilisers(double dt);
    void weights(double dt);

public:
    /// Something a bucket meets pushes the machine back, through the rams (capped: relief valves). True when they stall.
    bool ram_reaction(Vec3 force, const Vec3& at, double dt, double cap) {
        const double f = force.length();
        bool stall = false;
        if (f > cap) { force.multiply_scalar(cap / f); stall = true; }
        impulse(force.multiply_scalar(dt * liftable()), at);
        return stall;
    }
    /// How far the machine is tilted off the ground under it (rad).
    double lifted() const {
        Vec3 up{0, 1, 0};
        up.apply_quaternion(rotation());
        const Terrain& T = terrain_;
        constexpr double e = 2.5;
        const double tx = pose_[0], tz = pose_[2];
        Vec3 n{T.height_at(tx - e, tz) - T.height_at(tx + e, tz), 2 * e, T.height_at(tx, tz - e) - T.height_at(tx, tz + e)};
        n.normalize();
        return js::acos(three::clamp(up.dot(n), -1, 1));
    }
    /// How much more the rams may lever the machine (1 level with the ground under it … 0 at 18° off it).
    double liftable() const { return three::clamp(1 - lifted() / 0.31, 0, 1); }

private:
    dirt::Physics& phys_;
    Terrain& terrain_;
    Grains& grains_;
    std::array<std::optional<double>, 2> pad_prev_{};
    std::array<std::optional<Vec3>, 2> pad_anchor_{};
    std::array<double, 2> pad_rate_{0, 0};
    double cmd_ = 0;
    double pose_[7] = {0, 0, 0, 0, 0, 0, 1};
    double vel_[6] = {0, 0, 0, 0, 0, 0};
};

inline void BackhoeLoader::step(double dt, const Input& in) {
    using namespace backhoe_detail;
    must(read_body());
    if (in.aux3 > 0.5 && !seat_prev_) toggle_seat();
    seat_prev_ = in.aux3 > 0.5;
    const bool loader_seat = seat == Seat::loader;
    const double s_arm = arm, s_bucket_f = bucket_f, s_swing = swing, s_boom = boom, s_dipper = dipper, s_bucket = bucket;
    auto r = actuate(steer, steer_vel, loader_seat ? -in.steer * STEER.max : steer, STEER.speed, STEER.accel, dt, -STEER.max, STEER.max);
    steer = r[0]; steer_vel = r[1];
    // Loader: arm up/down (I/K), bucket roll back/dump (U/O); the bucket keeps its angle to the ground as the arm moves.
    const double lr = loader.cut_resist;
    const double arm_in = loader_seat ? in.boom : 0, tilt_in = loader_seat ? -in.bucket : 0;
    r = actuate(arm, arm_vel, arm + arm_in * 10, (arm_in >= 0 ? ARM.up : ARM.down) * lr, ARM.accel, dt, ARM.min, ARM.max);
    arm = r[0]; arm_vel = r[1];
    r = actuate(bucket_f, bucket_f_vel, bucket_f + tilt_in * 10, TILT.speed * lr, TILT.accel, dt, TILT.ground_min, 1e9);
    bucket_f = r[0]; bucket_f_vel = r[1];
    const double rel = bucket_f - arm;
    if (rel < TILT.min) { bucket_f = arm + TILT.min; bucket_f_vel = three::jmax(bucket_f_vel, arm_vel); }
    if (rel > TILT.max) { bucket_f = arm + TILT.max; bucket_f_vel = three::jmin(bucket_f_vel, arm_vel); }
    // Backhoe: swing (Q/E), boom (I/K), dipper (J/L), bucket (U/O), from the back-facing seat.
    const double hr = hoe.cut_resist;
    auto hoe_in = [&](double v) { return loader_seat ? 0 : v; };
    r = actuate(swing, swing_vel, swing + hoe_in(in.swing) * 10, HOE_SWING.speed, HOE_SWING.accel, dt, HOE_SWING.min, HOE_SWING.max);
    swing = r[0]; swing_vel = r[1];
    r = actuate(boom, boom_vel, boom + hoe_in(in.boom) * 10, HOE_BOOM.speed * hr, HOE_BOOM.accel, dt, HOE_BOOM.min, HOE_BOOM.max);
    boom = r[0]; boom_vel = r[1];
    r = actuate(dipper, dipper_vel, dipper + hoe_in(in.stick) * 10, HOE_DIPPER.speed * hr, HOE_DIPPER.accel, dt, HOE_DIPPER.min, HOE_DIPPER.max);
    dipper = r[0]; dipper_vel = r[1];
    r = actuate(bucket, bucket_vel, bucket - hoe_in(in.bucket) * 10, HOE_BUCKET.speed * hr, HOE_BUCKET.accel, dt, HOE_BUCKET.min, HOE_BUCKET.max);
    bucket = r[0]; bucket_vel = r[1];
    // Stabilisers (T down / G up), either seat.
    stab_control(dt, in.aux1);

    sync_visual();
    if (!keep_hoe_clear(s_swing, s_boom, s_dipper, s_bucket)) sync_visual();
    update_colliders();
    tyres(dt, loader_seat ? in.throttle : 0, !loader_seat);
    stabilisers(dt);
    weights(dt);
    const bool stall_l = tool_react(loader, dt), stall_h = tool_react(hoe, dt);
    const auto dl = tool_dig(loader, dt), dh = tool_dig(hoe, dt);
    moved += dl.moved + dh.moved;
    bool undo = false;
    if (dl.stall || stall_l) {
        arm = s_arm; bucket_f = s_bucket_f; arm_vel *= 0.3; bucket_f_vel *= 0.3;
        undo = true;
    }
    if (dh.stall || stall_h) {
        boom = s_boom; dipper = s_dipper; bucket = s_bucket; swing = s_swing;
        boom_vel *= 0.3; dipper_vel *= 0.3; bucket_vel *= 0.3; swing_vel *= 0.3;
        undo = true;
    }
    if (undo) {
        sync_visual();
        tool_reset(loader);
        tool_reset(hoe);
    }
    tool_move_body(loader);
    tool_move_body(hoe);
    for (BackhoeTool* t : {&loader, &hoe}) t->h->world = rig.rig.at(t->group).world;  // the grains step next
}

/// The backhoe's worst intrusion into the machine (its rear, wheels and stabilisers), machine frame (m).
inline double BackhoeLoader::hoe_inside() {
    double worst = 0;
    const Mat4 inv = root.inverse();
    // The stabiliser legs, as segments from the top of their housings to their pads (machine frame).
    std::array<std::array<Vec3, 2>, 2> legs;
    for (int i = 0; i < 2; ++i) {
        const Mat4& lw = rig.rig.at(rig.stabs[i]).world;
        Vec3 a = world_pos(lw);
        a.apply_matrix4(inv);
        Vec3 b = rig.pad_local[size_t(i)];
        b.apply_matrix4(lw).apply_matrix4(inv);
        legs[size_t(i)] = {a, b};
    }
    const Mat4& hb = rig.rig.at(rig.hoe_bucket).world;
    for (const auto& q : rig.hoe_probes) {
        Vec3 p = q;
        p.apply_matrix4(hb).apply_matrix4(inv);
        // The machine, seen from the backhoe: up to its back face at z = -2 within the wheels' width, between the
        // underside of the frame and the cab roof; and the stabiliser legs.
        worst = three::jmax(worst, three::jmin(three::jmin(three::jmin(p.z + 2.0, 1.35 - std::fabs(p.x)), 3.1 - p.y), p.y + 0.1));
        for (const auto& [a, b] : legs) {
            // Line3.closestPointToPoint(p, true, c)
            Vec3 start_p = p, start_end = b;
            start_p.sub(a);
            start_end.sub(a);
            const double se2 = start_end.dot(start_end), sep = start_end.dot(start_p);
            const double t = three::clamp(sep / se2, 0, 1);
            Vec3 c = b;
            c.sub(a).multiply_scalar(t).add(a);
            worst = three::jmax(worst, 0.42 - c.distance_to(p));
        }
    }
    return worst;
}

/// The backhoe must not swing or fold into the machine: a move that takes the bucket or dipper end further into
/// the space behind the cab is not made.
inline bool BackhoeLoader::keep_hoe_clear(double s_swing, double s_boom, double s_dipper, double s_bucket) {
    const double now = hoe_inside();
    if (now <= 0) return true;
    const double c_swing = swing, c_boom = boom, c_dipper = dipper, c_bucket = bucket;
    swing = s_swing; boom = s_boom; dipper = s_dipper; bucket = s_bucket;
    sync_visual();
    const double before = hoe_inside();
    if (now <= before + 1e-4) {
        swing = c_swing; boom = c_boom; dipper = c_dipper; bucket = c_bucket;
        sync_visual();
        return true;
    }
    swing_vel = 0; boom_vel = 0; dipper_vel = 0; bucket_vel = 0;
    hoe_held++;
    return false;
}

inline void BackhoeLoader::tyres(double dt, double throttle, bool parked) {
    using namespace backhoe_detail;
    using three::clamp;
    const double target = clamp(throttle, -1, 1) * DRIVE.max_speed;
    const bool slowing = std::fabs(target) < std::fabs(cmd_) || target * cmd_ < 0;
    const double rate = (slowing ? DRIVE.decel : DRIVE.ramp) * dt;
    cmd_ += clamp(target - cmd_, -rate, rate);
    if (parked) cmd_ = 0;
    const bool travelling = !parked && (std::fabs(throttle) > 0.02 || std::fabs(cmd_) > 0.05);
    const Vec3 pos{pose_[0], pose_[1], pose_[2]};
    const Quat rot = rotation();
    Vec3 up{0, 1, 0};
    up.apply_quaternion(rot);
    const Vec3 down{-up.x, -up.y, -up.z};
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
        q.multiply(axis_angle(0, 1, 0, w.angle));
        Vec3 fwd{0, 0, 1}, right{-1, 0, 0};
        fwd.apply_quaternion(q);
        right.apply_quaternion(q);
        Vec3 centre = w.local;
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
        Vec3 pv{bv[i * 3], bv[i * 3 + 1], bv[i * 3 + 2]};
        // Speed over what it stands on (a moving deck carries it).
        if (hit) {
            s.prop = hit_c[i];
            pv.sub(surface_vel(phys_, s.prop, points[i]));
        }
        w.prev = points[i];
        w.comp = TYRE.ray_up + w.r - dist;
        const double raw_rate = hit && w.comp_prev ? (w.comp - *w.comp_prev) / dt : 0;
        w.comp_rate += (raw_rate - w.comp_rate) * 0.35;
        if (hit) w.comp_prev = w.comp; else w.comp_prev.reset();
        s.point = points[i];
        s.normal = hit && w.comp > 0 ? three::jmax(0, TYRE.k * w.comp + TYRE.c * w.comp_rate) : 0;
        s.vf = pv.dot(s.fwd);
        s.vl = pv.dot(s.right);
        s.soil = ground_at(s.point);
    }
    // Oscillating front axle: the front tyres share their load.
    {
        St* fr[2];
        int n = 0;
        for (auto& s : st)
            if (s.w->front) { if (n < 2) fr[n] = &s; ++n; }
        if (n == 2 && fr[0]->normal > 0 && fr[1]->normal > 0) {
            const double m = (fr[0]->normal + fr[1]->normal) / 2;
            fr[0]->normal = m;
            fr[1]->normal = m;
        }
    }
    for (auto& s : st) s.w->n = s.normal;
    // The tyres' slip damping kept under what the body can take at the ground in one step (all the tyres and
    // pads in contact pushing together).
    int touching = 0;
    for (const auto& s : st) touching += s.normal > 0 ? 1 : 0;
    for (double n : pad_n) touching += n > 0 ? 1 : 0;
    bool any = false;
    for (const auto& s : st) any = any || s.normal > 0;
    if (any) {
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
        press_prop(phys_, s.prop, f, s.point);
        f.multiply_scalar(dt);
        ib.push_back(body);
        for (double v : {f.x, f.y, f.z, s.point.x, s.point.y, s.point.z}) imp.push_back(float(v));
        if ((std::fabs(s.vf) > 0.05 || std::fabs(w.w) > 0.05) && !on_deck(phys_, s.prop)) {
            terrain_.trample(s.point.x, s.point.z);
            tyre_ground(terrain_, traces, tyre_key(body, s.i), s.point, s.fwd, w.r * 0.6, w.r, s.normal, dt);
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
        g.axle = Vec3{0, 0, find_wheel(false).local.z};
        g.axle.apply_quaternion(rot).add(pos);
        g.mass = must(phys_.read_mass_props(body))[0];
        g.curve = js::tan(steer) / (find_wheel(true).local.z - find_wheel(false).local.z);
        g.parked = !travelling && !(pushed && pushed->being_pushed(body));
        stands = Standing{b, g};
    }
}

/// T: each leg slides down until its pad bears and the rear tyre on its side is just off the ground. G: both come up.
inline void BackhoeLoader::stab_control(double dt, double cmd) {
    using namespace backhoe_detail;
    stab_vel = 0;
    for (int i = 0; i < 2; ++i) {
        if (cmd < 0) {
            stab[size_t(i)] = three::jmax(0, stab[size_t(i)] + cmd * STAB.speed * dt);
            stab_vel = cmd * STAB.speed;
            continue;
        }
        if (cmd <= 0) continue;
        const Wheel& tyre = find_wheel(false, i == 0);
        const bool bearing = pad_n[size_t(i)] > 500;
        const bool go = !bearing || tyre.n > 0 || -tyre.comp < STAB.clear * cmd;
        if (!go) continue;
        // Slowly once the pad bears: it is lifting the machine.
        stab[size_t(i)] = three::jmin(STAB.max, stab[size_t(i)] + cmd * STAB.speed * (bearing ? 0.35 : 1) * dt);
        stab_vel = cmd * STAB.speed;
    }
}

/// Each stabiliser pad that reaches the ground presses on it: a stiff spring, and it holds its spot sideways.
inline void BackhoeLoader::stabilisers(double dt) {
    using namespace backhoe_detail;
    int supports = 0;
    for (const auto& w : wheels) supports += w.n > 0 ? 1 : 0;
    for (double n : pad_n) supports += n > 0 ? 1 : 0;
    supports = std::max(1, supports);
    for (size_t i = 0; i < 2; ++i) {
        Vec3 pad = rig.pad_local[i];
        pad.apply_matrix4(rig.rig.at(rig.stabs[i]).world);
        const double g = Terrain::in_bounds(pad.x, pad.z, 0) ? terrain_.height_at(pad.x, pad.z) : -1e9;
        const double pen = g - pad.y;
        if (pen <= 0 || stab[i] < 0.1) {
            pad_n[i] = 0;
            pad_prev_[i].reset();
            pad_rate_[i] = 0;
            pad_anchor_[i].reset();
            continue;
        }
        const Vec3 foot{pad.x, g, pad.z};
        const Vec3 vel = velocity_at(foot);
        // How fast the pad is pressing in: the frame's own velocity there (no lag from differencing).
        pad_rate_[i] = -vel.y;
        pad_prev_[i] = pen;
        const BodyInertia bi = BodyInertia::read(phys_, body);
        auto cap = [&](const Vec3& d) { return contact_mass(bi, foot, d) / (dt * supports); };
        const double c = three::jmin(STAB.c, 0.6 * cap(Vec3{0, 1, 0}));
        const double n = three::jmax(0, STAB.k * pen + c * pad_rate_[i]);
        pad_n[i] = n;
        if (!pad_anchor_[i]) pad_anchor_[i] = foot;
        const double m_lat = three::jmin(cap(Vec3{1, 0, 0}), cap(Vec3{0, 0, 1}));
        const double c_lat = three::jmin(STAB.c_lat, 0.6 * m_lat), k_lat = three::jmin(STAB.k_lat, (0.3 * m_lat) / dt);
        Vec3 lat = foot;
        lat.sub(*pad_anchor_[i]).multiply_scalar(-k_lat).add_scaled(vel, -c_lat);
        lat.y = 0;
        if (lat.length() > STAB.mu * n) {
            lat.normalize().multiply_scalar(STAB.mu * n);  // setLength
            pad_anchor_[i] = foot;
        }
        impulse(Vec3{lat.x * dt, n * dt, lat.z * dt}, foot);
    }
}

/// The loader arm, the backhoe and what is in the buckets weigh on the machine where they are.
inline void BackhoeLoader::weights(double dt) {
    using namespace backhoe_detail;
    constexpr double g = 9.81;
    auto at = [&](int o, double x = 0, double y = 0, double z = 0) {
        Vec3 v{x, y, z};
        return v.apply_matrix4(rig.rig.at(o).world);
    };
    const std::array<std::pair<double, Vec3>, 4> parts{{
        {MASS.arm, at(rig.arm, 0, -0.7, 1.2)},
        {MASS.ldr_bucket + three::jmin(loader.h->load, 1.3) * 1700, at(rig.ldr_bucket)},
        {MASS.hoe * 0.6, at(rig.boom, 0, 1.0, -0.5)},
        {MASS.hoe * 0.4 + three::jmin(hoe.h->load, 0.4) * 1700, at(rig.hoe_bucket)},
    }};
    for (const auto& [m, p] : parts) {
        // A bucket resting on the ground is carried by it.
        const double ground = Terrain::in_bounds(p.x, p.z, 0) ? terrain_.height_at(p.x, p.z) : -1e9;
        const double k = three::clamp((p.y - ground - 0.15) / 0.5, 0, 1);
        impulse(Vec3{0, -m * g * dt * k, 0}, p);
    }
}

/// Loose things and other machines the bucket meets push back on the machine; true when the rams stall.
inline bool BackhoeLoader::tool_react(BackhoeTool& t, double dt) {
    bool stall = false;
    // The game's: rocks lying in a bucket only weigh on the arm.
    Carried carried;
    if (!t.plates.empty()) carried = carried_in(phys_, *t.h, t.plates);
    if (carried.weight > 0) impulse(Vec3{0, -three::jmin(carried.weight, 0.5 * t.force) * liftable() * dt, 0}, carried.at);
    PropPush p = t.plates.empty() ? prop_push(phys_, t.collider) : prop_push(phys_, t.plates, &carried);
    if (p.imp.length_sq() > 1e-6) stall = ram_reaction(p.imp.divide_scalar(three::jmax(dt, 1e-4)), p.at, dt, t.force) || stall;
    const Mat4& m = rig.rig.at(t.group).world;
    t.shape[0].pos = world_pos(m);
    t.shape[0].rot = world_quat(m);
    const PushResult r = t.push->step(t.shape, dt);
    if (r.force.length_sq() > 1e-6) stall = ram_reaction(r.force, r.at, dt, t.force) || r.stall || stall;
    return stall;
}

/// The bucket in the ground (as the wheel loader's): stall is true when the rams should stall.
inline BackhoeTool::DigResult BackhoeLoader::tool_dig(BackhoeTool& t, double dt) {
    using namespace backhoe_detail;
    constexpr double INF = std::numeric_limits<double>::infinity();
    const Vec3 tip = tool_tip_world(t);
    Vec3 tip_l = tip;
    tip_l.apply_matrix4(root.inverse());
    const Quat rq = world_quat(root);
    Vec3 ram_vel = tip_l;
    ram_vel.sub(t.prev_tip).divide_scalar(three::jmax(dt, 1e-4)).apply_quaternion(rq);
    t.prev_tip = tip_l;
    t.prev_w = world_pos(rig.rig.at(t.group).world);
    // The bucket's own motion through the earth: the rams' plus the machine driving.
    Vec3 bucket_vel = ram_vel;
    bucket_vel.add(linvel());
    t.cutting = false;

    t.h->world = rig.rig.at(t.group).world;
    const auto probe = grains_.excavate(*t.h, false);
    const double cut_rate = probe.cut / three::jmax(dt, 1e-4), push_rate = probe.pushed / three::jmax(dt, 1e-4);
    bool stall = false;
    if (push_rate > 3 * PUSH_LIMIT && ram_vel.length() > 0.02 && ram_vel.y < 0.1) {
        stall = true;
        // Pressed down into firm ground, the bucket bears on it and lifts that end of the machine.
        if (ram_vel.y < -0.05) ram_reaction(Vec3{0, total_mass * 9.81 * 0.2, 0}, tip, dt, INF);
    }
    Vec3 horiz{bucket_vel.x, 0, bucket_vel.z};
    const double sp = horiz.length();
    if (sp > 0.02 && (cut_rate > 0 || push_rate > 0)) {
        const double f = three::jmin(DIG_N_MAX, CUT_N * cut_rate + PUSH_N * push_rate);
        impulse(horiz.divide_scalar(sp).multiply_scalar(-f * dt), tip);
    }
    // The ground bears the bucket pressed down into it: that end of the machine rises instead (through the rams,
    // so only so far); once it has risen a few degrees the rams stall.
    if (bucket_vel.y < -0.08 && (probe.cut + probe.pushed) > 0) {
        const double f = three::jmin(BEAR_MAX * total_mass * 9.81, (-bucket_vel.y - 0.08) * BEAR_C);
        ram_reaction(Vec3{0, f, 0}, tip, dt, INF);
        if (lifted() > 0.16 && ram_vel.y < 0) stall = true;
    }
    t.h->world = rig.rig.at(t.group).world;
    const auto dug = grains_.excavate(*t.h, true);
    const double rate = (dug.cut + dug.pushed) / three::jmax(dt, 1e-4);
    t.cut_resist = rate > 0.02 ? three::jmax(0.85, 1 / (1 + rate / 10)) : 1;
    t.cutting = rate > 0.02;

    // Rock under the edge: the bucket bears on it, and the rams stall going deeper.
    const Terrain& T = terrain_;
    const double rock_y = Terrain::in_bounds(tip.x, tip.z, 1) ? T.rock_at(tip.x, tip.z) : -1e9;
    const double pen = rock_y - tip.y;
    if (pen > 0) {
        constexpr double e = 0.35;
        Vec3 n{T.rock_at(tip.x - e, tip.z) - T.rock_at(tip.x + e, tip.z), 2 * e, T.rock_at(tip.x, tip.z - e) - T.rock_at(tip.x, tip.z + e)};
        n.normalize();
        ram_reaction(n.multiply_scalar(three::jmin(pen * 1000000, t.force)), tip, dt, t.force);
        t.cutting = true;
        if (pen > 0.06 && pen > t.prev_pen + 1e-4) stall = true;
    }
    t.prev_pen = three::jmax(pen, 0);
    return {stall, dug.native};
}

}  // namespace machines
