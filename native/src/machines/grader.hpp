// The motor grader (src/grader.ts, the MG-14), ported step for step: one Rapier body on six ray-contact tyres
// with stiff springs (the front axle oscillates and each side's tandem rocks on its pivot, so the pairs share
// their load), the four tandem wheels driven (each held to its speed in the turn up to its share of the force),
// the front wheels rolling free and steering with Ackermann geometry, soil-shear grip; the moldboard (lift, bank,
// circle turn, side shift) and the front push blade cutting and shoving earth with the grains (open-ended, so an
// angled blade leaves a windrow), the earth pushing back on the blade's face, the ground bearing a blade pressed
// into it, rock under an edge; the rear ripper's shanks loosening native soil and dragging on the machine; the
// blades meeting other machines (tool_push.hpp); kinematic bodies that follow the blades. The same doubles in the
// same order as the browser's JavaScript and the same f32 values into Rapier (tests/grader_tests.cpp).
//
// Boulders push back on the blades through their contact pairs (propReaction). The tyres press
// their loads into the props they stand on (pressProp). Not here yet: tyre prints (drawing).
//
// Machine frame: +Z forward, +X to the left, Y up; origin between the tandem axles at axle height.
#pragma once

#include "machines/chassis.hpp"
#include "machines/grader_rig.hpp"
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

namespace grader_detail {
constexpr double DEG = 3.141592653589793 / 180;
struct Mass { double rear = 7000, cab = 1200, frame = 2600, front = 1400, blade = 2300, push = 1000, ripper = 900; };
constexpr Mass MASS{};
struct Tyre { double k = 650000, c = 50000, ray_up = 0.2, ray_extra = 0.45; };
constexpr Tyre TYRE{};
struct Drive {
    double max_speed = 3.9, ramp = 0.6, decel = 1.2, force = 110000, brake = 200000, stiffness = 300000, hold = 200000,
           wheel_mass = 600, roll = 0.02;
};
constexpr Drive DRIVE{};
struct Steer { double max = 42 * DEG, speed = 22 * DEG, accel = 50 * DEG; };
constexpr Steer STEER{};
struct JointSpec { double min, max, speed, accel; };
/// lift, bank, circle, shift, push, ripper
constexpr JointSpec JOINT[6] = {{-0.2, 0.26, 0.13, 0.6},
                                {-0.24, 0.24, 0.14, 0.6},
                                {-50 * DEG, 50 * DEG, 22 * DEG, 80 * DEG},
                                {-0.55, 0.55, 0.3, 1.2},
                                {0, 76 * DEG, 30 * DEG, 120 * DEG},
                                {-25 * DEG, 52 * DEG, 25 * DEG, 100 * DEG}};
enum J { LIFT = 0, BANK, CIRCLE, SHIFT, PUSH, RIPPER };
struct Ground { double mu, K; };
constexpr Ground COMPACT{0.8, 0.025}, LOOSE{0.6, 0.04}, ROCK{0.75, 0.01};
constexpr double SHEAR_SAT = 4, LATERAL = 0.9;
constexpr double CUT_N = 13000, PUSH_N = 40000, DIG_N_MAX = 75000;
constexpr double DRAG_N = 0.6 * 1700 * 9.81;
constexpr double BEAR_C = 500000, BEAR_MAX = 0.6;
constexpr double PUSH_LIMIT = 4.5;
constexpr double ARM_FORCE = 110000;
constexpr double RIP_N = 90000, RIP_ROCK = 60000;
inline Quat axis_angle(double x, double y, double z, double a) { Quat q; q.set_from_axis_angle(Vec3{x, y, z}, a); return q; }
}  // namespace grader_detail

class MotorGrader : public Machine {
    friend struct GraderProbe;  // tests/grader_tests.cpp reads the private state the browser's reference writes out

public:
    double swing_speed() const override { return jv[grader_detail::CIRCLE]; }
    std::vector<sim::Bucket*> tools() override {
        std::vector<sim::Bucket*> out;
        for (auto& b : blades) out.push_back(b.bucket);
        return out;
    }
    using Terrain = sim::World::Terrain;
    using Grains = sim::GranularSim<Terrain>;
    struct Wheel {
        Vec3 local;
        bool front = false, left = false;
        int tandem = 0;
        double r = 0, width = 0;
        double w = 0, hold = 0, jl = 0, jt = 0;
        std::optional<Vec3> prev;
        double spin = 0, comp = 0, n = 0;
        std::optional<double> comp_prev;
        double comp_rate = 0;
        int obj = -1;
        DirtCollider collider = DIRT_NONE;
    };
    /// A blade the grains see: its bucket handle, collider for props, and motion tracking.
    struct Blade {
        std::string name;
        int obj = -1;
        sim::Bucket* bucket = nullptr;
        Vec3 tip;  // cutting edge centre, blade frame
        DirtBody body = DIRT_NONE;
        DirtCollider collider = DIRT_NONE;
        Vec3 prev_tip;  // machine frame
        Vec3 prev_w;    // world
        double prev_pen = 0;
        Vec3 normal;  // blade frame: direction the face points
    };

    GraderRig& rig;
    double total_mass = 0;
    double steer = 0, steer_vel = 0;
    /// Tool joints (lift, bank, circle, shift, push, ripper): position and velocity.
    std::array<double, 6> j{0.1, 0, 0, 0, 0, 50 * grader_detail::DEG}, jv{0, 0, 0, 0, 0, 0};
    bool cutting = false;
    double moved = 0;
    /// Native ground loosened by the ripper (m³).
    double ripped = 0;
    std::vector<Wheel> wheels;
    std::vector<Blade> blades;

    MotorGrader(sim::World& world, GraderRig& r, double x, double z, double yaw = 0)
        : rig(r), phys_(world.physics()), terrain_(world.terrain()), grains_(world.grains()) {
        using namespace grader_detail;
        const double y = terrain_.height_at(x, z) + r.wheels[0].radius + 0.15;
        const Quat q = axis_angle(0, 1, 0, yaw);
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)},
                       {0, 0, 0}, {0, 0, 0}, 0.05f, 0.5f, 0, 0};
        body = must(phys_.add_body(d));
        // Boxes from source-unit extents (x across, y up, z: front towards −z), see graderModel.ts.
        constexpr double K = 0.34, AY = 1.8, Z0 = 2.1;
        auto box = [&](double x0, double x1, double y0, double y1, double z0, double z1, double mass, uint32_t grp) {
            DirtColliderDesc c{DIRT_SHAPE_CUBOID,
                               {float((x1 - x0) * K / 2), float((y1 - y0) * K / 2), float((z1 - z0) * K / 2)},
                               {float(-(x0 + x1) * K / 2), float(((y0 + y1) / 2 - AY) * K), float(-((z0 + z1) / 2 - Z0) * K)},
                               {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN, float(mass), 1, grp, nullptr, 0, 0};
            must(phys_.add_collider(body, c));
        };
        const uint32_t vg = groups::vehicle;
        box(-2.1, 2.1, 1.0, 6.9, -0.4, 7.45, MASS.rear, vg);     // engine, transmission, rear frame over the tandems
        box(-2.3, 2.3, 3.3, 9.8, -5.5, -0.4, MASS.cab, vg);      // cab
        box(-0.5, 0.5, 3.8, 5.7, -14.5, -5.5, MASS.frame, vg);   // gooseneck main frame
        box(-1.0, 1.0, 1.2, 4.6, -17.0, -14.5, MASS.front, vg);  // front of the frame, over the front axle
        // Mass only (the tools have their own colliders): drawbar/circle/moldboard, push blade, ripper.
        box(-1.5, 1.5, 0.5, 3.0, -11, -7, MASS.blade, 0);
        box(-1.5, 1.5, 1.8, 4.5, -20.4, -18.5, MASS.push, 0);
        box(-1.5, 1.5, 0.5, 2.5, 8.5, 10.5, MASS.ripper, 0);
        total_mass = MASS.rear + MASS.cab + MASS.frame + MASS.front + MASS.blade + MASS.push + MASS.ripper;
        const Quat tq = axis_angle(0, 0, 1, 3.141592653589793 / 2);
        for (const auto& w : r.wheels) {
            DirtColliderDesc c{DIRT_SHAPE_CYLINDER, {float(w.width / 2), float(w.radius), 0},
                               {float(w.centre.x), float(w.centre.y), float(w.centre.z)},
                               {float(tq.x), float(tq.y), float(tq.z), float(tq.w)}, 0, 0.8f, 0, DIRT_MASS_FROM_DENSITY, 0, 1,
                               groups::tyre, nullptr, 0, 0};
            Wheel wh;
            wh.collider = must(phys_.add_collider(body, c));
            wh.local = w.centre;
            wh.front = w.front; wh.left = w.left; wh.tandem = w.tandem; wh.r = w.radius; wh.width = w.width;
            wh.obj = w.obj;
            wheels.push_back(wh);
        }
        wheelbase_ = first_front().local.z;  // origin is between the tandem axles
        must(read_body());
        sync_visual();
        add_blade("moldboard", r.moldboard, r.mold_tip);
        add_blade("push", r.push_blade, r.push_tip);
    }

    Rig& model() override { return rig.rig; }
    std::array<double, 3> translation() const override { return {pose_[0], pose_[1], pose_[2]}; }
    Quat rotation() const { return Quat{pose_[3], pose_[4], pose_[5], pose_[6]}; }
    double speed() const override { return js::hypot({vel_[0], vel_[2]}); }
    double top_speed() const { return grader_detail::DRIVE.max_speed; }
    /// The moldboard's grain handle.
    sim::Bucket& bucket_h() { return *blades[0].bucket; }
    /// Earth on the blades: carried in their curve and shoved ahead of them (m³).
    double load() const {
        double s = 0;
        for (const auto& b : blades) s = s + b.bucket->load + b.bucket->dragged;  // reduce((s, b) => s + load + dragged)
        return s;
    }
    static constexpr double bucket_capacity() { return 3; }
    double cut_resist() const { return cut_resist_; }
    const ToolPush* push() const { return push_ ? &*push_ : nullptr; }

    void step(double dt, const Input& in) override {
        using namespace grader_detail;
        must(read_body());
        const auto saved = j;
        auto s = actuate(steer, steer_vel, -in.steer * STEER.max, STEER.speed, STEER.accel, dt, -STEER.max, STEER.max);
        steer = s[0]; steer_vel = s[1];
        auto drive = [&](int k, double cmd, double slow) {
            const JointSpec& J = JOINT[k];
            const auto r = actuate(j[size_t(k)], jv[size_t(k)], j[size_t(k)] + cmd * 10, J.speed * slow, J.accel, dt, J.min, J.max);
            j[size_t(k)] = r[0];
            jv[size_t(k)] = r[1];
        };
        drive(LIFT, in.boom, cut_resist_);
        drive(BANK, -in.bucket, cut_resist_);
        drive(CIRCLE, in.stick, cut_resist_);
        drive(SHIFT, in.swing, cut_resist_);
        drive(PUSH, -in.aux1, cut_resist_);
        drive(RIPPER, in.aux2, 1);

        sync_visual();
        update_colliders();
        tyres(dt, in);
        bool stall = prop_reaction(dt);
        stall = machine_reaction(dt) || stall;
        bool cut = false;
        double rate = 0;
        for (auto& b : blades) {
            const auto r = dig(b, dt);
            stall = stall || r.stall;
            cut = cut || r.cutting;
            rate += r.rate;
        }
        cut_resist_ = rate > 0.02 ? three::jmax(0.8, 1 / (1 + rate / 10)) : 1;
        if (rip(dt)) { j[RIPPER] = saved[RIPPER]; jv[RIPPER] = 0; cut = true; }
        cutting = cut;
        if (stall) {
            for (int k : {LIFT, BANK, PUSH}) { j[size_t(k)] = saved[size_t(k)]; jv[size_t(k)] *= 0.3; }
            sync_visual();
            for (auto& b : blades) b.prev_tip = tip_local_of(b);
        }
        for (auto& b : blades) {
            move_blade_body(b);
            b.bucket->world = rig.rig.at(b.obj).world;  // the grains step next, with the blades where they are now
        }
    }

    void update_visual() override {
        (void)read_body();
        pose_rig();
        for (const auto& w : wheels) {
            rig.rig.set_rotation_x(w.obj, w.spin);
            const double droop = three::clamp(w.comp > 0 ? 0 : w.comp, -0.15, 0);
            rig.rig.at(w.obj).position.y = (w.front ? 0 : w.local.y) + droop;
        }
        rig.rig.update_world(&root);
        for (auto& b : blades) b.bucket->world = rig.rig.at(b.obj).world;
    }

    /// resetContacts: forget the tyres' contacts and the drive.
    void reset_contacts() {
        for (auto& w : wheels) {
            w.prev.reset(); w.comp_prev.reset();
            w.comp_rate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0;
        }
        cmd_ = 0;
    }

    void state(StateIo& io) override { io(steer, steer_vel, j, jv); io.tally(moved, ripped); }
    void restored() override {
        update_visual();
        update_colliders();
        for (auto& b : blades) {
            place_tool(phys_, b.body, rig.rig.at(b.obj).world);
            b.prev_tip = tip_local_of(b);
            b.prev_w = world_pos(rig.rig.at(b.obj).world);
        }
    }

private:
    struct DigResult { bool stall, cutting; double rate; };

    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("grader: " + r.error().message);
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
    const Wheel& first_front() const {
        for (const auto& w : wheels)
            if (w.front) return w;
        throw std::runtime_error("grader: no front wheel");
    }

    /// syncVisual: the root from the body and the rig posed (no world matrices).
    void pose_rig() {
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, rotation(), Vec3{1, 1, 1});
        const auto a = wheel_angles(steer);
        GraderPose P;
        P.steer_l = a[0]; P.steer_r = a[1];
        P.lift = j[0]; P.bank = j[1]; P.circle = j[2]; P.shift = j[3]; P.push = j[4]; P.ripper = j[5];
        rig.pose(P);
    }
    /// syncVisual and root.updateMatrixWorld(true).
    void sync_visual() {
        pose_rig();
        rig.rig.update_world(&root);
    }
    Vec3 tip_world(const Blade& b) const {
        Vec3 v = b.tip;
        return v.apply_matrix4(rig.rig.at(b.obj).world);
    }
    Vec3 tip_local_of(const Blade& b) const {
        Vec3 v = tip_world(b);
        return v.apply_matrix4(root.inverse());
    }

    void add_blade(const std::string& name, int obj, const Vec3& tip) {
        Blade b;
        b.name = name;
        b.obj = obj;
        b.bucket = &grains_.attach_bucket(rig.rig.at(obj).world, subtree_tris(rig.rig, obj), true);
        DirtBodyDesc kd{DIRT_BODY_KINEMATIC_POSITION, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        b.body = must(phys_.add_body(kd));
        const auto hull = b.bucket->hull_points();
        if (!hull.empty()) {
            DirtColliderDesc hd{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool,
                                hull.data(), uint32_t(hull.size() / 3), 0};
            b.collider = must(phys_.add_collider(b.body, hd));
        } else {
            DirtColliderDesc cd{DIRT_SHAPE_CUBOID, {1.7f, 0.3f, 0.2f}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1,
                                groups::tool, nullptr, 0, 0};
            b.collider = must(phys_.add_collider(b.body, cd));
        }
        b.normal = b.bucket->opening_local();
        b.tip = tip;
        blades.push_back(b);
        Blade& nb = blades.back();
        move_blade_body(nb);
        nb.prev_tip = tip_local_of(nb);
        nb.prev_w = world_pos(rig.rig.at(obj).world);
    }
    void move_blade_body(const Blade& b) {
        const Mat4& m = rig.rig.at(b.obj).world;
        const Quat q = world_quat(m);
        const float d[7] = {float(m.e[12]), float(m.e[13]), float(m.e[14]), float(q.x), float(q.y), float(q.z), float(q.w)};
        must(phys_.set_next_kinematic(std::span(&b.body, 1), d));
    }

    /// Front wheel angles for a centre steering angle: Ackermann, so both roll about one point.
    std::array<double, 2> wheel_angles(double g) const {
        if (std::fabs(g) < 1e-4) return {0, 0};
        const double L = wheelbase_, R = L / js::tan(g), t = rig.kingpin_x;
        return {js::atan(L / (R - t)), js::atan(L / (R + t))};
    }
    void update_colliders() {
        using namespace grader_detail;
        const auto a = wheel_angles(steer);
        const Quat tq = axis_angle(0, 0, 1, 3.141592653589793 / 2);
        for (auto& w : wheels) {
            if (!w.front) continue;
            Quat q = axis_angle(0, 1, 0, w.left ? a[0] : a[1]);
            const Vec3 l = wheel_local(w);
            q.multiply(tq);
            const float t[3] = {float(l.x), float(l.y), float(l.z)}, rq[4] = {float(q.x), float(q.y), float(q.z), float(q.w)};
            must(phys_.set_collider_local(w.collider, t, rq));
        }
    }
    /// Wheel centre (machine frame), front wheels turned about their kingpins.
    Vec3 wheel_local(const Wheel& w) const {
        Vec3 out = w.local;
        if (w.front) {
            const auto ang = wheel_angles(steer);
            const double a = w.left ? ang[0] : ang[1], kx = w.left ? rig.kingpin_x : -rig.kingpin_x;
            const double dx = out.x - kx, dz = 0;
            out.x = kx + dx * js::cos(a) + dz * js::sin(a);
            out.z = w.local.z - dx * js::sin(a) + dz * js::cos(a);
        }
        return out;
    }
    /// Commanded speed of each driven tyre relative to the machine's: in a turn the outer ones run faster.
    std::vector<double> turn_ratios() const {
        const double g = steer;
        std::vector<double> out(wheels.size(), 1.0);
        if (std::fabs(g) < 0.01) return out;
        const double R = wheelbase_ / js::tan(g);  // instant centre on the tandem centre line, at x = R
        for (size_t i = 0; i < wheels.size(); ++i) out[i] = js::hypot({R - wheels[i].local.x, wheels[i].local.z}) / std::fabs(R);
        return out;
    }

    grader_detail::Ground ground_at(const Vec3& p) const {
        using namespace grader_detail;
        const Terrain& tr = terrain_;
        if (!Terrain::in_bounds(p.x, p.z, 1)) return COMPACT;
        const size_t i = tr.index(int(js::round(Terrain::to_grid(p.x))), int(js::round(Terrain::to_grid(p.z))));
        const double loose = tr.loose(i), soil = tr.soil(i);
        if (loose + soil < 0.03) return ROCK;
        if (loose > 0.12) return LOOSE;
        return COMPACT;
    }

    /// How much more the cylinders may lever the machine (1 level with the ground under it … 0 at 18° off it).
    double liftable() const {
        Vec3 up{0, 1, 0};
        up.apply_quaternion(rotation());
        const Terrain& T = terrain_;
        constexpr double e = 3;
        const double tx = pose_[0], tz = pose_[2];
        Vec3 n{T.height_at(tx - e, tz) - T.height_at(tx + e, tz), 2 * e, T.height_at(tx, tz - e) - T.height_at(tx, tz + e)};
        n.normalize();
        return three::clamp(1 - js::acos(three::clamp(up.dot(n), -1, 1)) / 0.31, 0, 1);
    }

    bool tool_reaction(Vec3 force, const Vec3& at, double dt) {
        using namespace grader_detail;
        const double f = force.length();
        bool stall = false;
        if (f > ARM_FORCE) { force.multiply_scalar(ARM_FORCE / f); stall = true; }
        impulse(force.multiply_scalar(dt * liftable()), at);
        return stall;
    }

    void tyres(double dt, const Input& in);
    /// propReaction: boulders and logs a blade pushes push back, through its cylinders (capped: relief valves).
    bool prop_reaction(double dt) {
        bool stall = false;
        for (auto& b : blades) {
            PropPush p = prop_push(phys_, b.collider);
            if (p.imp.length_sq() < 1e-6) continue;
            stall = tool_reaction(p.imp.divide_scalar(three::jmax(dt, 1e-4)), p.at, dt) || stall;
        }
        return stall;
    }
    bool machine_reaction(double dt);
    DigResult dig(Blade& b, double dt);
    bool rip(double dt);

    dirt::Physics& phys_;
    Terrain& terrain_;
    Grains& grains_;
    double wheelbase_ = 1, cmd_ = 0, cut_resist_ = 1;
    double pose_[7] = {0, 0, 0, 0, 0, 0, 1};
    double vel_[6] = {0, 0, 0, 0, 0, 0};
    std::optional<ToolPush> push_;
    std::vector<PushShape> push_shapes_;
};

inline void MotorGrader::tyres(double dt, const Input& in) {
    using namespace grader_detail;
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
    const auto ang = wheel_angles(steer);
    const std::vector<double> ratios = turn_ratios();

    struct St {
        Wheel* w;
        size_t i;
        Vec3 fwd, right, point;
        double normal = 0, raw = 0;
        bool hit = false;
        DirtCollider prop = DIRT_NONE;
        double vf = 0, vl = 0;
        Ground soil{};
        double fl = 0, ft = 0;
    };
    const size_t nw = wheels.size();
    std::vector<St> st(nw);
    std::vector<float> rays(nw * 7);
    std::vector<Vec3> origins(nw);
    std::vector<double> lens(nw);
    for (size_t i = 0; i < nw; ++i) {
        Wheel& w = wheels[i];
        Quat q = rot;
        if (w.front) q.multiply(axis_angle(0, 1, 0, w.left ? ang[0] : ang[1]));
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
    for (size_t i = 0; i < nw; ++i) {
        St& s = st[i];
        Wheel& w = *s.w;
        const bool hit = toi[i] >= 0;
        const double dist = hit ? double(toi[i]) : lens[i];
        Vec3 point = origins[i];
        point.add_scaled(down, dist);
        Vec3 pv;
        if (w.prev) { pv = point; pv.sub(*w.prev).divide_scalar(dt); }
        w.prev = point;
        // Speed over what it stands on (a moving deck carries it).
        if (hit) {
            s.prop = hit_c[i];
            pv.sub(surface_vel(phys_, s.prop, point));
        }
        w.comp = TYRE.ray_up + w.r - dist;
        const double raw_rate = hit && w.comp_prev ? (w.comp - *w.comp_prev) / dt : 0;
        w.comp_rate += (raw_rate - w.comp_rate) * 0.35;
        const double comp_rate = w.comp_rate;
        if (hit) w.comp_prev = w.comp; else w.comp_prev.reset();
        // Spring force, unclamped (a tyre off the ground pulls nothing, but its pair's pivot needs the sum).
        const double raw = TYRE.k * w.comp + TYRE.c * comp_rate;
        s.point = point;
        s.normal = hit && w.comp > 0 ? three::jmax(0, raw) : 0;
        s.raw = raw;
        s.hit = hit;
        s.vf = pv.dot(s.fwd);
        s.vl = pv.dot(s.right);
        s.soil = ground_at(point);
    }
    // Oscillating front axle, and a tandem on each side rocking on its pivot: the pair turns about its pivot to
    // keep both tyres down (within its travel), so they share the load equally.
    auto share = [&](auto pick) {
        St* a[2];
        int n = 0;
        for (auto& s : st)
            if (pick(s)) { if (n < 2) a[n] = &s; ++n; }
        if (n != 2 || !a[0]->hit || !a[1]->hit || std::fabs(a[0]->w->comp - a[1]->w->comp) > 0.45) return;
        const double m = three::jmax(0, (a[0]->raw + a[1]->raw) / 2);
        a[0]->normal = m;
        a[1]->normal = m;
    };
    share([](const St& s) { return s.w->front; });
    share([](const St& s) { return !s.w->front && s.w->left; });
    share([](const St& s) { return !s.w->front && !s.w->left; });
    for (auto& s : st) s.w->n = s.normal;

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
                        fl += cd * slip_l;
                        ft += LATERAL * cd * slip_t;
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
            // Tandem wheels: driven, braked when idle. Front wheels: free rolling.
            double motor = 0;
            if (!w.front) {
                const double e = cmd_ * ratios[s.i] - w.w;
                w.hold = clamp(w.hold + e * h, -f_max / DRIVE.hold, f_max / DRIVE.hold);
                motor = clamp(DRIVE.stiffness * e + DRIVE.hold * w.hold, -f_max, f_max);
            }
            const double roll = DRIVE.roll * s.normal * js::tanh(w.w / 0.05);
            w.w += ((motor - roll - fl) / (w.front ? DRIVE.wheel_mass * 0.5 : DRIVE.wheel_mass)) * h;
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
        g.axle = Vec3{0, 0, 0};
        g.axle.apply_quaternion(rot).add(pos);
        g.mass = must(phys_.read_mass_props(body))[0];
        g.curve = js::tan(steer) / wheelbase_;
        g.parked = !travelling && !(pushed && pushed->being_pushed(body));
        stands = Standing{b, g};
    }
}

inline bool MotorGrader::machine_reaction(double dt) {
    using namespace grader_detail;
    if (push_shapes_.empty()) {
        std::vector<DirtBody> own{body};
        for (const auto& b : blades) {
            push_shapes_.push_back(PushShape{b.name, {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, b.collider, {}, {}}, {}, {}});
            own.push_back(b.body);
        }
        push_.emplace(phys_, pushed, ARM_FORCE, own);
    }
    for (size_t i = 0; i < blades.size(); ++i) {
        const Mat4& m = rig.rig.at(blades[i].obj).world;
        push_shapes_[i].pos = world_pos(m);
        push_shapes_[i].rot = world_quat(m);
    }
    const PushResult r = push_->step(push_shapes_, dt);
    if (r.force.length_sq() < 1e-6) return false;
    return tool_reaction(r.force, r.at, dt) || r.stall;
}

inline MotorGrader::DigResult MotorGrader::dig(Blade& b, double dt) {
    using namespace grader_detail;
    const double idt = 1 / three::jmax(dt, 1e-4);
    const Mat4& bw_m = rig.rig.at(b.obj).world;
    const Vec3 tip = tip_world(b);
    Vec3 tip_l = tip;
    tip_l.apply_matrix4(root.inverse());
    const Quat rq = world_quat(root);
    Vec3 tool_vel = tip_l;
    tool_vel.sub(b.prev_tip).multiply_scalar(idt).apply_quaternion(rq);
    b.prev_tip = tip_l;
    const Vec3 bw = world_pos(bw_m);
    Vec3 vel = bw;
    vel.sub(b.prev_w).multiply_scalar(idt);
    b.prev_w = bw;

    b.bucket->world = bw_m;
    const auto probe = grains_.excavate(*b.bucket, false);
    const double cut_rate = probe.cut * idt, push_rate = probe.pushed * idt;
    bool stall = false;
    if (push_rate > 3 * PUSH_LIMIT && tool_vel.length() > 0.02 && tool_vel.y < 0.05) {
        stall = true;
        if (tool_vel.y < -0.03) tool_reaction(Vec3{0, total_mass * 9.81 * 0.35, 0}, tip, dt);
    }
    // Resistance: cutting, shoving firm earth, and dragging the loose heap along.
    Vec3 horiz{vel.x, 0, vel.z};
    const double sp = horiz.length();
    const double dragged = b.bucket->dragged + b.bucket->load;
    if (sp > 0.02 && (cut_rate > 0 || push_rate > 0 || dragged > 0)) {
        const double f = three::jmin(DIG_N_MAX, CUT_N * cut_rate + PUSH_N * push_rate + DRAG_N * dragged * three::jmin(1, sp / 0.3));
        Vec3 dir = horiz;
        dir.divide_scalar(sp);
        // On the blade's face: the face normal (horizontal), scaled so the part against the travel is f. Pushing
        // with the back of the blade, the resistance is simply against travel.
        Vec3 n = b.normal;
        n.transform_direction(bw_m);
        n.y = 0;
        const double nl = n.length();
        const double along = nl > 1e-3 ? n.dot(dir) / nl : 0;
        Vec3 F = along > 0.5 ? n.multiply_scalar(-f / (nl * along)) : dir.multiply_scalar(-f);
        impulse(F.multiply_scalar(dt), tip);
    }
    if (vel.y < -0.08 && (probe.cut + probe.pushed) > 0) {
        const double f = three::jmin(BEAR_MAX * total_mass * 9.81, (-vel.y - 0.08) * BEAR_C);
        impulse(Vec3{0, f * dt, 0}, tip);
    }
    b.bucket->world = bw_m;
    const auto dug = grains_.excavate(*b.bucket, true);
    moved += dug.native;
    const double rate = (dug.cut + dug.pushed) * idt;

    // Rock under the edge.
    const Terrain& T = terrain_;
    const double rock_y = Terrain::in_bounds(tip.x, tip.z, 1) ? T.rock_at(tip.x, tip.z) : -1e9;
    const double pen = rock_y - tip.y;
    bool cut = rate > 0.02;
    if (pen > 0) {
        constexpr double e = 0.35;
        Vec3 n{T.rock_at(tip.x - e, tip.z) - T.rock_at(tip.x + e, tip.z), 2 * e, T.rock_at(tip.x, tip.z - e) - T.rock_at(tip.x, tip.z + e)};
        n.normalize();
        tool_reaction(n.multiply_scalar(three::jmin(pen * 2000000, ARM_FORCE)), tip, dt);
        cut = true;
        if (pen > 0.05 && pen > b.prev_pen + 1e-4) stall = true;
    }
    b.prev_pen = three::jmax(pen, 0);
    return {stall, cut, rate};
}

/// Ripper shanks below the native surface loosen it to their depth and drag on the machine in proportion to how
/// deep they run in firm ground. On rock they bear on it: going deeper stalls (returns true).
inline bool MotorGrader::rip(double dt) {
    using namespace grader_detail;
    Terrain& T = terrain_;
    const Mat4& beam = rig.rig.at(rig.ripper_beam).world;
    float v[6];
    must(phys_.read_velocities(std::span(&body, 1), v));  // body.linvel(): the impulses so far this step included
    const double vx = v[0], vz = v[2];
    const double sp = js::hypot({vx, vz});
    double draft = 0;
    bool on_rock = false;
    int in_ground = 0;
    Vec3 at;
    for (const auto& tl : rig.ripper_tips) {
        Vec3 p = tl;
        p.apply_matrix4(beam);
        if (!Terrain::in_bounds(p.x, p.z, 2)) continue;
        const size_t i = T.index(int(js::round(Terrain::to_grid(p.x))), int(js::round(Terrain::to_grid(p.z))));
        const double native = double(T.rock(i)) + double(T.soil(i));
        if (p.y < double(T.rock(i)) - 0.02) { on_rock = true; draft += RIP_ROCK; at.add(p); in_ground++; continue; }
        const double depth = three::jmax(0, native - p.y);
        if (depth <= 0) continue;
        draft += RIP_N * three::jmin(depth, double(T.soil(i)));
        at.add(p);
        in_ground++;
        ripped += T.loosen(p.x, p.z, p.y);
    }
    if (draft > 0 && sp > 0.02) {
        at.divide_scalar(in_ground);
        Vec3 dir{vx, 0, vz};
        dir.divide_scalar(sp);
        impulse(dir.multiply_scalar(-draft * three::jmin(1, sp / 0.2) * dt), at);
    }
    return on_rock && jv[grader_detail::RIPPER] < 0;
}

}  // namespace machines
