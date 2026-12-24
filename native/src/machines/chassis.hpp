// The running gear of the wheeled road machines (src/chassis.ts TruckChassis), ported step for step: one
// Rapier body on ray-contact tyres with springs and dampers, a tandem that shares its load, an automatic
// gearbox the engine's power limits, limited-slip locks, anti-lock brakes, soil-shear tyres with a carcass
// that relaxes as it rolls, Ackermann steering eased off with speed, the frame ploughing loose fill, and
// tyres that trample and rut the ground. The same doubles in the same order as the browser's JavaScript
// (three.js maths, V8's Math functions), and the same calls into Rapier with the same f32 values, so a
// machine driven the same way on the same map moves to the same bits (tests/driving_tests.cpp).
//
// Each tyre's load on a loose prop it stands on is pressed into it (propLoad.ts pressProp), and a moving
// deck under a tyre lends it its speed (surfaceVel). Not here yet: tyre traces (drawing). Being pushed by another machine's tool (machineContact.ts)
// comes through `pushed`, the world's register that tool_push.hpp fills.
//
// Machine frame: +Z forward, +X to the left, Y up; origin at axle height between the tandem axles (on a
// two-axle machine, on the rear axle).
#pragma once

#include "ffi/dirt.hpp"
#include "machines/machine.hpp"
#include "machines/wheeled_rigs.hpp"
#include "sim/three_math.hpp"
#include "sim/world.hpp"
#include "terrain/js_exp.hpp"

#include <algorithm>
#include <array>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace machines {

using three::Quat;
using three::Vec3;

namespace chassis_detail {
constexpr double DEG = 3.141592653589793 / 180;
struct Roll { double rock = 0.02, firm = 0.035, loose = 0.07, loose_deep = 0.22, wet = 0.09; };
constexpr Roll ROLL{};
struct Ground { double mu, K, roll; };
constexpr Ground COMPACT{0.75, 0.025, ROLL.firm}, LOOSE{0.55, 0.045, ROLL.loose}, ROCK{0.75, 0.01, ROLL.rock},
                 WET{0.4, 0.05, ROLL.wet};
constexpr double HOLD_SPEED = 1.2, ABS_SHEAR = 1.4, SHEAR_SAT = 4, LATERAL = 0.9, TYRE_KT = 0.1, RELAX = 0.6;
/// tracks.ts: deepest a tyre presses native soil (m); ground pressure for the full depth (Pa); rate (m/s).
constexpr double TYRE_RUT = 0.045, RUT_PRESSURE = 90000, RUT_RATE = 0.12;

using three::clamp;
using three::jmax;
using three::jmin;
using three::sign;
inline Quat axis_angle(double x, double y, double z, double a) { Quat q; q.set_from_axis_angle(Vec3{x, y, z}, a); return q; }
/// THREE.MathUtils.lerp.
inline double lerp(double x, double y, double t) { return (1 - t) * x + t * y; }
}  // namespace chassis_detail

/// chassis.ts actuate: a joint driven towards a target, at most `speed`, accelerating at most `accel`.
inline std::array<double, 2> actuate(double x, double v, double target, double speed, double accel, double dt, double lo,
                                     double hi) {
    using namespace chassis_detail;
    const double want = clamp((target - x) * 6, -speed, speed);
    v += clamp(want - v, -accel * dt, accel * dt);
    x += v * dt;
    if (x < lo) { x = lo; v = 0; }
    if (x > hi) { x = hi; v = 0; }
    return {x, v};
}

struct ChassisSpec {
    struct Tyre { double k, c; };
    struct {
        Tyre front, rear;
        double ray_up, ray_extra;
    } tyre;
    struct {
        double max_speed, max_reverse, force, power, spool, engine_brake, brake, lock, stiffness, hold, wheel_mass;
        bool all_wheel = false;
    } drive;
    double frame_bottom = 0;
    double plough[2] = {0, 0};
    std::optional<double> corner_g, tyre_kt, relax, rear_grip, brake_front;
    bool traction = false;
    std::optional<double> abs_recover, abs_shear;
    double coast = 0.3;  // how hard it brakes by itself in the game when the throttle is let go (of the brakes' force)
};

struct ChassisWheel {
    Vec3 local;
    bool front = false, left = false;
    int tandem = 0;
    double r = 0, width = 0, k = 0, c = 0;
    double w = 0, hold = 0, jl = 0, jt = 0;
    std::optional<Vec3> prev;
    double spin = 0, comp = 0, n = 0, abs = 1;
    std::optional<double> comp_prev;
    double comp_rate = 0;
    int obj = -1;  // the rig's spinning group
    DirtCollider collider = DIRT_NONE;
};

class Chassis : public Machine {
public:
    using Terrain = sim::World::Terrain;
    /// Water depth over the ground (TruckChassis.waterAt): wet ground is slippery. Empty: none.
    std::function<double(double, double)> water_at;

    double steer = 0, steer_vel = 0;
    double speed_limit = 1;
    std::vector<ChassisWheel> wheels;
    double wheelbase = 1;

    /// The body's pose as Rapier has it (f32): translation, rotation (x, y, z, w).
    std::array<double, 3> translation() const override { return {pose_[0], pose_[1], pose_[2]}; }
    Quat rotation() const { return Quat{pose_[3], pose_[4], pose_[5], pose_[6]}; }
    /// Horizontal speed (m/s).
    double speed() const override { return js::hypot({vel_[0], vel_[2]}); }
    double top_speed() const { return spec_.drive.max_speed; }
    double torque() const { return torque_; }
    double brake_pedal() const { return brake_pedal_; }
    double hold_pedal() const { return hold_pedal_; }
    double gear() const { return gear_; }

    /// resetContacts: forget the tyres' contacts and the drive (a machine woken after sleeping).
    void reset_contacts() {
        for (auto& w : wheels) {
            w.prev.reset();
            w.comp_prev.reset();
            w.comp_rate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0; w.abs = 1;
        }
        torque_ = 0; brake_pedal_ = 0; hold_pedal_ = 0; gear_ = 1;
    }

    void state(StateIo& io) override { io(steer, steer_vel, speed_limit); }

    /// Refreshes the body's pose and velocities from Rapier (after a world step).
    dirt::Result<> read_body() {
        float p[7];
        if (auto r = phys_.read_poses(std::span(&body, 1), p); !r) return r;
        for (int k = 0; k < 7; ++k) pose_[k] = p[k];
        float v[6];
        if (auto r = phys_.read_velocities(std::span(&body, 1), v); !r) return r;
        for (int k = 0; k < 6; ++k) vel_[k] = v[k];
        return {};
    }

protected:
    Chassis(sim::World& world, const ChassisSpec& spec, double kingpin_x, double x, double y, double z, double yaw)
        : world_(world), phys_(world.physics()), terrain_(world.terrain()), spec_(spec), kingpin_x_(kingpin_x) {
        using namespace chassis_detail;
        const Quat q = axis_angle(0, 1, 0, yaw);
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)},
                       {0, 0, 0}, {0, 0, 0}, 0.03f, 0.4f, 0, 0};
        body = must(phys_.add_body(d));
        must(read_body());
    }

    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("chassis: " + r.error().message);
        if constexpr (!std::is_void_v<T>) return std::move(*r);
    }

    /// A convex hull collider on the body with a given mass (ColliderDesc.convexHull(pts).setMass(m)).
    DirtCollider add_hull(const std::vector<float>& pts, float mass, float friction, uint32_t grp) {
        DirtColliderDesc c{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, friction, 0, DIRT_MASS_GIVEN, mass, 1, grp,
                           pts.data(), uint32_t(pts.size() / 3), 0};
        return must(phys_.add_collider(body, c));
    }

    /// addWheels: the tyres (colliders that meet props and machines) and their ground contacts.
    void add_wheels(const std::vector<WheelNode>& rig_wheels) {
        using namespace chassis_detail;
        const Quat tq = axis_angle(0, 0, 1, 3.141592653589793 / 2);
        for (const auto& w : rig_wheels) {
            DirtColliderDesc c{DIRT_SHAPE_CYLINDER, {float(w.width / 2), float(w.radius), 0},
                               {float(w.centre.x), float(w.centre.y), float(w.centre.z)},
                               {float(tq.x), float(tq.y), float(tq.z), float(tq.w)}, 0, 0.8f, 0, DIRT_MASS_FROM_DENSITY, 0, 1,
                               groups::tyre, nullptr, 0, 0};
            ChassisWheel cw;
            cw.collider = must(phys_.add_collider(body, c));
            const auto& k = w.front ? spec_.tyre.front : spec_.tyre.rear;
            cw.local = w.centre;
            cw.front = w.front; cw.left = w.left; cw.tandem = w.tandem; cw.r = w.radius; cw.width = w.width;
            cw.k = k.k; cw.c = k.c;
            cw.obj = w.obj;
            wheels.push_back(cw);
        }
        double wb = -std::numeric_limits<double>::infinity();
        for (const auto& w : wheels)
            if (w.front) wb = jmax(wb, w.local.z);
        wheelbase = wb;
    }

    /// Steering towards the wheel's lock (A/D), eased off with speed.
    void steer_step(double dt, const Input& in) {
        using namespace chassis_detail;
        const double v = speed(), a = spec_.corner_g.value_or(0.25) * 9.81;
        const double lock = clamp(js::atan((wheelbase * a) / jmax(1e-3, v * v)), 3 * DEG, 36 * DEG);
        const auto r = actuate(steer, steer_vel, -in.steer * lock, 32 * DEG, 90 * DEG, dt, -lock, lock);
        steer = r[0];
        steer_vel = r[1];
    }

public:
    /// Front wheel angles for a centre steering angle: Ackermann, so both roll about one point.
    std::array<double, 2> wheel_angles(double g, std::optional<double> z_opt = std::nullopt) const {
        const double z = z_opt.value_or(wheelbase);
        if (std::fabs(g) < 1e-4) return {0, 0};
        const double L = wheelbase, R = L / js::tan(g), t = kingpin_x_;
        return {js::atan(z / (R - t)), js::atan(z / (R + t))};
    }
    double wheel_angle(const ChassisWheel& w) const {
        const auto a = wheel_angles(steer, w.local.z);
        return w.left ? a[0] : a[1];
    }
    /// Wheel centre (machine frame), front wheels turned about their kingpins.
    Vec3 wheel_local(const ChassisWheel& w) const {
        Vec3 out = w.local;
        if (w.front) {
            const double a = wheel_angle(w), kx = w.left ? kingpin_x_ : -kingpin_x_;
            const double dx = out.x - kx;
            out.x = kx + dx * js::cos(a);
            out.z = w.local.z - dx * js::sin(a);
        }
        return out;
    }

protected:
    void update_wheel_colliders() {
        using namespace chassis_detail;
        const Quat tq = axis_angle(0, 0, 1, 3.141592653589793 / 2);
        for (auto& w : wheels) {
            if (!w.front) continue;
            Quat q = axis_angle(0, 1, 0, wheel_angle(w));
            const Vec3 l = wheel_local(w);
            q.multiply(tq);
            const float t[3] = {float(l.x), float(l.y), float(l.z)}, r[4] = {float(q.x), float(q.y), float(q.z), float(q.w)};
            must(phys_.set_collider_local(w.collider, t, r));
        }
    }

    /// Commanded speed of each driven tyre relative to the truck's: in a turn the outer ones run faster.
    std::vector<double> turn_ratios() const {
        const double g = steer;
        std::vector<double> out(wheels.size(), 1.0);
        if (std::fabs(g) < 0.01) return out;
        const double R = wheelbase / js::tan(g);
        for (size_t i = 0; i < wheels.size(); ++i) out[i] = js::hypot({R - wheels[i].local.x, wheels[i].local.z}) / std::fabs(R);
        return out;
    }

    /// The root group's pose from the body (syncVisual's first half).
    void sync_root() {
        const Quat q = rotation();
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, q, Vec3{1, 1, 1});
    }

    void tyres(double dt, const Input& in);
    void plough(const Vec3& pos, const Quat& rot, const Vec3& up);
    chassis_detail::Ground ground_at(const Vec3& p) const;
    void tyre_ground(size_t wheel, const Vec3& p, const Vec3& fwd, double width, double radius, double normal, double dt);

    /// Wheels spin and droop on their springs (visual).
    void wheel_visuals(Rig& rig) {
        using namespace chassis_detail;
        for (const auto& w : wheels) {
            rig.set_rotation_x(w.obj, w.spin);
            const double droop = clamp(w.comp > 0 ? 0 : w.comp, -0.15, 0);
            rig.at(w.obj).position.y = (w.front ? 0 : w.local.y) + droop;
        }
    }

    sim::World& world_;
    dirt::Physics& phys_;
    Terrain& terrain_;
    ChassisSpec spec_;
    double kingpin_x_;
    double torque_ = 0, brake_pedal_ = 0, hold_pedal_ = 0, gear_ = 1;
    double pose_[7] = {0, 0, 0, 0, 0, 0, 1};
    double vel_[6] = {0, 0, 0, 0, 0, 0};
};

inline chassis_detail::Ground Chassis::ground_at(const Vec3& p) const {
    using namespace chassis_detail;
    const Terrain& tr = terrain_;
    if (!Terrain::in_bounds(p.x, p.z, 1)) return COMPACT;
    if ((water_at ? water_at(p.x, p.z) : 0.0) > 0.03) return WET;
    const size_t i = tr.index(int(js::round(Terrain::to_grid(p.x))), int(js::round(Terrain::to_grid(p.z))));
    const double loose = tr.loose(i), soil = tr.soil(i);
    if (loose + soil < 0.03) return ROCK;
    if (loose > 0.12) {
        const double sink = clamp((loose - 0.12) / 0.6, 0, 1);
        return {LOOSE.mu, LOOSE.K, lerp(ROLL.loose, ROLL.loose_deep, sink)};
    }
    return COMPACT;
}

/// tracks.ts tyreGround: the tyre's tread printed along the path it takes (`key` names the tyre), and on native
/// soil a shallow rut as deep as its load presses (none on bare rock).
template <class Terrain>
inline void tyre_ground(Terrain& T, Traces* traces, uint64_t key, const Vec3& p, const Vec3& fwd, double width, double radius, double normal, double dt) {
    using namespace chassis_detail;
    const int ix = int(js::round(Terrain::to_grid(p.x))), iz = int(js::round(Terrain::to_grid(p.z)));
    if (!Terrain::in_bounds(p.x, p.z, 1)) return;
    const size_t i = T.index(ix, iz);
    const double loose = T.loose(i), soil = T.soil(i);
    if (loose + soil < 0.03) return;
    if (traces) traces->touch(key, TraceKind::Tyre, p.x, p.z, width);
    if (loose > 0.06) return;
    // rutGround(T, p, fwd, width, radius * 0.5, normal, dt, TYRE_RUT)
    const double shoe_w = width, seg_len = radius * 0.5;
    const double pressure = normal / (shoe_w * seg_len);
    const double depth = TYRE_RUT * jmin(1, pressure / RUT_PRESSURE);
    if (depth < 0.01) return;
    const double fl = js::hypot({fwd.x, fwd.z});
    if (fl < 1e-3) return;
    const double fx = fwd.x / fl, fz = fwd.z / fl;
    T.press(p.x, p.z, fx, fz, shoe_w / 2, seg_len / 2, depth, RUT_RATE * dt);
}

inline void Chassis::tyre_ground(size_t wheel, const Vec3& p, const Vec3& fwd, double width, double radius, double normal, double dt) {
    machines::tyre_ground(terrain_, traces, tyre_key(body, wheel), p, fwd, width, radius, normal, dt);
}

inline void Chassis::plough(const Vec3& pos, const Quat& rot, const Vec3& up) {
    Terrain& tr = terrain_;
    if (up.y < 0.5) return;
    Vec3 fwd{0, 0, 1}, right{-1, 0, 0};
    fwd.apply_quaternion(rot);
    right.apply_quaternion(rot);
    for (double lz = spec_.plough[0]; lz <= spec_.plough[1] + 1e-6; lz += 0.95) {
        Vec3 p{0, spec_.frame_bottom, lz};
        p.apply_quaternion(rot).add(pos);
        if (!Terrain::in_bounds(p.x, p.z, 3)) continue;
        const double ground = tr.height_at(p.x, p.z);
        if (ground < p.y - 0.02) continue;
        const size_t i = tr.index(int(js::round(Terrain::to_grid(p.x))), int(js::round(Terrain::to_grid(p.z))));
        const double floor = three::jmax(p.y - 0.06, ground - double(tr.loose(i)));
        if (floor >= ground - 0.005) continue;
        const double got = tr.cut(p.x, p.z, fwd.x, fwd.z, 0.7, 0.48, floor, 0.3);
        if (got <= 0) continue;
        tr.deposit_at(p.x + right.x * 1.9, p.z + right.z * 1.9, got / 2);
        tr.deposit_at(p.x - right.x * 1.9, p.z - right.z * 1.9, got / 2);
    }
}

inline void Chassis::tyres(double dt, const Input& in) {
    using namespace chassis_detail;
    const auto& D = spec_.drive;
    const auto& T = spec_.tyre;
    const double thr = clamp(in.throttle, -1, 1);
    const Quat r0 = rotation();
    Vec3 axis{0, 0, 1};
    axis.apply_quaternion(r0);
    const double vf = Vec3{vel_[0], vel_[1], vel_[2]}.dot(axis);
    const bool against = thr * vf < 0 && std::fabs(vf) > 0.3;
    const bool pushed_now = pushed ? pushed->being_pushed(body) : false;  // machineContact.beingPushed
    if (thr != 0 && !against) gear_ = sign(thr);
    const bool rolling_back = sign(vf) != gear_ && std::fabs(vf) > 0.05;
    const bool holding = thr == 0 && !pushed_now && (std::fabs(vf) < (vf < 0 ? 2 * HOLD_SPEED : HOLD_SPEED) || rolling_back);
    if (holding) hold_pedal_ = jmin(1, hold_pedal_ + dt / 0.4);
    else hold_pedal_ = jmax(0, hold_pedal_ - dt / (thr != 0 ? jmax(0.2, D.spool * 0.5) : 0.1));
    brake_pedal_ = jmax(against ? std::fabs(thr) : 0, hold_pedal_);
    // The game's: the throttle let go, it slows down by itself (a heavy machine does not glide on).
    if (planted && thr == 0 && !pushed_now) brake_pedal_ = jmax(brake_pedal_, spec_.coast);
    const double want = against || thr == 0 ? 0 : std::fabs(thr);
    torque_ = against ? 0 : torque_ + (want - torque_) * jmin(1, dt / D.spool);
    const double dirn = thr != 0 && !against ? sign(thr) : sign(vf);
    const double top = (dirn >= 0 ? D.max_speed : D.max_reverse) * speed_limit;
    double spin_w = 0;
    int n_driven = 0;
    for (const auto& w : wheels)
        if (!w.front || D.all_wheel) { spin_w += std::fabs(w.w); ++n_driven; }
    const double v_drive = jmax(std::fabs(vf), spin_w / jmax(1, n_driven));
    const double governor = clamp((top - v_drive) / 1.0, 0, 1);
    const double tract = dirn * torque_ * governor * jmin(D.force, D.power / jmax(1, v_drive));
    const double over = jmax(0, std::fabs(vf) - top - 0.3);
    const double engine_brake =
        pushed_now ? 0 : -sign(vf) * ((thr == 0 ? D.engine_brake * std::fabs(vf) : 0) + D.engine_brake * 4 * over);
    const bool braking = brake_pedal_ > 0;
    const Vec3 pos{pose_[0], pose_[1], pose_[2]};
    const Quat rot = rotation();
    Vec3 up{0, 1, 0};
    up.apply_quaternion(rot);
    const Vec3 down{-up.x, -up.y, -up.z};
    const std::vector<double> ratios = turn_ratios();

    struct St {
        ChassisWheel* w;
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
    // The tyres' ground rays (all cast at once: nothing between them changes the world).
    std::vector<float> rays(nw * 7);
    std::vector<Vec3> origins(nw);
    std::vector<double> lens(nw);
    for (size_t i = 0; i < nw; ++i) {
        ChassisWheel& w = wheels[i];
        Quat q = rot;
        if (w.front) q.multiply(axis_angle(0, 1, 0, wheel_angle(w)));
        Vec3 fwd{0, 0, 1}, right{-1, 0, 0};
        fwd.apply_quaternion(q);
        right.apply_quaternion(q);
        Vec3 centre = wheel_local(w);
        centre.apply_quaternion(rot).add(pos);
        Vec3 origin = centre;
        origin.add_scaled(up, T.ray_up);
        const double len = T.ray_up + w.r + T.ray_extra;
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
        ChassisWheel& w = *s.w;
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
        w.comp = T.ray_up + w.r - dist;
        const double raw_rate = hit && w.comp_prev ? (w.comp - *w.comp_prev) / dt : 0;
        w.comp_rate += (raw_rate - w.comp_rate) * 0.35;
        if (hit) w.comp_prev = w.comp; else w.comp_prev.reset();
        const double raw = w.k * w.comp + w.c * w.comp_rate;
        s.point = point;
        s.normal = hit && w.comp > 0 ? jmax(0, raw) : 0;
        s.raw = raw;
        s.hit = hit;
        s.vf = pv.dot(s.fwd);
        s.vl = pv.dot(s.right);
        s.soil = ground_at(point);
    }
    // Each side's tandem rocks on its pivot: the pair shares its load (within its travel); the front pair
    // shares most of theirs.
    auto share = [&](auto pick, double k, double travel) {
        St* a[2];
        int n = 0;
        for (auto& s : st)
            if (pick(s)) { if (n < 2) a[n] = &s; ++n; }
        if (n != 2 || !a[0]->hit || !a[1]->hit || std::fabs(a[0]->w->comp - a[1]->w->comp) > travel) return;
        const double m = jmax(0, (a[0]->raw + a[1]->raw) / 2);
        for (St* x : a) x->normal = jmax(0, x->normal + (m - x->normal) * k);
    };
    share([](const St& s) { return s.w->front; }, 0.7, 0.25);
    share([](const St& s) { return !s.w->front && s.w->left; }, 1, 0.3);
    share([](const St& s) { return !s.w->front && !s.w->left; }, 1, 0.3);
    for (auto& s : st) s.w->n = s.normal;

    constexpr int SUB = 8;
    const double h = dt / SUB;
    const double abs_up = spec_.abs_recover.value_or(4), abs_at = spec_.abs_shear.value_or(ABS_SHEAR);
    const double KT = spec_.tyre_kt.value_or(TYRE_KT), RLX = spec_.relax.value_or(RELAX), rear_grip = spec_.rear_grip.value_or(1);
    int n_front = 0;
    for (const auto& s : st) n_front += s.w->front ? 1 : 0;
    const int n_rear = int(st.size()) - n_front;
    const double bf = spec_.brake_front.value_or(double(n_front) / double(st.size()));
    auto brake_of = [&](bool front) {
        return brake_pedal_ * D.brake * (front ? bf / jmax(1, n_front) : (1 - bf) / jmax(1, n_rear));
    };
    std::vector<St*> driven;
    for (auto& s : st)
        if (D.all_wheel || !s.w->front) driven.push_back(&s);
    for (int sub = 0; sub < SUB; ++sub) {
        double mean = 0;
        for (St* s : driven) mean += s->w->w / ratios[s->i];
        mean /= double(driven.size());
        for (auto& s : st) {
            ChassisWheel& w = *s.w;
            double fl = 0, ft = 0;
            if (s.normal > 0) {
                const double fmax = s.normal * s.soil.mu, K = s.soil.K;
                const double lat = LATERAL * (w.front ? 1 : rear_grip);
                const double slip_l = w.w - s.vf, slip_t = -s.vl;
                w.jl += slip_l * h;
                w.jt += (slip_t - (std::fabs(s.vf) * w.jt) / RLX) * h;
                const double ml = w.jl / K, mt = w.jt / KT;
                w.abs = std::fabs(ml) > abs_at && std::fabs(s.vf) > 0.5 ? jmax(0.15, w.abs - 12 * h) : jmin(1, w.abs + abs_up * h);
                double m = js::hypot({ml, mt});
                if (m > SHEAR_SAT) {
                    const double k = SHEAR_SAT / m;
                    w.jl *= k;
                    w.jt *= k;
                    m = SHEAR_SAT;
                }
                if (m > 1e-9) {
                    const double mag = fmax * (1 - js::exp(-m));
                    fl = (mag * (w.jl / K)) / m;
                    ft = (lat * mag * (w.jt / KT)) / m;
                    if (m < SHEAR_SAT) {
                        fl += ((0.1 * fmax) / K) * slip_l;
                        ft += lat * ((0.1 * fmax) / KT) * slip_t;
                        const double lim = js::hypot({fl, ft / lat}) / fmax;
                        if (lim > 1) {
                            fl /= lim;
                            ft /= lim;
                        }
                    }
                }
            } else {
                w.jl = 0;
                w.jt = 0;
            }
            s.fl += fl / SUB;
            s.ft += ft / SUB;
            double motor = 0;
            if (!w.front || D.all_wheel) {
                const double nd = double(driven.size());
                const double dw = mean * ratios[s.i] - w.w, slack = 0.15 + 0.04 * std::fabs(mean);
                const double lock_f = clamp(D.lock * sign(dw) * jmax(0, std::fabs(dw) - slack), -D.force / nd, D.force / nd);
                double tc = 1;
                if (spec_.traction && tract != 0) {
                    const double spin = (w.w - s.vf) * sign(tract), allow = 0.35 + 0.08 * std::fabs(s.vf);
                    tc = clamp(1 - (spin - allow) / allow, 0.15, 1);
                }
                motor = (tract * tc + engine_brake) / nd + lock_f;
            }
            if (braking) {
                const double e = -w.w, bm = brake_of(w.front) * w.abs;
                w.hold = clamp(w.hold + e * h, -bm / D.hold, bm / D.hold);
                motor += clamp(D.stiffness * e + D.hold * w.hold, -bm, bm);
            } else {
                w.hold = 0;
            }
            const double roll = s.soil.roll * (1 + std::fabs(w.w) / 25) * s.normal * js::tanh(w.w / 0.05);
            w.w += ((motor - roll - fl) / (w.front && !D.all_wheel ? D.wheel_mass * 0.5 : D.wheel_mass)) * h;
        }
    }
    std::vector<DirtBody> ib;
    std::vector<float> imp;
    for (auto& s : st) {
        ChassisWheel& w = *s.w;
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
            tyre_ground(s.i, s.point, s.fwd, w.width, w.r, s.normal, dt);
        }
    }
    if (!ib.empty()) must(phys_.apply_impulses(ib, imp, true));
    if (planted) {
        Bearing b;
        Stance g;
        double rear = 0, at = 0;
        for (const auto& s : st) {
            b.add(phys_, s.normal, s.soil.mu, s.prop, s.point);
            if (!s.w->front) { rear += s.w->local.z; ++at; }
        }
        rear /= jmax(1, at);
        g.up = up;
        g.fwd = Vec3{0, 0, 1};
        g.right = Vec3{-1, 0, 0};
        g.fwd.apply_quaternion(rot);
        g.right.apply_quaternion(rot);
        g.axle = Vec3{0, 0, rear};
        g.axle.apply_quaternion(rot).add(pos);
        g.mass = must(phys_.read_mass_props(body))[0];
        g.curve = js::tan(steer) / (wheelbase - rear);
        g.parked = holding && hold_pedal_ > 0.5;
        g.settle = g.mass > 5000 ? 6 : 4;
        stands = Standing{b, g};
    }
    plough(pos, rot, up);
}

}  // namespace machines
