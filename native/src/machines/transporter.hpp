// The TL-60 machine transporter (src/transporter.ts), ported step for step: an 8x8 tractor (Chassis: tyres,
// gearbox, brakes; both front axles steer about one point, all eight wheels drive) towing a six-axle low trailer,
// a body of its own pinned to the tractor's hitch on a joint that holds it fore and aft and sideways, a stiff
// spring carrying the drawbar's end up and down. The trailer stands on twelve twin-tyre springs (rays to the
// ground) and its six axles steer themselves: the bogie's grip acts at its middle, as one axle there would. Two
// ramps fold down at the back until their tips rest on the ground (K), and fold up (I). The deck and the ramps are
// ground to the machines (groups::deck); loads that ride on it far enough count as hauled. The same doubles in
// the same order as the browser's JavaScript and the same f32 values into Rapier (tests/transporter_tests.cpp).
//
// Not here yet: tyre prints (drawing).
//
// Machine frame (the tractor's): +Z forward, +X to the left, Y up; origin at axle height between the tractor's
// tandem axles. The trailer is laid out in that same frame where the tractor stands when it is made.
#pragma once

#include "machines/chassis.hpp"
#include "machines/tool_push.hpp"
#include "machines/transporter_rig.hpp"
#include "terrain/js_exp.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace machines {

namespace transporter_detail {
constexpr double DEG = 3.141592653589793 / 180;
/// TRANSPORTER_TL60 (transporterModel.ts).
struct Spec {
    double axle_y = TransporterRig::AXLE_Y, kingpin_x = TransporterRig::KINGPIN_X;
    struct { double frame = 13000, front = 7000, gear = 6000; } tractor;
    struct { double frame = 11500, axles = 3600; } trailer;
    double hitch[3] = {0, 0.74, -1.85};
    struct { double y, z_front, z_back, half_w; } deck{TransporterRig::DECK_Y, TransporterRig::DECK_Z_FRONT, TransporterRig::DECK_Z_BACK,
                                                       TransporterRig::DECK_HALF_W};
    struct { double y, z, length, thick, x, half_w; } ramp{TransporterRig::RAMP_Y, TransporterRig::RAMP_Z, 2.15 * TransporterRig::RAMP_STRETCH, 0.17,
                                                           (TransporterRig::RAMP_OUTER + TransporterRig::RAMP_INNER) / 2,
                                                           (TransporterRig::RAMP_OUTER - TransporterRig::RAMP_INNER) / 2};
    double rating = 60;
};
inline const Spec TL60{};
inline ChassisSpec chassis_spec(const Spec& S) {
    ChassisSpec s;
    s.tyre = {{900000, 90000}, {1000000, 100000}, 0.25, 0.4};
    s.drive = {9, 2.5, 240000, 360000, 1.3, 2600, 200000, 90000, 600000, 400000, 700, true};
    s.frame_bottom = 0.38 - S.axle_y;
    s.plough[0] = -1.4;
    s.plough[1] = 5.6;
    s.corner_g = 0.18;
    return s;
}
/// The trailer's running gear: one contact per twin-tyre pair, at this distance either side.
struct Trailer {
    double x = 1.2, k = 1300000, c = 35000, ray_up = 0.25, ray_extra = 0.35, width = 0.62;
    double brake = 230000, stiffness = 500000, hold = 300000;
    double mu = 0.7, roll = 0.03;
};
constexpr Trailer TRAILER{};
constexpr double KT = 0.1, RELAX = 0.6, SAT = 4;
struct Drawbar { double k = 400000, c = 50000; };
constexpr Drawbar DRAWBAR{};
struct Ramp { double speed = 32 * DEG, accel = 80 * DEG, max = 130 * DEG; };
constexpr Ramp RAMP{};
constexpr double HAUL = 25;
inline Quat axis_angle(double x, double y, double z, double a) { Quat q; q.set_from_axis_angle(Vec3{x, y, z}, a); return q; }
inline double sign(double v) { return v > 0 ? 1 : v < 0 ? -1 : v; }
/// Starting height (transporter.ts): set down on the highest ground under it, so no wheel starts buried.
template <class Terrain>
inline double spawn_y(const Terrain& T, const Spec& S, double x, double z, double yaw) {
    double h = -std::numeric_limits<double>::infinity();
    const double fx = js::sin(yaw), fz = js::cos(yaw);
    for (int d = -14; d <= 7; d += 1) h = three::jmax(h, T.height_at(x + fx * d, z + fz * d));
    return h + S.axle_y + 0.12;
}
}  // namespace transporter_detail

class Transporter : public Chassis {
    friend struct TransporterProbe;  // tests/transporter_tests.cpp reads the private state the browser's reference writes out

public:
    struct Contact {
        Vec3 local;
        double r = 0, comp = 0;
        std::optional<double> comp_prev;
        double comp_rate = 0, n = 0;
    };

    TransporterRig& rig;
    const transporter_detail::Spec& spec;
    DirtBody trailer = DIRT_NONE;
    /// Ramp angles from upright (rad); let down (K) or put up (I).
    std::array<double, 2> ramps{0, 0};
    bool ramps_down = false;
    /// Machines (bodies) on the deck.
    std::vector<DirtBody> carried;
    /// The trailer's pose as the visuals last read it.
    Mat4 trailer_world;

    Transporter(sim::World& world, TransporterRig& r, double x, double z, double yaw = 0)
        : Chassis(world, transporter_detail::chassis_spec(transporter_detail::TL60), transporter_detail::TL60.kingpin_x, x,
                  transporter_detail::spawn_y(world.terrain(), transporter_detail::TL60, x, z, yaw), z, yaw),
          rig(r), spec(transporter_detail::TL60) {
        using namespace transporter_detail;
        const Spec& S = spec;
        const double Y = S.axle_y;
        const double y0 = pose_[1];
        const uint32_t vg = groups::vehicle;
        auto box = [&](DirtBody b, double hx, double hy, double hz, double px, double py, double pz, const Quat& q, double mass, float friction,
                       uint32_t grp) {
            DirtColliderDesc c{DIRT_SHAPE_CUBOID, {float(hx), float(hy), float(hz)}, {float(px), float(py), float(pz)},
                               {float(q.x), float(q.y), float(q.z), float(q.w)}, 1, friction, 0, DIRT_MASS_GIVEN, float(mass), 1, grp, nullptr, 0, 0};
            return must(phys_.add_collider(b, c));
        };
        const Quat I{0, 0, 0, 1};
        // The tractor: frame and running gear low, the cab over the front axles, the gear behind it.
        box(body, 1.15, 0.28, 3.6, 0, 0.78 - Y, 1.8, I, S.tractor.frame, 0.5f, vg);
        box(body, 1.3, 0.75, 0.85, 0, 1.9 - Y, 6.0, I, S.tractor.front, 0.5f, vg);
        box(body, 1.25, 0.6, 2.6, 0, 1.75 - Y, 2.4, I, S.tractor.gear, 0.5f, vg);
        add_wheels(r.wheels);

        // The trailer: built in the tractor's frame, where the tractor is.
        DirtBodyDesc td{DIRT_BODY_DYNAMIC, {float(x), float(y0), float(z)}, {float(pose_[3]), float(pose_[4]), float(pose_[5]), float(pose_[6])},
                        {0, 0, 0}, {0, 0, 0}, 0.03f, 0.4f, 0, 0};
        trailer = must(phys_.add_body(td));
        const auto& D = S.deck;
        const auto& T = S.trailer;
        const double dy = D.y - Y, len = D.z_front - D.z_back;
        // Its frame (meets the ground if it bottoms) carries the mass; the deck's top is ground to the machines.
        box(trailer, 1.3, 0.16, len / 2, 0, dy - 0.25, (D.z_front + D.z_back) / 2, I, T.frame, 0.5f, vg);
        box(trailer, D.half_w + 0.05, 0.05, len / 2, 0, dy - 0.05, (D.z_front + D.z_back) / 2, I, 400, 0.9f, groups::deck);
        // The running gear's mass, low over the axles.
        double az_min = std::numeric_limits<double>::infinity(), az_max = -std::numeric_limits<double>::infinity();
        for (const auto& a : r.axles) { az_min = three::jmin(az_min, a.z); az_max = three::jmax(az_max, a.z); }
        bogie_z_ = (az_min + az_max) / 2;
        box(trailer, 1.0, 0.15, (az_max - az_min) / 2, 0, r.axles[0].y + 0.1, bogie_z_, I, T.axles, 0.5f, 0);
        // The tail, sloping from the deck's end down to the ramps' hinges.
        {
            const double ax = D.z_back, ay = dy, bx = S.ramp.z + S.ramp.thick * 0.4, by = S.ramp.y - Y + S.ramp.thick;
            const double dx = ax - bx, dyy = ay - by, ang = js::atan2(dyy, dx);
            const double dl = std::sqrt(dx * dx + dyy * dyy);
            box(trailer, D.half_w, 0.05, dl / 2 + 0.05, 0, (ay + by) / 2 - 0.05, (ax + bx) / 2, axis_angle(1, 0, 0, ang), 150, 0.9f, groups::deck);
        }
        // The ramps (their pose is set each step).
        for (double side : {1.0, -1.0})
            ramp_colliders_.push_back(box(trailer, S.ramp.half_w + 0.04, S.ramp.length / 2, S.ramp.thick / 2, side * S.ramp.x, 0, 0, I, 300, 0.9f, groups::deck));
        // Its tyres.
        for (const auto& a : r.axles)
            for (double side : {1.0, -1.0}) {
                Contact c;
                c.local = Vec3{side * TRAILER.x, a.y, a.z};
                c.r = a.r;
                contacts_.push_back(c);
            }
        // The drawbar's eye on the hitch: held fore and aft and sideways, free up and down (see DRAWBAR).
        hitch_t_ = Vec3{S.hitch[0], S.hitch[1] - Y, S.hitch[2]};
        hitch_r_ = hitch_t_;
        DirtJointDesc j{2, {float(hitch_t_.x), float(hitch_t_.y), float(hitch_t_.z)}, {float(hitch_r_.x), float(hitch_r_.y), float(hitch_r_.z)},
                        {1, 0, 0}, 0, 1 | 4, 0};
        joint_ = must(phys_.add_joint(j, body, trailer, true));
        update_ramp_colliders();
        update_visual();
    }

    Rig& model() override { return rig.rig; }
    /// Deck load (t), the deck's rating (t), tonnes hauled.
    double load() {
        double m = 0;
        for (DirtBody b : carried) m += body_mass(b);
        return m / 1000;
    }
    double bucket_capacity() const { return spec.rating; }
    double moved() const { return hauled_; }
    double total_mass() { return body_mass(body) + body_mass(trailer); }

    void step(double dt, const Input& in) override {
        using namespace transporter_detail;
        must(read_body());
        must(phys_.wake_up(std::span(&trailer, 1), true));
        steer_step(dt, in);
        if (in.boom < -0.3) ramps_down = true;
        if (in.boom > 0.3) ramps_down = false;
        for (int i = 0; i < 2; ++i) {
            const double target = ramps_down ? ramp_ground(i) : 0;
            const auto a = actuate(ramps[size_t(i)], ramp_vel_[size_t(i)], target, RAMP.speed, RAMP.accel, dt, 0, RAMP.max);
            ramps[size_t(i)] = a[0];
            ramp_vel_[size_t(i)] = a[1];
        }
        update_ramp_colliders();
        sync_visual();
        update_wheel_colliders();
        tyres(dt, in);
        trailer_tyres(dt);
        drawbar(dt);
        count_haul();
    }

    /// Which of these bodies stand on the deck (in its outline, at its height): they ride with it, and count as its load.
    void update_carried(std::span<const DirtBody> bodies) {
        const auto& S = spec;
        const auto& D = S.deck;
        const double Y = S.axle_y;
        const auto tp = trailer_pose();
        const Quat inv = Quat{tp[3], tp[4], tp[5], tp[6]}.invert();
        carried.clear();
        for (DirtBody b : bodies) {
            if (b == body || b == trailer) continue;
            float p[7];
            must(phys_.read_poses(std::span(&b, 1), p));
            Vec3 v{p[0] - tp[0], p[1] - tp[1], p[2] - tp[2]};
            v.apply_quaternion(inv);
            if (std::fabs(v.x) < D.half_w + 0.4 && v.z < D.z_front + 0.6 && v.z > S.ramp.z - 0.6 && v.y > D.y - Y - 0.4 && v.y < D.y - Y + 4)
                carried.push_back(b);
        }
    }

    /// After the tractor has been put back on its wheels (reset): the trailer behind it, in line.
    void bring_trailer() {
        must(read_body());
        const float pose[7] = {float(pose_[0]), float(pose_[1]), float(pose_[2]), float(pose_[3]), float(pose_[4]), float(pose_[5]), float(pose_[6])};
        must(phys_.set_poses(std::span(&trailer, 1), pose, true));
        const float zero[6] = {0, 0, 0, 0, 0, 0};
        must(phys_.set_velocities(std::span(&trailer, 1), zero, true));
    }

    void reset_contacts() {
        Chassis::reset_contacts();
        for (auto& c : contacts_) { c.comp_prev.reset(); c.comp_rate = 0; }
        jt_ = 0;
        jl_ = 0;
    }

    void state(StateIo& io) override {
        Chassis::state(io);
        io(ramps, ramp_vel_, ramps_down);
        io.tally(hauled_);
    }
    std::vector<DirtBody> moving_bodies() const override { return {body, trailer}; }
    void restored() override {
        update_visual();
        update_wheel_colliders();
        update_ramp_colliders();
        const auto t = trailer_pose();
        last_trailer_ = {t[0], t[1], t[2]};
    }

    void update_visual() override {
        (void)read_body();
        sync_visual();
        wheel_visuals(rig.rig);
        rig.sync_wheels();
        rig.rig.update_world(&root);
        const auto tp = trailer_pose();
        trailer_world.compose(Vec3{tp[0], tp[1], tp[2]}, Quat{tp[3], tp[4], tp[5], tp[6]}, Vec3{1, 1, 1});
        rig.trailer.update_world(&trailer_world);
    }

private:
    double body_mass(DirtBody b) { return must(phys_.read_mass_props(b))[0]; }
    std::array<double, 7> trailer_pose() {
        float p[7];
        must(phys_.read_poses(std::span(&trailer, 1), p));
        return {p[0], p[1], p[2], p[3], p[4], p[5], p[6]};
    }
    Vec3 vel_at(DirtBody b, const Vec3& p) {
        const float in[3] = {float(p.x), float(p.y), float(p.z)};
        float out[3];
        must(phys_.velocity_at_points(b, in, out));
        return Vec3{out[0], out[1], out[2]};
    }

    /// Where a lowered ramp comes to rest: its tip on the ground (rad from upright).
    double ramp_ground(int i) {
        using namespace transporter_detail;
        const auto& S = spec;
        const double Y = S.axle_y;
        const auto t = trailer_pose();
        const Quat q{t[3], t[4], t[5], t[6]};
        const double side = i == 0 ? 1 : -1, L = S.ramp.length, th = S.ramp.thick;
        auto gap = [&](double a) {
            // The ramp's tip, its tread face, in the trailer's frame then the world.
            Vec3 p{side * S.ramp.x, S.ramp.y - Y + L * js::cos(a) + th * js::sin(a), S.ramp.z - L * js::sin(a) + th * js::cos(a)};
            p.apply_quaternion(q).add(Vec3{t[0], t[1], t[2]});
            // The ground under the tip, or a bridge, or another deck: whatever the machines stand on.
            const float ray[7] = {float(p.x), float(p.y + 3), float(p.z), 0, -1, 0, 8};
            float toi = -1;
            must(phys_.cast_rays_filtered(ray, true, groups::ground_query, trailer, std::span(&toi, 1)));
            return toi >= 0 ? double(toi) - 3 : 5;
        };
        double lo = 60 * DEG, hi = RAMP.max;
        if (gap(hi) > 0) return hi;  // hanging over a drop: all the way down
        if (gap(lo) < 0) return lo;
        for (int k = 0; k < 12; ++k) {
            const double m = (lo + hi) / 2;
            if (gap(m) > 0) lo = m;
            else hi = m;
        }
        return lo;
    }

    void update_ramp_colliders() {
        using namespace transporter_detail;
        const auto& S = spec;
        const double Y = S.axle_y, L = S.ramp.length, th = S.ramp.thick;
        for (int i = 0; i < 2; ++i) {
            const double a = ramps[size_t(i)];
            if (std::fabs(a - ramp_at_[size_t(i)]) < 0.002) continue;
            ramp_at_[size_t(i)] = a;
            const double side = i == 0 ? 1 : -1;
            // The board's middle: up along it half its length and in half its thickness from the hinge.
            const double y = L / 2, z = th / 2;
            const float t[3] = {float(side * S.ramp.x), float(S.ramp.y - Y + y * js::cos(a) + z * js::sin(a)),
                                float(S.ramp.z - y * js::sin(a) + z * js::cos(a))};
            const Quat q = axis_angle(1, 0, 0, -a);
            const float qf[4] = {float(q.x), float(q.y), float(q.z), float(q.w)};
            must(phys_.set_collider_local(ramp_colliders_[size_t(i)], t, nullptr));
            must(phys_.set_collider_local(ramp_colliders_[size_t(i)], nullptr, qf));
        }
    }

    /// The trailer on its twelve twin-tyre pairs: each a spring on a ray to the ground (or whatever it stands on).
    /// Grip acts on the bogie as a whole, at its middle, as one self-steering axle would.
    void trailer_tyres(double dt) {
        using namespace transporter_detail;
        const auto t = trailer_pose();
        const Vec3 pos{t[0], t[1], t[2]};
        const Quat rot{t[3], t[4], t[5], t[6]};
        Vec3 up{0, 1, 0}, fwd{0, 0, 1}, right{-1, 0, 0};
        up.apply_quaternion(rot);
        fwd.apply_quaternion(rot);
        right.apply_quaternion(rot);
        const Vec3 down{-up.x, -up.y, -up.z};
        struct Pt { Vec3 p; double n; DirtCollider prop; };
        std::vector<Pt> pts;
        double N = 0;
        const size_t nc = contacts_.size();
        std::vector<float> rays(nc * 7), toi(nc);
        std::vector<DirtCollider> hit_c(nc);
        std::vector<Vec3> origins(nc);
        std::vector<double> lens(nc);
        for (size_t k = 0; k < nc; ++k) {
            const Contact& c = contacts_[k];
            Vec3 centre = c.local;
            centre.apply_quaternion(rot).add(pos);
            Vec3 origin = centre;
            origin.add_scaled(up, TRAILER.ray_up);
            origins[k] = origin;
            lens[k] = TRAILER.ray_up + c.r + TRAILER.ray_extra;
            const float ray[7] = {float(origin.x), float(origin.y), float(origin.z), float(down.x), float(down.y), float(down.z), float(lens[k])};
            std::copy_n(ray, 7, rays.begin() + ptrdiff_t(k * 7));
        }
        must(phys_.cast_rays_filtered(rays, true, groups::ground_query, trailer, toi, hit_c));
        for (size_t k = 0; k < nc; ++k) {
            Contact& c = contacts_[k];
            const bool hit = toi[k] >= 0;
            const double dist = hit ? double(toi[k]) : lens[k];
            c.comp = TRAILER.ray_up + c.r - dist;
            const double raw = hit && c.comp_prev ? (c.comp - *c.comp_prev) / dt : 0;
            c.comp_rate += (raw - c.comp_rate) * 0.35;
            if (hit) c.comp_prev = c.comp;
            else c.comp_prev.reset();
            c.n = hit && c.comp > 0 ? three::jmax(0, TRAILER.k * c.comp + TRAILER.c * c.comp_rate) : 0;
            if (c.n <= 0) continue;
            N += c.n;
            Vec3 p = origins[k];
            p.add_scaled(down, dist);
            pts.push_back({p, c.n, hit ? hit_c[k] : DIRT_NONE});
        }
        // The bogie's middle: its speed along and across.
        Vec3 mid{0, contacts_[0].local.y - contacts_[0].r, bogie_z_};
        mid.apply_quaternion(rot).add(pos);
        const Vec3 vel = vel_at(trailer, mid);
        const double vf = vel.dot(fwd), vl = vel.dot(right);
        double fl = 0, ft = 0;
        if (N > 0) {
            const double fmax = N * TRAILER.mu;
            // Across: the carcass takes up the side slip and relaxes as it rolls (see chassis.ts).
            constexpr int SUB = 8;
            const double h = dt / SUB;
            for (int s = 0; s < SUB; ++s) {
                jt_ += (-vl - (std::fabs(vf) * jt_) / RELAX) * h;
                const double m = std::fabs(jt_) / KT;
                if (m > SAT) jt_ *= SAT / m;
                ft += (fmax * (1 - js::exp(-three::jmin(m, SAT))) * sign(jt_) + (m < SAT ? ((0.1 * fmax) / KT) * -vl : 0)) / SUB;
            }
            ft = three::clamp(ft, -fmax, fmax);
            // The game's: the bogie follows the drawbar without skating (planted.hpp).
            if (planted) ft = three::clamp(-(vl - 0.625 * 9.81 * dt * right.y) * contact_mass(BodyInertia::read(phys_, trailer), mid, right) / dt, -1.25 * fmax, 1.25 * fmax);
            // Along: rolling resistance, and the brakes with the tractor's (holding it still once stopped).
            fl = -TRAILER.roll * N * js::tanh(vf / 0.05);
            const double bmax = three::jmin(fmax, brake_pedal_ * TRAILER.brake);
            if (bmax > 0) {
                jl_ = three::clamp(jl_ + vf * dt, -bmax / TRAILER.hold, bmax / TRAILER.hold);
                fl += three::clamp(-TRAILER.stiffness * vf - TRAILER.hold * jl_, -bmax, bmax);
            } else jl_ = 0;
            if (planted && brake_pedal_ > 0.5 && std::fabs(vf) < 0.3)  // stopped, it does not drag the tractor along
                fl = three::clamp(-(vf - 0.625 * 9.81 * dt * fwd.y) * contact_mass(BodyInertia::read(phys_, trailer), mid, fwd) / dt, -fmax, fmax);
        } else {
            jt_ = 0;
            jl_ = 0;
        }
        const bool moving = std::fabs(vf) > 0.05;
        for (const auto& c : pts) {
            const double k = c.n / three::jmax(1, N);
            Vec3 f = up;
            f.multiply_scalar(c.n).add_scaled(fwd, fl * k).add_scaled(right, ft * k);
            press_prop(phys_, c.prop, f, c.p);
            f.multiply_scalar(dt);
            const float imp[6] = {float(f.x), float(f.y), float(f.z), float(c.p.x), float(c.p.y), float(c.p.z)};
            must(phys_.apply_impulses(std::span(&trailer, 1), imp, true));
            if (moving && !on_deck(phys_, c.prop)) {
                terrain_.trample(c.p.x, c.p.z);
                machines::tyre_ground(terrain_, traces, tyre_key(trailer, size_t(&c - pts.data())), c.p, fwd, TRAILER.width, contacts_[0].r, c.n, dt);
            }
        }
        axle_spin_ += (vf * dt) / contacts_[0].r;
    }

    /// The drawbar's end rides on the hitch: a stiff spring up and down between them.
    void drawbar(double dt) {
        using namespace transporter_detail;
        const auto t = trailer_pose();
        Vec3 pa = hitch_t_;
        pa.apply_quaternion(rotation()).add(Vec3{pose_[0], pose_[1], pose_[2]});
        Vec3 pb = hitch_r_;
        pb.apply_quaternion(Quat{t[3], t[4], t[5], t[6]}).add(Vec3{t[0], t[1], t[2]});
        const Vec3 va = vel_at(body, pa), vb = vel_at(trailer, pb);
        const double f = DRAWBAR.k * (pa.y - pb.y) + DRAWBAR.c * (va.y - vb.y);
        const float ib[6] = {0, float(f * dt), 0, float(pb.x), float(pb.y), float(pb.z)};
        must(phys_.apply_impulses(std::span(&trailer, 1), ib, true));
        const float ia[6] = {0, float(-f * dt), 0, float(pa.x), float(pa.y), float(pa.z)};
        must(phys_.apply_impulses(std::span(&body, 1), ia, true));
    }

    /// Loads that ride far enough count as hauled (t) when they come off.
    void count_haul() {
        using namespace transporter_detail;
        const auto t = trailer_pose();
        const double step = js::hypot({t[0] - last_trailer_[0], t[2] - last_trailer_[2]});
        last_trailer_ = {t[0], t[1], t[2]};
        for (DirtBody b : carried) {
            auto it = std::find_if(rode_.begin(), rode_.end(), [&](const auto& e) { return e.first == b; });
            const double add = step < 1 ? step : 0;
            if (it == rode_.end()) rode_.emplace_back(b, 0 + add);
            else it->second = it->second + add;
        }
        for (auto it = rode_.begin(); it != rode_.end();) {
            if (std::find(carried.begin(), carried.end(), it->first) != carried.end()) { ++it; continue; }
            if (it->second >= HAUL) {
                auto mp = phys_.read_mass_props(it->first);
                if (mp) hauled_ += double((*mp)[0]) / 1000;
            }
            it = rode_.erase(it);
        }
    }

    void sync_visual() {
        sync_root();
        for (size_t i = 0; i < wheels.size() && i < rig.wheels.size(); ++i)
            if (wheels[i].front && rig.wheels[i].steer >= 0) rig.rig.set_rotation_y(rig.wheels[i].steer, wheel_angle(wheels[i]));
        rig.pose(ramps[0], ramps[1], axle_spin_);
    }

    Vec3 hitch_t_, hitch_r_;
    std::vector<Contact> contacts_;
    double jt_ = 0, jl_ = 0, bogie_z_ = 0, axle_spin_ = 0;
    std::array<double, 2> ramp_vel_{0, 0}, ramp_at_{-1, -1};
    std::vector<DirtCollider> ramp_colliders_;
    std::vector<std::pair<DirtBody, double>> rode_;
    double hauled_ = 0;
    std::array<double, 3> last_trailer_{0, 0, 0};
    DirtJoint joint_ = DIRT_NONE;
};

}  // namespace machines
