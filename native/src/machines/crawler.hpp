// A machine on two crawler tracks (src/crawler.ts: the dozers, later the recovery crane), ported step for step:
// its body with the track frames' solids, and the tracks' contacts with the ground and their drive. Each track
// is a hydraulic belt gripping through soil shear (Janosi-Hanamoto), with contacts along the bottom run (the
// ground felt over a shoe's footprint from the height grid) and round the idler and sprocket, driven with the
// engine's power: under a heavy pull it slows and, past what the ground holds, spins. The tracks press ruts,
// scuff up loose fill when they spin, and shove aside fill that slumps into their way; the belly ploughs aside
// what it would otherwise sit on; the machine is held from hopping (`steady`).
//
// Not here yet (as in the browser, they come from other systems the native world does not have yet): pressing
// loads into props, track prints (drawing). Decks under the tracks (a transporter's) are felt through a ray.
#pragma once

#include "machines/machine.hpp"
#include "machines/tracks.hpp"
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

namespace crawler_detail {
constexpr double PI = 3.141592653589793, DEG = PI / 180;
constexpr double SUSP_K_PER_KG = 12, SUSP_C_PER_KG = 1.5, RAY_LEN = 0.95;
/// A shoe's footprint as felt under the bottom run: points (along, across) and weights.
constexpr double FOOT[5][3] = {{0, 0, 0.36}, {1, 0, 0.16}, {-1, 0, 0.16}, {0, 1, 0.16}, {0, -1, 0.16}};
constexpr double ARC_CONTACTS[3] = {35, 60, 82};
constexpr double ARC_STIFF = 3, ARC_LATERAL = 0.15, SHEAR_SAT = 4, SINK_PRESSURE = 80000;
struct Soil { double c, tan_phi, K, dig; };
constexpr Soil COMPACT{16000, 0.8, 0.02, 0.02}, LOOSE{5000, 0.72, 0.03, 0.06}, ROCK{0, 0.7, 0.01, 0};
}  // namespace crawler_detail

/// Where a crawler's tracks are (machine frame: +Z forward, +X left; the origin `ride` above the tracks' bottom).
struct TrackLayout {
    double ride, half_span, shoe_w;
    struct Wheel { double y, z, r; };
    Wheel idler, sprocket;
};
/// Travel per track: top speed (m/s), turning speed (m/s each way), pull at a crawl (N), power at the sprocket (W).
struct TrackDrive { double max_speed, turn_speed, motor_force, power; };

class Crawler : public Machine {
public:
    using Terrain = sim::World::Terrain;
    double total_mass = 0;
    std::array<double, 2> slip{0, 0}, belt{0, 0}, belt_travel{0, 0};

    std::array<double, 3> translation() const override { return {pose_[0], pose_[1], pose_[2]}; }
    Quat rotation() const { return Quat{pose_[3], pose_[4], pose_[5], pose_[6]}; }
    double speed() const override { return js::hypot({vel_[0], vel_[2]}); }
    double top_speed() const { return travel_.max_speed; }
    double pull() const { return travel_load_.pull; }  // of its weight, what the tracks pull now (with feels_)

    /// The body, with the track frames' solids (`frame_mass` between them) and the tracks' contacts. `mass` is
    /// the whole machine's: the subclass adds its own solids to make it up.
    Crawler(sim::World& world, const TrackLayout& D, const TrackDrive& travel, double mass, double frame_mass, double x, double z,
            double yaw, uint32_t groups = groups::crawler)
        : world_(world), phys_(world.physics()), terrain_(world.terrain()), D_(D), r_(4242) {
        using namespace crawler_detail;
        total_mass = mass;
        travel_ = {travel.max_speed, travel.turn_speed, travel.motor_force, travel.power, 0.8, 3.5, travel.motor_force * 1.6, mass * 28,
                   mass * 19, mass * 0.08, 0.035, 1.0};
        susp_k_ = mass * SUSP_K_PER_KG;
        susp_c_ = mass * SUSP_C_PER_KG;
        const double y = terrain_.height_at(x, z) + D.ride + 0.25;
        Quat q;
        q.set_from_axis_angle(Vec3{0, 1, 0}, yaw);
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)},
                       {0, 0, 0}, {0, 0, 0}, 0.05f, 1.5f, 0, 0};
        body = must(phys_.add_body(d));
        const double frame_r = 0.3, frame_y = -D.ride + 0.36 + frame_r;
        const double frame_half = (D.idler.z - D.sprocket.z) / 2 - 0.25, frame_z = (D.idler.z + D.sprocket.z) / 2;
        const float s2 = float(0.7071067811865476);
        for (double side : {-1.0, 1.0}) {
            DirtColliderDesc c{DIRT_SHAPE_CAPSULE, {float(frame_half), float(frame_r), 0}, {float(side * D.half_span), float(frame_y), float(frame_z)},
                               {s2, 0, 0, s2}, 1, 0.05f, 0, DIRT_MASS_GIVEN, float(frame_mass / 2), 1, groups, nullptr, 0, 0};
            frames_.push_back(must(phys_.add_collider(body, c)));
        }
        // Track contacts along the bottom run, and round the idler's front and the sprocket's back.
        const auto I = D.idler, SP = D.sprocket;
        constexpr int NB = 9;
        const double z0 = SP.z + 0.2, z1 = I.z - 0.2;
        seg_len_ = (z1 - z0) / (NB - 1);
        for (double side : {-1.0, 1.0}) {
            for (int k = 0; k < NB; ++k)
                contacts_.push_back({Vec3{side * D.half_span, 0, z0 + (k * (z1 - z0)) / (NB - 1)}, Vec3{0, -1, 0}, Vec3{0, 0, 1}, true, int(side), 0, 0, std::nullopt, 0});
            for (int wi = 0; wi < 2; ++wi) {
                const auto& w = wi == 0 ? I : SP;
                const double front = wi == 0 ? 1 : -1;
                for (double deg : ARC_CONTACTS) {
                    const double a = deg * DEG;
                    const Vec3 dir{0, -js::cos(a), front * js::sin(a)};
                    Vec3 surf{side * D.half_span, w.y, w.z};
                    surf.add_scaled(dir, w.r + 0.05);
                    const Vec3 tan{0, front * js::sin(a), js::cos(a)};
                    surf.add_scaled(dir, -D.ride);
                    contacts_.push_back({surf, dir, tan, false, int(side), 0, 0, std::nullopt, 0});
                }
            }
        }
    }

    /// The native game's ride (off in the parity tests, which keep the browser's):
    /// - the track frames meet machines, props and decks but not the ground, so the tracks alone carry the
    ///   machine. With the frames on the ground, a crawler that has pressed its own ruts or sunk into fill comes
    ///   to rest on them; the tracks go light, lose their grip and spin, and the body rocks on the frames;
    /// - with no steering, the tracks hold the heading (as an operator does, and as modern travel controls do), so
    ///   pass after pass stays in the cut instead of wandering onto the spill beside it;
    /// - the tracks crush loose fill under them flat at once rather than riding up on it;
    /// - the hull does not rub on the walls of the pit it dug (nor on the ground's colliders, which lag the digging)
    ///   while the machine stands on its tracks; once tipped over, its solids meet the ground again;
    /// - it is planted (`plant`): its weight holds it against sliding sideways and swinging round, and it leans
    ///   with the ground under the whole of its tracks, slowly, not with each lump;
    /// - it turns slower and gathers its turning speed gradually.
    void game_ride() {
        game_ride_ = true;
        travel_.turn_speed *= TURN_SHARE;
        off_ground(true);
    }

    /// Forget remembered contacts and drive state (after a teleport, or waking up).
    void reset_tracks() {
        for (auto& c : contacts_) { c.prev.reset(); c.jl = 0; c.jt = 0; }
        belt = {0, 0};
        belt_cmd_ = {0, 0};
        belt_hold_ = {0, 0};
        travel_load_.pull = 0;
    }

protected:
    static constexpr double TURN_SHARE = 0.75, LEAN_TIME = 0.3, LEAN_RATE = 0.35;
    /// Whether the solids leave the ground to the tracks.
    void off_ground(bool on) {
        if (on == off_ground_) return;
        off_ground_ = on;
        for (DirtCollider c : frames_) must(phys_.set_collider_groups(c, on ? groups::crawler_no_ground : groups::crawler));
    }
    friend struct CrawlerProbe;  // tests read the state the browser's reference writes out
    struct Contact {
        Vec3 local, dir, tan;
        bool bottom;
        int side;
        double jl = 0, jt = 0;
        std::optional<Vec3> prev;
        double n = 0;
    };
    struct Travel {
        double max_speed, turn_speed, motor_force, power, ramp, decel, brake_force, stiffness, hold, belt_mass, internal, lateral;
    };

    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("crawler: " + r.error().message);
        if constexpr (!std::is_void_v<T>) return std::move(*r);
    }

    /// The body's pose and velocities as Rapier has them now.
    dirt::Result<> read_body() {
        float p[7];
        if (auto r = phys_.read_poses(std::span(&body, 1), p); !r) return r;
        for (int k = 0; k < 7; ++k) pose_[k] = p[k];
        return read_vel();
    }
    dirt::Result<> read_vel() {
        float v[6];
        if (auto r = phys_.read_velocities(std::span(&body, 1), v); !r) return r;
        for (int k = 0; k < 6; ++k) vel_[k] = v[k];
        return {};
    }
    /// An impulse on the body at a world point, applied now (applyImpulseAtPoint, waking it).
    void impulse(double fx, double fy, double fz, const Vec3& at) {
        const float d[6] = {float(fx), float(fy), float(fz), float(at.x), float(at.y), float(at.z)};
        must(phys_.apply_impulses(std::span(&body, 1), d, true));
    }

    /// How far ahead of the idler the tracks clear slumped fill from their way, going forwards (m).
    virtual double front_reach() const { return 1.2; }

    void tracks(double dt, const Input& in);

    sim::World& world_;
    dirt::Physics& phys_;
    Terrain& terrain_;
    TrackLayout D_;
    Travel travel_{};
    double susp_k_ = 0, susp_c_ = 0, seg_len_ = 0.4;
    std::vector<Contact> contacts_;
    std::vector<DirtCollider> frames_;
    bool game_ride_ = false;
    std::optional<double> heading_;
    bool off_ground_ = false;
    std::optional<Vec3> lean_;  // the ground's normal under the tracks, eased (plant)
    std::array<double, 2> belt_cmd_{0, 0}, belt_target_{0, 0}, pl_{0, 0}, belt_hold_{0, 0};
    bool feels_ = false;  // its speed gives to slopes, soft ground and water (tracks.hpp TravelLoad; not in the browser)
    TravelLoad travel_load_;
    double turn_ease_ = 1, belly_w_ = 0.62, belly_y_ = -0.15;
    std::array<double, 5> belly_z_{-1.6, -0.8, 0, 0.8, 1.6};
    sim::grain::Rng r_;
    double pose_[7] = {0, 0, 0, 0, 0, 0, 1};
    double vel_[6] = {0, 0, 0, 0, 0, 0};

private:
    struct Ground { crawler_detail::Soil s; double loose; };
    size_t cell(double x, double z) const {
        return terrain_.index(int(js::round(Terrain::to_grid(x))), int(js::round(Terrain::to_grid(z))));
    }
    Ground ground_at(const Vec3& p) const {
        using namespace crawler_detail;
        if (!Terrain::in_bounds(p.x, p.z, 1)) return {COMPACT, 0};
        const size_t i = cell(p.x, p.z);
        const double loose = terrain_.loose(i), soil = terrain_.soil(i);
        if (loose + soil < 0.03) return {ROCK, loose};
        if (loose > 0.12) return {LOOSE, loose};
        return {COMPACT, loose};
    }
    double ground_ray(const Vec3& o, const Vec3& d, const Vec3& fwd, const Vec3& right, bool bottom) const;
    void clear_track_paths(const Vec3& pos, const Quat& rot, const Vec3& fwd, const Vec3& right, const Vec3& up, double dt);
    void steady(const Vec3& up);
    void plant(const Vec3& up, const Vec3& fwd, const Vec3& right, const Vec3& ground_up, double load, bool parked, double dt, const Vec3& under);
    void belly(const Vec3& pos, const Quat& rot, const Vec3& fwd, const Vec3& right, const Vec3& up);
    void work_ground(const Vec3& p, const Ground& g, double slip_speed, double slip_dir, const Vec3& fwd, const Vec3& right,
                     double normal, double area, double dt);
};

inline void Crawler::tracks(double dt, const Input& in) {
    using namespace crawler_detail;
    const bool travelling = std::fabs(in.throttle) > 0.02 || std::fabs(in.steer) > 0.02;
    std::array<double, 2> target = belt_targets(feels_ ? travel_load_.limited(in) : in, travel_.max_speed, travel_.turn_speed, belt_target_);
    if (game_ride_) {
        // Hold the heading the machine had when the steering was let go: its error and the yaw rate trim the belts.
        Vec3 u{0, 1, 0}, f{0, 0, 1};
        u.apply_quaternion(rotation());
        f.apply_quaternion(rotation());
        const double yaw = js::atan2(f.x, f.z);
        if (std::fabs(in.steer) > 0.02 || u.y < 0.7) heading_.reset();
        else if (!heading_) heading_ = yaw;
        if (heading_ && std::fabs(in.throttle) > 0.02) {
            double err = *heading_ - yaw;
            while (err > 3.141592653589793) err -= 6.283185307179586;
            while (err < -3.141592653589793) err += 6.283185307179586;
            if (std::fabs(err) > 0.6) heading_ = yaw, err = 0;  // knocked far round: take the new heading
            const double yaw_rate = vel_[3] * u.x + vel_[4] * u.y + vel_[5] * u.z;
            const double lim = 0.35 * travel_.max_speed;
            const double turn = three::clamp(3.0 * err - D_.half_span * 2.5 * yaw_rate, -lim, lim);
            target[0] -= turn;
            target[1] += turn;
        }
    }
    ramp_belts(target, belt_cmd_, belt, travel_.ramp, travel_.decel, dt);
    const Vec3 pos{pose_[0], pose_[1], pose_[2]};
    const Quat rot = rotation();
    Vec3 up{0, 1, 0}, fwd{0, 0, 1}, right{-1, 0, 0};
    up.apply_quaternion(rot);
    fwd.apply_quaternion(rot);
    right.apply_quaternion(rot);
    const double area = D_.shoe_w * seg_len_;

    struct St {
        Contact* ct;
        Vec3 point, dir, tan;
        DirtCollider prop = DIRT_NONE;
        double normal = 0, vf = 0, vl = 0, fmax = 0, K = 0;
        Ground soil;
        double fl = 0, ft = 0;
    };
    std::vector<St> st(contacts_.size());
    double fit[7] = {0, 0, 0, 0, 0, 0, 0}, load = 0;
    for (size_t i = 0; i < contacts_.size(); ++i) {
        Contact& ct = contacts_[i];
        St& s = st[i];
        Vec3 origin = ct.local;
        origin.apply_quaternion(rot).add(pos);
        Vec3 dir = ct.dir, tan = ct.tan;
        dir.apply_quaternion(rot);
        tan.apply_quaternion(rot);
        Vec3 pv;
        if (ct.prev) { pv = origin; pv.sub(*ct.prev).divide_scalar(dt); }
        ct.prev = origin;
        if (game_ride_) {
            // The point's velocity now (the body's, at the point), not over the last step: the springs' damping
            // a step late rocks a light machine on its tracks from one step to the next.
            Vec3 r = origin;
            r.sub(pos);
            pv = Vec3{vel_[0] + vel_[4] * r.z - vel_[5] * r.y, vel_[1] + vel_[5] * r.x - vel_[3] * r.z, vel_[2] + vel_[3] * r.y - vel_[4] * r.x};
        }
        // The ground straight from the height grid (always current: the physics collider only catches up with
        // digging a few times a second); anything heavy standing on it (a deck) through a ray.
        const float ray[7] = {float(origin.x), float(origin.y), float(origin.z), float(dir.x), float(dir.y), float(dir.z), float(RAY_LEN)};
        float prop_toi = -1;
        DirtCollider prop_c = DIRT_NONE;
        must(phys_.cast_rays_heavy(ray, true, groups::prop_query, body, total_mass * 0.1, std::span(&prop_toi, 1), std::span(&prop_c, 1)));
        const bool hit_prop = prop_toi >= 0;
        const double d_ground = ground_ray(origin, dir, fwd, right, ct.bottom);
        const double dist = three::jmin(hit_prop ? double(prop_toi) : RAY_LEN, d_ground);
        const bool hit = dist < RAY_LEN;
        Vec3 point = origin;
        point.add_scaled(dir, dist);
        // Speed over what it stands on (a moving deck carries it).
        if (hit_prop && double(prop_toi) <= d_ground) {
            s.prop = prop_c;
            pv.sub(surface_vel(phys_, prop_c, point));
        }
        const double compression = D_.ride - dist;
        const double k = ct.bottom ? 1 : ARC_STIFF;
        double normal = hit && compression > 0 ? three::jmax(0, k * (susp_k_ * compression + susp_c_ * pv.dot(dir))) : 0;
        // The steep part of the rounds, buried in a heap, pushes nearly level: earth gives way, it does not throw the
        // machine back.
        if (game_ride_ && !ct.bottom && ct.dir.y > -0.7 && !hit_prop) normal = three::jmin(normal, 0.05 * total_mass * 9.81);
        ct.n = normal;
        if (game_ride_ && ct.bottom) {
            // The least-squares plane of the ground under the tracks, in the machine's frame (sums).
            const double gy = ct.local.y - dist, lx = ct.local.x, lz = ct.local.z;
            fit[0] += 1; fit[1] += lz; fit[2] += lz * lz; fit[3] += gy; fit[4] += gy * lz; fit[5] += gy * lx; fit[6] += lx * lx;
        }
        load += normal;
        s.soil = ground_at(point);
        s.ct = &ct;
        s.point = point;
        s.dir = dir;
        s.tan = tan;
        s.normal = normal;
        s.vf = pv.dot(tan);
        s.vl = pv.dot(right);
        s.fmax = s.soil.s.c * area + normal * s.soil.s.tan_phi;
        s.K = s.soil.s.K;
    }

    if (game_ride_ && load > 1.5 * total_mass * 9.81) {
        // Earth slumped over the shoes: they are lifted out of it, not shot out of it (nor shoved back by the rounds).
        const double k = 1.5 * total_mass * 9.81 / load;
        for (auto& c : st) {
            c.normal *= k;
            c.ct->n = c.normal;
            c.fmax = c.soil.s.c * area + c.normal * c.soil.s.tan_phi;
        }
        load *= k;
    }
    constexpr int SUB = 8;
    const double h = dt / SUB;
    std::array<double, 2> side_load{0, 0}, side_drag{0, 0};
    for (const auto& c : st) side_load[c.ct->side > 0 ? 0 : 1] += c.normal;
    if (feels_)
        for (const auto& c : st)
            if (c.normal > 0 && Terrain::in_bounds(c.point.x, c.point.z, 1) && !on_deck(phys_, c.prop)) {
                const size_t i = cell(c.point.x, c.point.z);
                side_drag[c.ct->side > 0 ? 0 : 1] += c.normal * track_drag(terrain_.loose(i), terrain_.soil(i), world_.depth_at(c.point.x, c.point.z));
            }
    double motors = 0;
    for (int sub = 0; sub < SUB; ++sub) {
        std::array<double, 2> ground{0, 0};
        for (auto& c : st) {
            const int si = c.ct->side > 0 ? 0 : 1;
            if (c.normal <= 0) { c.ct->jl = 0; c.ct->jt = 0; continue; }
            const double slip_l = belt[si] - c.vf, slip_t = -c.vl;
            c.ct->jl += slip_l * h;
            c.ct->jt += slip_t * h;
            double m = js::hypot({c.ct->jl, c.ct->jt}) / c.K;
            if (m > SHEAR_SAT) {
                const double kk = SHEAR_SAT / m;
                c.ct->jl *= kk;
                c.ct->jt *= kk;
                m = SHEAR_SAT;
            }
            double fl = 0, ft = 0;
            const double lat = c.ct->bottom ? travel_.lateral * turn_ease_ : ARC_LATERAL;
            if (m > 1e-9) {
                const double mag = c.fmax * (1 - js::exp(-m));
                fl = (mag * (c.ct->jl / c.K)) / m;
                ft = (lat * mag * (c.ct->jt / c.K)) / m;
                if (m < SHEAR_SAT) {
                    const double cd = (0.1 * c.fmax) / c.K;
                    fl += cd * slip_l;
                    ft += lat * cd * slip_t;
                    const double lim = js::hypot({fl, ft / lat}) / c.fmax;
                    if (lim > 1) { fl /= lim; ft /= lim; }
                }
            }
            if (c.ct->bottom) {
                plough(c.normal, slip_l, slip_t, pl_);
                fl += pl_[0];
                ft += pl_[1] * turn_ease_;
            }
            c.fl += fl / SUB;
            c.ft += ft / SUB;
            ground[si] += fl;
        }
        for (int si = 0; si < 2; ++si) {
            const double v = belt[si];
            const double f_max =
                travelling && !(feels_ && (belt_cmd_[si] - v) * v < -0.02) ? three::jmin(travel_.motor_force, travel_.power / three::jmax(std::fabs(v), 0.4)) : travel_.brake_force;
            const double e = belt_cmd_[si] - v;
            belt_hold_[si] = three::clamp(belt_hold_[si] + e * h, -f_max / travel_.hold, f_max / travel_.hold);
            const double motor = three::clamp(travel_.stiffness * e + travel_.hold * belt_hold_[si], -f_max, f_max);
            const double internal = (travel_.internal * side_load[si] + side_drag[si]) * js::tanh(v / 0.05);
            motors += motor / SUB;
            belt[si] += ((motor - internal - ground[si]) / travel_.belt_mass) * h;
        }
    }
    for (int si = 0; si < 2; ++si) belt_travel[si] += belt[si] * dt;
    if (feels_) travel_load_.feel(motors, total_mass * 9.81, dt);

    // The machine pushed (the impulses in the browser's order, in one call), and the ground worked.
    std::array<double, 2> slip_sum{0, 0}, slip_n{0, 0};
    std::array<double, 2> px{0, 0}, pz{0, 0}, pn{0, 0};  // where each track bears, for its print
    std::vector<DirtBody> ib;
    std::vector<float> imp;
    for (auto& c : st) {
        if (c.normal <= 0) continue;
        const int si = c.ct->side > 0 ? 0 : 1;
        Vec3 f = c.dir;
        f.multiply_scalar(-c.normal).add_scaled(c.tan, c.fl).add_scaled(right, c.ft);
        f.multiply_scalar(dt);
        ib.push_back(body);
        for (double v : {f.x, f.y, f.z, c.point.x, c.point.y, c.point.z}) imp.push_back(float(v));
        const double vb = belt[si];
        const double slip_speed = std::fabs(vb - c.vf);
        slip_sum[si] += slip_speed / three::jmax(three::jmax(std::fabs(vb), std::fabs(c.vf)), 0.1);
        slip_n[si]++;
        if (!c.ct->bottom || on_deck(phys_, c.prop)) continue;
        if (std::fabs(c.vf) > 0.05 || std::fabs(vb) > 0.05) {
            terrain_.trample(c.point.x, c.point.z);
            px[si] += c.point.x;
            pz[si] += c.point.z;
            pn[si]++;
            if (c.soil.loose <= 0.06) rut_ground(terrain_, c.point, c.tan, D_.shoe_w, seg_len_, c.normal, dt);
        }
        work_ground(c.point, c.soil, slip_speed, vb - c.vf, fwd, right, c.normal, area, dt);
    }
    if (!ib.empty()) must(phys_.apply_impulses(ib, imp, true));
    for (int si = 0; si < 2; ++si) slip[si] = slip_n[si] != 0 ? three::jmin(1, slip_sum[si] / slip_n[si]) : 0;
    for (int si = 0; si < 2; ++si)
        if (pn[si] != 0) track_print(terrain_, traces, track_key(body, si), px[si] / pn[si], pz[si] / pn[si], D_.shoe_w);
    must(read_vel());  // what the impulses left (the body's velocities change at once in Rapier)
    belly(pos, rot, fwd, right, up);
    clear_track_paths(pos, rot, fwd, right, up, dt);
    if (game_ride_) {
        const double det = fit[0] * fit[2] - fit[1] * fit[1];
        const double along = std::fabs(det) > 1e-9 ? (fit[0] * fit[4] - fit[1] * fit[3]) / det : 0;
        const double across = fit[6] > 1e-9 ? fit[5] / fit[6] : 0;
        Vec3 n{-across, 1, -along};
        n.normalize().apply_quaternion(rot);
        off_ground(up.y > 0.55);
        // Moving with what it stands on (a transporter's deck).
        Bearing b;
        for (const auto& c : st) b.add(phys_, c.normal, 1, c.prop, c.point);
        if (load > 0) b.under.multiply_scalar(1 / load);
        for (int k = 0; k < 3; ++k) vel_[k] -= k == 0 ? b.under.x : k == 1 ? b.under.y : b.under.z;
        plant(up, fwd, right, n, load, !travelling, dt, b.under);
        return;
    }
    if (planted) {
        Bearing b;
        for (const auto& c : st) b.add(phys_, c.normal, 0.72, c.prop, c.point);
        Stance g;
        g.up = up;
        g.fwd = fwd;
        g.right = right;
        g.axle = pos;
        g.mass = total_mass;
        g.tracks = true;
        g.turn = 0.8 * (belt[1] - belt[0]) / (2 * D_.half_span);
        g.turn_accel = 2;
        g.parked = !travelling && std::fabs(belt[0]) + std::fabs(belt[1]) < 0.3;
        stands = Standing{b, g};
        return;
    }
    steady(up);
}

/// The game's ride: the tracks' hold on the ground as speeds put right within what friction can give (the springs
/// and the soil's shear alone let a machine this heavy sway and creep), and the lean eased.
inline void Crawler::plant(const Vec3& up, const Vec3& fwd, const Vec3& right, const Vec3& ground_up, double load, bool parked, double dt, const Vec3& under) {
    const double weight = total_mass * 9.81;
    const double held = three::clamp(load / weight, 0, 1.2);
    if (up.y < 0.55 || held < 0.15) { lean_.reset(); steady(up); return; }
    Vec3 v{vel_[0], vel_[1], vel_[2]}, w{vel_[3], vel_[4], vel_[5]};
    // Sideways: friction (0.9 of the load) stops it, and holds it against the pull of the slope in the step to come.
    const double grip = 0.9 * held * 9.81 * dt, fall = 0.625 * 9.81 * dt;  // (0.625: planted.hpp GIVES)
    v.add_scaled(right, -three::clamp(v.dot(right) - fall * right.y, -grip, grip));
    // Parked: the tracks are locked, it stops and stays.
    if (parked) v.add_scaled(fwd, -three::clamp(v.dot(fwd) - fall * fwd.y, -0.8 * grip, 0.8 * grip));
    // Turning: at the belts' rate, gathered and lost gradually.
    const double yaw = w.dot(up), belts = 0.8 * (belt[1] - belt[0]) / (2 * D_.half_span);
    const double top = three::jmax(std::fabs(belts), 0.8 * travel_.turn_speed / D_.half_span * 0.5) + 0.05;
    const double turned = three::clamp(yaw + three::clamp(belts - yaw, -2.0 * dt, 2.0 * dt), -top, top);
    // Leaning: towards the ground's own lie, eased over a third of a second.
    if (!lean_) lean_ = up;
    lean_->multiply_scalar(js::exp(-dt / LEAN_TIME)).add_scaled(ground_up, 1 - js::exp(-dt / LEAN_TIME)).normalize();
    Vec3 tilt = w;
    tilt.add_scaled(up, -yaw);
    Vec3 want;
    want.cross_vectors(up, *lean_).multiply_scalar(5);
    const double wl = want.length();
    if (wl > LEAN_RATE) want.multiply_scalar(LEAN_RATE / wl);
    const double take = (1 - js::exp(-dt * 15)) * three::jmin(1, held * 1.5);
    tilt.multiply_scalar(1 - take).add_scaled(want, take);
    // Up and down: it follows the slope it drives on; anything quicker upward is a hop.
    const double climb = three::jmax(0, v.dot(fwd) * fwd.y) + 0.35;
    if (v.y > climb) v.y = climb;
    w = tilt;
    w.add_scaled(up, turned);
    v.add(under);
    const float d[6] = {float(v.x), float(v.y), float(v.z), float(w.x), float(w.y), float(w.z)};
    must(phys_.set_velocities(std::span(&body, 1), d, true));
    for (int k = 0; k < 6; ++k) vel_[k] = d[k];
}

inline void Crawler::clear_track_paths(const Vec3& pos, const Quat& rot, const Vec3& fwd, const Vec3& right, const Vec3& up, double dt) {
    Terrain& tr = terrain_;
    if (up.y < 0.7) return;
    const double vf = vel_[0] * fwd.x + vel_[2] * fwd.z;
    if (std::fabs(vf) < 0.05) return;
    const double dir = three::sign(vf);
    const double bottom_y = pos.y - D_.ride * up.y;
    const double z0 = dir > 0 ? D_.idler.z - 0.3 : D_.sprocket.z + 0.3;
    const double reach = dir > 0 ? three::jmax(1.2, front_reach()) : 1.2;
    const double max_vol = (0.4 + 1.2 * std::fabs(vf)) * dt;
    for (double side : {-1.0, 1.0}) {
        for (double a = 0; a <= reach; a += 0.35) {
            Vec3 p{side * D_.half_span, 0, z0 + dir * a};
            p.apply_quaternion(rot).add(pos);
            if (!Terrain::in_bounds(p.x, p.z, 3)) continue;
            const size_t i = cell(p.x, p.z);
            const double loose = tr.loose(i);
            if (loose < 0.05) continue;
            const double native = double(tr.rock(i)) + double(tr.soil(i));
            const double top = native + loose;
            if (top < bottom_y + 0.04 || top > bottom_y + 1.1) continue;
            const double floor = three::jmax(native + 0.02, bottom_y);
            const double got = tr.cut(p.x, p.z, fwd.x, fwd.z, D_.shoe_w / 2 + 0.12, 0.2, floor, max_vol);
            if (got <= 0) continue;
            const double off = D_.shoe_w / 2 + 0.6 + r_() * 0.6;
            tr.deposit_at(p.x - right.x * off * side + fwd.x * dir * 0.2, p.z - right.z * off * side + fwd.z * dir * 0.2, got);
        }
    }
}

inline void Crawler::steady(const Vec3& up) {
    double v[3] = {vel_[0], vel_[1], vel_[2]}, w[3] = {vel_[3], vel_[4], vel_[5]};
    bool changed = false;
    if (v[1] > 1.2) { v[1] = 1.2; changed = true; }
    // Pitch and roll rates (about horizontal axes), not turning.
    const double wy = w[0] * up.x + w[1] * up.y + w[2] * up.z;
    const double hx = w[0] - up.x * wy, hy = w[1] - up.y * wy, hz = w[2] - up.z * wy;
    const double hm = js::hypot({hx, hy, hz}), lim = game_ride_ ? 0.6 : 0.9;
    bool turned = false;
    if (hm > lim) {
        const double k = lim / hm;
        w[0] = up.x * wy + hx * k;
        w[1] = up.y * wy + hy * k;
        w[2] = up.z * wy + hz * k;
        turned = true;
    }
    if (!changed && !turned) return;
    const float d[6] = {float(v[0]), float(v[1]), float(v[2]), float(w[0]), float(w[1]), float(w[2])};
    must(phys_.set_velocities(std::span(&body, 1), d, true));
    for (int k = 0; k < 6; ++k) vel_[k] = d[k];
}

inline double Crawler::ground_ray(const Vec3& o, const Vec3& d, const Vec3& fwd, const Vec3& right, bool bottom) const {
    using namespace crawler_detail;
    const Terrain& T = terrain_;
    if (!Terrain::in_bounds(o.x, o.z, 2)) return RAY_LEN;
    if (bottom && d.y < -0.5) {
        const double a = seg_len_ * 0.35, w = D_.shoe_w * 0.35;
        const double cx = o.x + d.x * D_.ride, cz = o.z + d.z * D_.ride;
        double h = 0;
        for (const auto& f : FOOT) {
            const double u = f[0], v = f[1], k = f[2];
            h += k * T.height_at(cx + fwd.x * u * a + right.x * v * w, cz + fwd.z * u * a + right.z * v * w);
        }
        const double t = (o.y - h) / -d.y;
        return t < 0 ? 0 : three::jmin(t, RAY_LEN);
    }
    auto above = [&](double t) { return o.y + d.y * t - T.height_at(o.x + d.x * t, o.z + d.z * t); };
    if (above(0) <= 0) return 0;
    double t0 = 0, t1 = -1;
    for (double t = 0.06; t <= RAY_LEN + 1e-6; t += 0.06) {
        if (above(t) <= 0) { t1 = t; break; }
        t0 = t;
    }
    if (t1 < 0) return RAY_LEN;
    for (int k = 0; k < 6; ++k) {
        const double m = (t0 + t1) / 2;
        if (above(m) > 0) t0 = m;
        else t1 = m;
    }
    return (t0 + t1) / 2;
}

inline void Crawler::belly(const Vec3& pos, const Quat& rot, const Vec3& fwd, const Vec3& right, const Vec3& up) {
    Terrain& tr = terrain_;
    if (up.y < 0.5) return;
    const double car_w = belly_w_;
    for (double lz : belly_z_)
        for (double lx : {-0.5, 0.5}) {
            Vec3 p{lx * car_w, belly_y_, lz};
            p.apply_quaternion(rot).add(pos);
            if (!Terrain::in_bounds(p.x, p.z, 3)) continue;
            const double ground = tr.height_at(p.x, p.z);
            if (ground < p.y - 0.02) continue;
            const double loose = tr.loose(cell(p.x, p.z));
            const double floor = three::jmax(p.y - 0.06, ground - loose);
            if (floor >= ground - 0.005) continue;
            const double got = tr.cut(p.x, p.z, fwd.x, fwd.z, car_w * 0.5, 0.45, floor, 0.4);
            if (got <= 0) continue;
            const double off = (D_.half_span + D_.shoe_w / 2 + 0.35) * three::sign(lx);
            tr.deposit_at(p.x - right.x * off, p.z - right.z * off, got);
        }
}

inline void Crawler::work_ground(const Vec3& p, const Ground& g, double slip_speed, double slip_dir, const Vec3& fwd,
                                 const Vec3& right, double normal, double area, double dt) {
    using namespace crawler_detail;
    Terrain& tr = terrain_;
    if (!Terrain::in_bounds(p.x, p.z, 3)) return;
    const double ground = tr.height_at(p.x, p.z);
    if (g.loose > 0.06 && normal > 0) {
        const double press = three::jmin(1, normal / area / SINK_PRESSURE);
        const double vol = three::jmin((g.loose - 0.06) * area, (game_ride_ ? 0.8 : 0.05) * press * dt * area);
        const double got = tr.cut(p.x, p.z, fwd.x, fwd.z, D_.shoe_w / 2, seg_len_ / 2, ground - (g.loose - 0.06), vol);
        if (got > 0) {
            const double off = D_.shoe_w / 2 + 0.3;
            tr.deposit_at(p.x + right.x * off, p.z + right.z * off, got / 2);
            tr.deposit_at(p.x - right.x * off, p.z - right.z * off, got / 2);
        }
    }
    // Spinning: the grousers scuff loose fill out behind; firm ground they only polish.
    if (slip_speed > 0.35 && g.s.dig > 0 && g.loose > 0.02) {
        const double vol = g.s.dig * area * (slip_speed - 0.35) * dt;
        const double got =
            tr.cut(p.x, p.z, fwd.x, fwd.z, D_.shoe_w / 2, seg_len_ / 2, three::jmax(ground - 0.1, ground - g.loose), vol);
        if (got > 0) {
            const double back = -three::sign(slip_dir) * (0.8 + r_() * 0.6);
            tr.deposit_at(p.x + fwd.x * back, p.z + fwd.z * back, got);
        }
    }
}

}  // namespace machines
