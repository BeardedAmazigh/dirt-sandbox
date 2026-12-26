// The chain trencher (the native game's own machine): a Crawler with a digging boom that a toothed chain runs round.
// Lowered into the ground and drawn along by the tracks, away from the boom, it leaves a narrow trench; the chain brings
// the earth up to two augers, which push it out into a row on either side; the crumber's shoe, riding behind the boom,
// scoops what fell back in.
//
// The chain cuts what the boom's outline sweeps, at the rate its engine allows: the travel and the boom's plunge slow
// down to that (load control, as on the real machines), so a deep trench goes slowly and a shallow one fast. Rock under
// the soil it does not cut: the boom rides up over it. The earth is moved, never made: what is taken from the ground
// comes out at the augers, part of it as grains. (tests/trencher_tests.cpp)
#pragma once

#include "machines/crawler.hpp"
#include "machines/stones.hpp"
#include "machines/tool_push.hpp"
#include "machines/trencher_rig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

namespace machines {

class Trencher : public Crawler {
public:
    static constexpr double DEG = std::numbers::pi / 180;
    static constexpr double HALF_W = 0.31;        // half the trench: the widest teeth
    static constexpr double RATE = 0.36;          // m³/s the chain cuts and carries, at full speed
    static constexpr double CHAIN_SPEED = 2.6;    // m/s
    static constexpr double TOP = 10 / 3.6;       // m/s, the boom up
    static constexpr double BOOM_RATE = 9 * DEG, SLIDE_RATE = 0.2;
    static constexpr double DOWN = 0;             // rad: below this the boom is at work (level: its teeth just clear the ground)
    static constexpr double DEPTH = 1.9;          // m: the deepest trench (the figure in the garage)
    static constexpr double CUT = 42000;          // N per m² of trench section: what cutting it holds the machine back with
    static constexpr double PUSH = 60000;         // N: what the boom pushes other machines and props with at most

    TrencherRig& rig;
    double boom = TrencherRig::BOOM_UP, crumb = TrencherRig::BOOM_UP, crumb_up = 0, slide = 0;  // rad down; how far the player holds the crumber up; m out
    double chain = 0;                                     // m/s
    double depth = 0;                                     // m: the chain's lowest point under the ground beside the trench
    double moved = 0;                                     // m³ of native ground cut
    int stones = 0;
    bool cutting = false;
    double relief = 0;

    Trencher(sim::World& world, Stones& stones_src, TrencherRig& r, double x, double z, double yaw = 0)
        : Crawler(world, layout(), {TOP, 0.7, 120000, 90000}, MASS, FRAMES, x, z, yaw), rig(r), grains_(world.grains()), stone_src_(stones_src) {
        using X = TrencherRig;
        struct Solid { double half[3], at[3], mass; };
        for (const Solid& s : {Solid{{0.75, 0.35, 1.9}, {0, 0.95, -0.2}, 5200}, Solid{{0.85, 0.6, 1.35}, {0, 1.65, -1.45}, 4600},
                               Solid{{0.5, 0.85, 0.7}, {0.6, 2.0, 0.85}, 1100}}) {
            DirtColliderDesc c{DIRT_SHAPE_CUBOID, {float(s.half[0]), float(s.half[1]), float(s.half[2])},
                               {float(s.at[0]), float(s.at[1] - X::RIDE), float(s.at[2])}, {0, 0, 0, 1}, 1, 0.4f, 0, DIRT_MASS_GIVEN,
                               float(s.mass), 1, groups::crawler, nullptr, 0, 0};
            frames_.push_back(must(phys_.add_collider(body, c)));
        }
        // The boom, chain and crumber's weight (their solid is a body of its own, below).
        DirtColliderDesc bm{DIRT_SHAPE_CUBOID, {0.3f, 0.4f, 1.0f}, {0, float(1.2 - X::RIDE), 2.9f}, {0, 0, 0, 1}, 1, 0.4f, 0, DIRT_MASS_GIVEN,
                            float(BOOM), 1, 0, nullptr, 0, 0};
        must(phys_.add_collider(body, bm));
        DirtBodyDesc kd{DIRT_BODY_KINEMATIC_POSITION, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        boom_body = must(phys_.add_body(kd));
        const double dy = X::NOSE[0] - X::HEAD[0], dz = X::NOSE[1] - X::HEAD[1];
        solid_at_ = Vec3{0, dy * 0.56, dz * 0.56};
        solid_q_.set_from_axis_angle(Vec3{1, 0, 0}, std::atan2(-dy, dz));
        DirtColliderDesc cd{DIRT_SHAPE_CUBOID, {0.3f, 0.45f, 1.55f}, {0, float(solid_at_.y), float(solid_at_.z)}, {float(solid_q_.x), 0, 0, float(solid_q_.w)},
                            1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, groups::g(groups::TOOL, groups::PROP | groups::DEBRIS), nullptr, 0, 0};
        boom_collider_ = must(phys_.add_collider(boom_body, cd));
        // Its own rides under the machine's belly: tracks further apart than the dozers'.
        belly_w_ = 0.75;
        game_ride();
        feels_ = true;
        travel_load_.firm = {0.09, 0.13};  // it bobs on its short tracks
        must(read_body());
        sync_visual();
        move_boom_body();
    }

    DirtBody boom_body = DIRT_NONE;

    Rig& model() override { return rig.rig; }

    void step(double dt, const Input& in) override {
        must(read_body());
        frame();
        const bool asked = in.throttle != 0 || in.steer != 0 || in.boom != 0 || in.stick != 0 || in.bucket != 0;
        quiet_ = asked ? 0 : quiet_ + dt;
        relief = std::max(0.0, relief - dt);

        // The chain starts by itself as the boom goes down, and stops when it is up or nobody works the machine.
        const bool run = quiet_ < 8 && (boom > DOWN || in.boom < 0);
        const double want = run ? CHAIN_SPEED : 0;
        chain += std::clamp(want - chain, -1.8 * dt, 1.8 * dt);
        const double share = chain / CHAIN_SPEED;
        chain_travel_ += chain * dt;
        auger_turn_ += chain / CHAIN_SPEED * 9 * dt;

        // The boom: I raises it, K lowers it, no faster than the chain clears its way.
        double target = -in.boom * BOOM_RATE;
        if (target > 0) {
            const double step_a = 0.6 * DEG, need = volume(boom + step_a) / step_a;  // m³ for each radian more
            const double most = need > 0.02 ? RATE * 0.8 * share / need : BOOM_RATE;
            if (most < BOOM_RATE * 0.5) relief = 0.1;
            target = std::min(target, most);
            if (rock_in(boom + 0.5 * DEG) > 0.02) target = 0;
        }
        if (const double r = rock_in(boom); r > 0.03) target = -std::min(BOOM_RATE, r * 1.5);  // over the rock
        boom_v_ += std::clamp(target - boom_v_, -40 * DEG * dt, 40 * DEG * dt);
        if (target <= 0 && boom_v_ > 0) boom_v_ = target;
        boom = std::clamp(boom + boom_v_ * dt, TrencherRig::BOOM_UP, TrencherRig::BOOM_MAX);
        slide = std::clamp(slide + in.stick * SLIDE_RATE * dt, 0.0, TrencherRig::SLIDE_MAX);
        crumb_up = std::clamp(crumb_up - in.bucket * BOOM_RATE * dt, 0.0, 30 * DEG);
        crumber(dt);

        // The tracks: as fast as the chain can cut what lies in the boom's way.
        depth = std::max(0.0, -bottom(outline(boom)));
        Input drive = in;
        section_ = 0;
        if (std::fabs(in.throttle) > 0.02 && boom > DOWN) {
            section_ = 2 * HALF_W * face(in.throttle > 0 ? 1 : -1);
            if (section_ > 0) {
                // The chain's own pace and the tracks' together: a scratch hardly slows it, a deep trench goes at the chain's.
                const double free = travel_load_.most(in.throttle), chain_top = RATE * share / section_ / TOP;
                const double top = free * chain_top / std::hypot(free, chain_top);
                drive.throttle = std::clamp(in.throttle, -top, top);
            }
        }
        // In a trench it can hardly turn: the boom is held by both walls.
        drive.steer *= 1 / (1 + 5 * std::max(0.0, depth - 0.1));
        tracks(dt, drive);

        const double cut_now = dig(dt * share);
        cutting = cut_now > 1e-4;
        if (section_ > 0.03 && cutting) {
            const double v = vel_[0] * fwd_.x + vel_[2] * fwd_.z;
            const double f = -std::min(1.0, std::fabs(v) / 0.1) * three::sign(v) * std::min(PUSH, CUT * section_) * dt;
            impulse(fwd_.x * f, 0, fwd_.z * f, Vec3{pose_[0], pose_[1], pose_[2]});
        }
        spread(dt);
        sync_visual();
        machine_reaction(dt);
        prop_reaction(dt);
        move_boom_body();
    }

    void update_visual() override {
        (void)read_body();
        sync_visual();
        rig.tracks(belt_travel.data());
        rig.run_chain(chain_travel_, auger_turn_);
        rig.rig.update_world(&root);
    }

    void reset_contacts() {
        reset_tracks();
        boom = crumb = TrencherRig::BOOM_UP;
        boom_v_ = slide = crumb_up = chain = 0;
    }
    void state(StateIo& io) override { io(boom, crumb, crumb_up, slide); io.tally(moved, spoil_, stones); }
    void restored() override {
        update_visual();
        place_tool(phys_, boom_body, rig.rig.at(rig.boom).world);
    }
    double section() const { return section_; }  // m² of earth the boom cuts through now
    /// Earth on the chain and augers, not yet laid down (m³).
    double carried() const { return spoil_; }

private:
    friend struct TrencherProbe;
    static constexpr double FRAMES = 2600, BOOM = 1500, MASS = FRAMES + BOOM + 5200 + 4600 + 1100;
    static TrackLayout layout() {
        using X = TrencherRig;
        return {X::RIDE, X::TRACK_X, X::SHOE_W, {X::WHEEL_Y - X::RIDE, X::WHEEL_Z, X::WHEEL_R + 0.03}, {X::WHEEL_Y - X::RIDE, -X::WHEEL_Z, X::WHEEL_R + 0.03}};
    }

    /// The machine's axes and the drive shaft as the body stands.
    void frame() {
        const Quat q = rotation();
        up_ = Vec3{0, 1, 0};
        up_.apply_quaternion(q);
        ahead_ = Vec3{0, 0, 1};
        ahead_.apply_quaternion(q);
        fwd_ = Vec3{ahead_.x, 0, ahead_.z};
        if (fwd_.length_sq() < 1e-6) fwd_ = Vec3{0, 0, 1};
        fwd_.normalize();
        head_ = at(TrencherRig::HEAD[0] - TrencherRig::RIDE, TrencherRig::HEAD[1]);
    }
    /// A point of the machine's middle plane (y, z in its frame) in the world.
    Vec3 at(double y, double z) const {
        Vec3 p{pose_[0], pose_[1], pose_[2]};
        return p.add_scaled(up_, y).add_scaled(ahead_, z);
    }
    /// The height of the machine's own ground plane `a` ahead of the drive shaft: what the depth is measured from.
    double plane(double a) const {
        const double level = std::hypot(ahead_.x, ahead_.z);
        return at(-TrencherRig::RIDE, TrencherRig::HEAD[1]).y + a * (level > 0.3 ? ahead_.y / level : 0);
    }

    /// The boom's outline at an angle: its two ends as (distance ahead of the shaft along the ground, height), with the radius
    /// the teeth reach.
    struct Outline { double a[2], y[2], r[2]; };
    Outline outline(double angle) const {
        using X = TrencherRig;
        const double y0 = X::NOSE[0] - X::HEAD[0], z0 = X::NOSE[1] - X::HEAD[1], c = std::cos(angle), s = std::sin(angle);
        const double y = y0 * c - z0 * s, z = y0 * s + z0 * c;  // turned down about the shaft
        const Vec3 n = at(X::HEAD[0] - X::RIDE + y, X::HEAD[1] + z);
        return {{0, (n.x - head_.x) * fwd_.x + (n.z - head_.z) * fwd_.z}, {head_.y, n.y}, {X::HEAD_R + X::TOOTH, X::NOSE_R + X::TOOTH}};
    }
    /// The outline's underside at `a` ahead of the shaft (large where it does not reach).
    static double under(const Outline& o, double a) {
        double low = 1e9;
        constexpr int N = 20;
        for (int k = 0; k <= N; ++k) {
            const double t = double(k) / N, r = o.r[0] + (o.r[1] - o.r[0]) * t, d = a - (o.a[0] + (o.a[1] - o.a[0]) * t);
            if (std::fabs(d) < r) low = std::min(low, o.y[0] + (o.y[1] - o.y[0]) * t - std::sqrt(r * r - d * d));
        }
        return low;
    }
    double lowest() const {
        const Outline o = outline(boom);
        return std::min(o.y[0] - o.r[0], o.y[1] - o.r[1]);
    }
    /// Its deepest point, over that plane (m; under it: less than 0).
    double bottom(const Outline& o) const { return std::min(o.y[0] - o.r[0] - plane(o.a[0]), o.y[1] - o.r[1] - plane(o.a[1])); }
    /// Every ground vertex in the trench's width under the outline: f(ix, iz, floor, distance ahead).
    template <class F>
    void under_boom(const Outline& o, F&& f) const {
        const double a0 = std::min(o.a[0] - o.r[0], o.a[1] - o.r[1]), a1 = std::max(o.a[0] + o.r[0], o.a[1] + o.r[1]);
        in_strip(a0, a1, [&](int ix, int iz, double a) {
            const double floor = under(o, a);
            if (floor < 1e8) f(ix, iz, floor, a);
        });
    }
    /// Every ground vertex in the trench's width from a0 to a1 ahead of the shaft: f(ix, iz, distance ahead).
    template <class F>
    void in_strip(double a0, double a1, F&& f) const {
        constexpr double C = Terrain::CELL;
        double lo[2] = {1e9, 1e9}, hi[2] = {-1e9, -1e9};
        for (double a : {a0, a1})
            for (double s : {-HALF_W, HALF_W}) {
                const double p[2] = {head_.x + fwd_.x * a - fwd_.z * s, head_.z + fwd_.z * a + fwd_.x * s};
                for (int k = 0; k < 2; ++k) { lo[k] = std::min(lo[k], p[k]); hi[k] = std::max(hi[k], p[k]); }
            }
        const int ix0 = std::max(2, int(std::ceil(Terrain::to_grid(lo[0])))), ix1 = std::min(Terrain::N - 2, int(std::floor(Terrain::to_grid(hi[0]))));
        const int iz0 = std::max(2, int(std::ceil(Terrain::to_grid(lo[1])))), iz1 = std::min(Terrain::N - 2, int(std::floor(Terrain::to_grid(hi[1]))));
        for (int iz = iz0; iz <= iz1; ++iz)
            for (int ix = ix0; ix <= ix1; ++ix) {
                const double x = ix * C - Terrain::HALF - head_.x, z = iz * C - Terrain::HALF - head_.z;
                const double a = x * fwd_.x + z * fwd_.z, s = -x * fwd_.z + z * fwd_.x;
                if (a >= a0 && a <= a1 && std::fabs(s) <= HALF_W) f(ix, iz, a);
            }
    }
    /// The earth in the outline's way at a boom angle (m³).
    double volume(double angle) const {
        double v = 0;
        under_boom(outline(angle), [&](int ix, int iz, double floor, double) {
            const size_t i = terrain_.index(ix, iz);
            v += std::max(0.0, terrain_.height(i) - std::max(floor, double(terrain_.rock(i))));
        });
        return v * Terrain::CELL * Terrain::CELL;
    }
    /// How far rock stands into the outline at a boom angle (m).
    double rock_in(double angle) const {
        double most = 0;
        under_boom(outline(angle), [&](int ix, int iz, double floor, double) { most = std::max(most, double(terrain_.rock(terrain_.index(ix, iz))) - floor); });
        return most;
    }
    /// The height of earth the boom has to cut through going `dir` along the machine (m): from the trench's floor up to the
    /// ground where its outline comes out of it, on that side. Both over the machine's own ground plane, so a slope is no cut.
    double face(int dir) const {
        const Outline o = outline(boom);
        const double low = bottom(o);
        if (low > 1.5) return 0;
        auto height = [&](double a) {
            double h = 0;
            for (double s : {-0.2, 0.0, 0.2}) {
                const double x = head_.x + fwd_.x * a - fwd_.z * s, z = head_.z + fwd_.z * a + fwd_.x * s;
                h += Terrain::in_bounds(x, z, 2) ? terrain_.height_at(x, z) : low + plane(a);
            }
            return h / 3;
        };
        if (dir > 0) {
            const double a = o.a[1] + o.r[1] + 0.3;
            return std::max(0.0, height(a) - plane(a) - low);
        }
        // From the machine outwards: behind the first of it that is in the ground, the trench is dug.
        for (double a = o.a[0] - 0.7; a < o.a[1] + o.r[1]; a += 0.125)
            if (under(o, a) < height(a)) return std::max(0.0, height(a - 0.125) - plane(a - 0.125) - low);
        return 0;
    }

    /// The crumber: its shoe rides at the height of the chain's lowest point, unless the player holds it up.
    void crumber(double dt) {
        const double floor = lowest() + 0.05;
        double lo = TrencherRig::BOOM_UP, hi = boom;
        for (int k = 0; k < 12; ++k) {
            const double m = (lo + hi) / 2;
            if (shoe_tip(m).y > floor) lo = m;
            else hi = m;
        }
        const double want = std::max(TrencherRig::BOOM_UP, lo - crumb_up);
        crumb += std::clamp(want - crumb, -14 * DEG * dt, 14 * DEG * dt);
        crumb = std::clamp(crumb, TrencherRig::BOOM_UP, boom);
    }
    /// The shoe turns back as the arm goes down, to stay upright behind the chain.
    static double shoe_angle(double crumb_angle) { return -std::clamp(crumb_angle * 0.8, 0.0, 25 * DEG); }
    Vec3 shoe_tip(double angle) const {
        using X = TrencherRig;
        const double b = shoe_angle(angle), ty = X::SHOE_TIP[0] - X::SHOE[0], tz = X::SHOE_TIP[1] - X::SHOE[1];
        const double y0 = X::SHOE[0] - X::HEAD[0] - 0.11 * slide + ty * std::cos(b) - tz * std::sin(b);
        const double z0 = X::SHOE[1] - X::HEAD[1] + 0.994 * slide + ty * std::sin(b) + tz * std::cos(b);
        return at(X::HEAD[0] - X::RIDE + y0 * std::cos(angle) - z0 * std::sin(angle), X::HEAD[1] + y0 * std::sin(angle) + z0 * std::cos(angle));
    }

    /// The chain takes what is in the outline, and the shoe what fell in behind it; returns the volume (m³).
    double dig(double work) {
        if (work <= 0) return 0;
        constexpr double AREA = Terrain::CELL * Terrain::CELL;
        double left = RATE * 1.6 * work, took = 0, nx = 0, nz = 0, nv = 0;
        const Outline o = outline(boom);
        auto take = [&](int ix, int iz, double deep) {
            deep = std::min(deep, left / AREA);
            if (deep < 0.002) return;
            const double got = terrain_.take(ix, iz, deep), native = terrain_.last_native;
            left -= got;
            took += got;
            moved += native;
            nv += native;
            nx += (ix * Terrain::CELL - Terrain::HALF) * native;
            nz += (iz * Terrain::CELL - Terrain::HALF) * native;
        };
        under_boom(o, [&](int ix, int iz, double floor, double) {
            const size_t i = terrain_.index(ix, iz);
            take(ix, iz, terrain_.height(i) - std::max(floor, double(terrain_.rock(i))));
        });
        const Vec3 tip = shoe_tip(crumb);
        const double reach = (tip.x - head_.x) * fwd_.x + (tip.z - head_.z) * fwd_.z;
        if (crumb_up < 4 * DEG && boom > 4 * DEG && reach > o.a[1])
            in_strip(o.a[1], reach, [&](int ix, int iz, double) {
                const size_t i = terrain_.index(ix, iz);
                take(ix, iz, std::min(double(terrain_.loose(i)), terrain_.height(i) - tip.y));
            });
        spoil_ += took;
        if (nv > 0)
            for (int n = stone_src_.due(nx / nv, nz / nv, nv); n > 0; --n) {
                const double s = r_() < 0.5 ? -1 : 1, size = stone_src_.size();
                const Vec3 p = side(s * (1.35 + r_() * 0.3), r_() * 0.4 - 0.2);
                if (!Terrain::in_bounds(p.x, p.z, 4)) continue;
                const Vec3 v = outwards(s, 0.8 + r_() * 0.6);
                if (stone_src_.spawn(p.x, terrain_.height_at(p.x, p.z) + size + 0.15, p.z, size, v.x, 0.5, v.z)) ++stones;
            }
        return took;
    }
    /// A point beside the trench at the augers: `x` to the left, `a` further along.
    Vec3 side(double x, double a) const {
        const double z = TrencherRig::AUGER[1] - TrencherRig::HEAD[1] + a;
        return Vec3{head_.x + fwd_.x * z + fwd_.z * x, 0, head_.z + fwd_.z * z - fwd_.x * x};
    }
    Vec3 outwards(double s, double v) const { return Vec3{fwd_.z * s * v, 0, -fwd_.x * s * v}; }

    /// The augers push the spoil out into a row on either side, some of it flying as grains.
    void spread(double dt) {
        if (spoil_ < 1e-6) return;
        double out = std::min(spoil_, std::max(0.004, spoil_ * 5 * dt));
        spoil_ -= out;
        grain_debt_ += out * 0.15;
        for (; grain_debt_ >= sim::grain::VOL && out >= sim::grain::VOL; grain_debt_ -= sim::grain::VOL) {
            const double s = r_() < 0.5 ? -1 : 1;
            const Vec3 p = side(s * (1.3 + r_() * 0.3), r_() * 0.5 - 0.25), v = outwards(s, 1.2 + r_() * 1.0);
            const double y = std::max(terrain_.height_at(p.x, p.z) + 0.12, at(0.42 - TrencherRig::RIDE, TrencherRig::AUGER[1]).y) + r_() * 0.2;
            if (!Terrain::in_bounds(p.x, p.z, 4) || !grains_.spill(p.x, y, p.z, v.x, 0.7 + r_() * 0.9, v.z)) break;
            out -= sim::grain::VOL;
        }
        for (double s : {-1.0, 1.0}) {
            const Vec3 p = side(s * (1.8 + r_() * 0.8), r_() * 0.7 - 0.35);
            terrain_.deposit_at(p.x, p.z, out / 2);
        }
    }

    void sync_visual() {
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, rotation(), Vec3{1, 1, 1});
        // The augers ride low while it digs, clear of the ground on the move.
        rig.pose({boom, crumb, slide, shoe_angle(crumb), -14 * DEG * std::clamp(1 - (boom - TrencherRig::BOOM_UP) / (12 * DEG), 0.0, 1.0)});
        rig.rig.update_world(&root);
    }
    void move_boom_body() {
        Vec3 p, s;
        Quat q;
        rig.rig.at(rig.boom).world.decompose(p, q, s);
        const float d[7] = {float(p.x), float(p.y), float(p.z), float(q.x), float(q.y), float(q.z), float(q.w)};
        must(phys_.set_next_kinematic(std::span(&boom_body, 1), d));
    }
    /// Boulders, logs and other props the boom meets push back on the machine.
    void prop_reaction(double dt) {
        const PropPush r = prop_push(phys_, boom_collider_);
        push_back(Vec3{r.imp.x / dt, r.imp.y / dt, r.imp.z / dt}, r.at, dt);
    }
    void machine_reaction(double dt) {
        if (push_shapes_.empty()) {
            push_shapes_ = {PushShape{"boom", {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, boom_collider_, {}, {}}, {}, {}}};
            push_.emplace(phys_, pushed, PUSH, std::vector<DirtBody>{body, boom_body});
        }
        Vec3 sc;
        rig.rig.at(rig.boom).world.decompose(push_shapes_[0].pos, push_shapes_[0].rot, sc);
        // The query wants the shape's own place: its middle on the boom, turned with it.
        Vec3 middle = solid_at_;
        push_shapes_[0].pos.add(middle.apply_quaternion(push_shapes_[0].rot));
        push_shapes_[0].rot.multiply(solid_q_);
        const PushResult r = push_->step(push_shapes_, dt);
        push_back(r.force, r.at, dt);
    }
    void push_back(Vec3 f, const Vec3& p, double dt) {
        const double n = f.length();
        if (n < 1) return;
        if (n > PUSH) f.multiply_scalar(PUSH / n);
        impulse(f.x * dt, 0, f.z * dt, Vec3{pose_[0], pose_[1], pose_[2]});
        impulse(0, std::clamp(f.y, -20000.0, 30000.0) * dt, 0, p);
    }

    sim::GranularSim<Terrain>& grains_;
    Stones& stone_src_;
    DirtCollider boom_collider_ = DIRT_NONE;
    Vec3 up_{0, 1, 0}, ahead_{0, 0, 1}, fwd_{0, 0, 1}, head_;
    double boom_v_ = 0, chain_travel_ = 0, auger_turn_ = 0, spoil_ = 0, grain_debt_ = 0, quiet_ = 1e9, section_ = 0;
    Vec3 solid_at_;  // the boom's solid in the boom's frame
    Quat solid_q_;
    std::optional<ToolPush> push_;
    std::vector<PushShape> push_shapes_;
};

}  // namespace machines
