// The walker (Mk II: four sprung track modules, machines/track_modules.hpp) over bad ground, on the game's map (not a browser
// parity test). Each part is a place made rough and driven over; whatever happens it must not fall over, be thrown up,
// spin by itself or sink. It only uses what the walker on legs had too, so the same file, built on branch archive/walker-legs,
// gives that one's figures (docs/WALKER_MK2.md).
// Usage: dirt_walker_ground_tests <the game's own models' dir> <the other models' dir> [--verbose] [--only PART] [--seed N] [--top KMH] [--arm-still]
#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "scenery/boulders.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
constexpr double STEP = sim::World::STEP;
int bad = 0;
bool verbose = false;
bool arm_still = false;
void expect(bool ok, const std::string& what, double v) {
    std::printf("  %-4s %-66s %9.3f\n", ok ? "ok" : "FAIL", what.c_str(), v);
    std::fflush(stdout);
    bad += !ok;
}
using three::Quat;
using three::Vec3;

/// What the modules bear and how far each is pushed up (nothing for the walker on legs).
template <class X>
void tell(const X& x) {
    const auto b = x.bucket_pos();
    std::printf("        bucket at %.1f %.1f %.1f, the arm pushes back %.0f kN (%.0f up), stalled by %d\n", b.x, b.y, b.z, x.reaction.length() / 1000, x.reaction.y / 1000, x.stalled_by);
    if constexpr (requires { x.modules->modules[0].h; })
        for (const auto& m : x.modules->modules) std::printf("        %5.2f m %5.1f deg %5.0f kN%s wall %4.0f belt %5.2f\n", m.h, m.p * 57.3, m.load / 1000, m.prop != DIRT_NONE ? " on a thing" : "", m.wall / 1000, m.belt);
}

/// What the body did during a run.
struct Seen {
    double dug_up = 1;  // the least up while it stood over a pit (its own digging), 1 m or more under its tracks
    double least_up = 1, rise = 0, spin = 0, tumble = 0, over = 0, sunk = 0, went = 0, turned = 0, last_up = 1;
    double creep = 0;
};
struct Game {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<machines::Fleet> fleet;
    std::unique_ptr<scenery::Boulders> boulders;
    std::unique_ptr<machines::Driven> driven;
    machines::Input in;
    size_t i = 0;
    double stands = 0;  // the body's height over flat ground, at rest
    Game(core::Jobs& jobs, const std::string& own, const std::string& models) {
        auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 2, {}});
        if (!made) throw std::runtime_error(made.error().message);
        world = std::move(*made);
        auto& W = *world;
        std::string err;
        const auto pack = render::load_model_pack(models + "/rocks.glb", &err);
        if (!pack) throw std::runtime_error(err);
        std::vector<scenery::RockShape> shapes;
        for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) {
            const auto& g = pack->geo.at("rock" + std::to_string(v));
            shapes.push_back({&g.position, g.position});
        }
        boulders = std::make_unique<scenery::Boulders>(W.physics(), W.terrain(), shapes, false, scenery::Boulders::GAME_MAX);
        fleet = machines::build_fleet(W.terrain(), models, own);
        driven = std::make_unique<machines::Driven>(W, *fleet);
        while (driven->at(i).name != "walker") ++i;
        driven->select(i);
        W.after_physics = [this](sim::World& w) { boulders->surface(w.terrain(), STEP); };
        W.before_step = [this](sim::World&) { driven->step(STEP, in); };
    }
    auto& T() { return world->terrain(); }
    machines::Excavator& m() { return *driven->at(i).excavator; }
    Vec3 at() { const auto t = m().translation(); return {t[0], t[1], t[2]}; }
    Vec3 axis(const Vec3& a) {
        float p[7];
        (void)world->physics().read_poses(std::span(&m().body, 1), p);
        Vec3 v = a;
        return v.apply_quaternion(Quat{p[3], p[4], p[5], p[6]});
    }
    /// Set down on its tracks, `lift` over the ground, leaning `lean` rad to its right.
    void put(double x, double z, double yaw, double lift = 0.05, double lean = 0) {
        Quat q, l;
        q.set_from_axis_angle(Vec3{0, 1, 0}, yaw);
        l.set_from_axis_angle(Vec3{0, 0, 1}, lean);
        q.multiply(l);
        const float p[7] = {float(x), float(T().height_at(x, z) + stands + lift), float(z), float(q.x), float(q.y), float(q.z), float(q.w)}, still[6] = {};
        (void)world->physics().set_poses(std::span(&m().body, 1), p, true);
        (void)world->physics().set_velocities(std::span(&m().body, 1), still, true);
        m().restored();
        m().reset_contacts();
    }
    Seen run(double seconds, const std::function<machines::Input(double)>& control) {
        Seen s;
        const Vec3 from = at();
        Vec3 fwd = axis({0, 0, 1});
        double heading = std::atan2(fwd.x, fwd.z);
        for (int k = 0; k < int(std::lround(seconds / STEP)); ++k) {
            in = control(k * STEP);
            if (auto r = world->frame(STEP); !r) throw std::runtime_error(r.error().message);
            driven->sync();
            float v[6];
            (void)world->physics().read_velocities(std::span(&m().body, 1), v);
            const Vec3 p = at(), up = axis({0, 1, 0});
            const Vec3 w{v[3], v[4], v[5]};
            const double yaw = w.dot(up);
            // Over the highest ground under it (it may stand astride a hole), and over that right below it.
            double top = -1e9;
            for (double a = -4.8; a <= 4.9; a += 1.6)
                for (double b = -3; b <= 3.1; b += 1.5) {
                    const Vec3 r = axis({b, 0, a});
                    top = std::max(top, T().height_at(p.x + r.x, p.z + r.z));
                }
            const double over = p.y - T().height_at(p.x, p.z);
            Vec3 lean = w;
            lean.add_scaled(up, -yaw);
            (over > stands + 1 ? s.dug_up : s.least_up) = std::min(over > stands + 1 ? s.dug_up : s.least_up, up.y);
            s.rise = std::max(s.rise, double(v[1]));
            s.spin = std::max(s.spin, std::fabs(yaw));
            s.tumble = std::max(s.tumble, lean.length());
            s.over = std::max(s.over, p.y - top - stands);
            s.sunk = std::max(s.sunk, stands - over);
            s.last_up = up.y;
            fwd = axis({0, 0, 1});
            const double h = std::atan2(fwd.x, fwd.z);
            s.turned += std::remainder(h - heading, 6.283185307179586);
            heading = h;
            if (verbose && k % 15 == 0)
                std::printf("      %5.1f s at %6.1f %6.2f %6.1f over %.2f up %.3f v %.2f %.2f %.2f yaw %.2f lean %.2f\n", k * STEP, p.x, p.y, p.z, over, up.y, v[0], v[1], v[2], yaw, lean.length()), tell(m());
        }
        in = {};
        s.went = std::hypot(at().x - from.x, at().z - from.z);
        return s;
    }
    Seen run(double seconds, const machines::Input& c = {}) { return run(seconds, [&](double) { return c; }); }
    /// The upright figures every part is held to.
    void steady(const std::string& what, const Seen& s, double up_least, double rise_most = 1.5, double tumble_most = 1.2) {
        expect(std::min(s.least_up, s.dug_up) > up_least, what + ": upright (least up)", std::min(s.least_up, s.dug_up));
        expect(s.rise < rise_most, what + ": not thrown up (m/s)", s.rise);
        expect(s.tumble < tumble_most, what + ": no jerk (rad/s of lean)", s.tumble);
    }
    void heap(double x, double z, double volume) {
        for (double v = volume; v > 0; v -= 0.4) T().deposit_at(x, z, std::min(v, 0.4));
    }
    /// The ground cut down to `floor` in a box along `yaw`.
    void dig(double x, double z, double yaw, double half_w, double half_l, double floor) {
        const double fx = std::sin(yaw), fz = std::cos(yaw);
        for (double a = -half_l; a <= half_l; a += 0.25)
            for (int k = 0; k < 6; ++k) (void)T().cut(x + fx * a, z + fz * a, fx, fz, half_w, 0.3, floor, 1000);
    }
    void clear() {
        while (!boulders->items.empty()) boulders->remove(boulders->items.size() - 1);
    }
};
// A meadow level enough for most of it, away from the hangar (found once, the best of the map).
struct Field { double x, z, yaw; };
Field find(Game& g, double want, double len, bool uphill) {
    auto& T = g.T();
    Field best{};
    double least = 1e9;
    using H = mapgen::HangarSite;
    for (double x = -200; x <= 200; x += 8)
        for (double z = -200; z <= 200; z += 8)
            for (int k = 0; k < 8; ++k) {
                const double yaw = k * 0.7853981633974483, fx = std::sin(yaw), fz = std::cos(yaw);
                double cost = 0;
                bool ok = true;
                for (double d = -8; d <= len && ok; d += 4)
                    for (double s : {-10.0, -5.0, 0.0, 5.0, 10.0}) {
                        const double px = x + fx * d - fz * s, pz = z + fz * d + fx * s;
                        if (std::fabs(px) > 230 || std::fabs(pz) > 230 || (std::fabs(px - H::CX) < H::HX + 12 && std::fabs(pz - H::CZ) < H::HZ + 16)) { ok = false; break; }
                        const auto c = T.index(int(std::lround(sim::World::Terrain::to_grid(px))), int(std::lround(sim::World::Terrain::to_grid(pz))));
                        if (g.world->depth_at(px, pz) > 0.01 || T.soil(c) < 3) { ok = false; break; }
                        const double e = 1.5;
                        const double across = (T.height_at(px - fz * e, pz + fx * e) - T.height_at(px + fz * e, pz - fx * e)) / (2 * e);
                        const double along = (T.height_at(px + fx * e, pz + fz * e) - T.height_at(px - fx * e, pz - fz * e)) / (2 * e);
                        cost += uphill ? std::fabs(along - want) + std::fabs(across) : std::fabs(std::fabs(across) - want) + std::fabs(along);
                    }
                if (ok && cost < least) least = cost, best = {x, z, yaw};
            }
    if (verbose) std::printf("    field at %.0f %.0f, %.2f, off by %.2f\n", best.x, best.z, best.yaw, least);
    return best;
}
Vec3 along(const Field& f, double d, double side = 0) { return {f.x + std::sin(f.yaw) * d - std::cos(f.yaw) * side, 0, f.z + std::cos(f.yaw) * d + std::sin(f.yaw) * side}; }
double dice(uint32_t& s) { s = s * 1664525u + 1013904223u; return double(s >> 8) / 16777216.0; }

void flat(Game& g, const Field& f) {
    std::printf("flat ground\n");
    g.put(f.x, f.z, f.yaw);
    auto s = g.run(3);
    expect(s.last_up > 0.99, "stands level", s.last_up);
    s = g.run(10, {.throttle = 1});
    g.steady("forwards", s, 0.97, 0.6, 0.5);
    expect(s.went > 8, "goes forwards (m in 10 s)", s.went);
    expect(std::fabs(s.turned) < 0.06, "straight (rad)", s.turned);
    s = g.run(3);
    const Vec3 stop = g.at();
    s = g.run(3);
    expect(g.at().distance_to(stop) < 0.02, "stopped, it stays (m)", g.at().distance_to(stop));
    s = g.run(10, {.throttle = -1});
    g.steady("backwards", s, 0.97, 0.6, 0.5);
    expect(s.went > 7, "goes backwards (m in 10 s)", s.went);
    (void)g.run(2);
    s = g.run(8, {.steer = 1});
    g.steady("turning on the spot", s, 0.97, 0.6, 0.5);
    expect(s.turned < -0.8, "turns right (rad in 8 s)", s.turned);
    expect(s.went < 1.5, "on the spot (m)", s.went);
    s = g.run(2);
    s = g.run(8, {.steer = -1});
    expect(s.turned > 0.8, "turns left (rad in 8 s)", s.turned);
    s = g.run(8, {.throttle = 1, .steer = 0.6});
    g.steady("in a bend", s, 0.97, 0.6, 0.5);
    expect(s.turned < -0.3 && s.went > 3, "goes round a bend (rad)", s.turned);
}
void rough(Game& g, const Field& f) {
    std::printf("uneven ground: heaps up to a metre high all over\n");
    uint32_t seed = 7;
    for (int k = 0; k < 70; ++k) {
        const Vec3 p = along(f, 6 + dice(seed) * 40, (dice(seed) - 0.5) * 14);
        g.heap(p.x, p.z, 0.4 + dice(seed) * 2.4);
    }
    g.put(f.x, f.z, f.yaw);
    (void)g.run(2);
    auto s = g.run(26, {.throttle = 1});
    g.steady("over it", s, 0.85);
    expect(s.went > 20, "gets over (m)", s.went);
    s = g.run(12, {.throttle = -0.8, .steer = 0.5});
    g.steady("back and round", s, 0.85);
    (void)g.run(2);
    s = g.run(4);
    expect(s.spin < 0.05 && s.went < 0.05, "parked on it, it stays (m)", s.went);
}
void slope(Game& g) {
    std::printf("steep slopes\n");
    const Field up = find(g, 0.45, 20, true), across = find(g, 0.35, 28, false);
    g.put(up.x, up.z, up.yaw, 0.6);
    (void)g.run(3);
    auto s = g.run(14, {.throttle = 1});
    g.steady("up", s, 0.7);
    expect(s.went > 5, "climbs (m)", s.went);
    (void)g.run(1.5);
    s = g.run(5);
    expect(s.went < 0.1, "stopped on it, does not slide (m)", s.went);
    s = g.run(12, {.throttle = -1});
    g.steady("down backwards", s, 0.7);
    g.put(across.x, across.z, across.yaw, 0.6);
    (void)g.run(3);
    s = g.run(14, {.throttle = 1});
    g.steady("across", s, 0.75);
    expect(s.went > 8, "goes across (m)", s.went);
    s = g.run(8, {.steer = 1});
    g.steady("turning on it", s, 0.7);
}
void rocks(Game& g, const Field& f) {
    std::printf("boulders lying about\n");
    uint32_t seed = 11;
    for (int k = 0; k < 26; ++k) {
        const Vec3 p = along(f, 7 + dice(seed) * 26, (dice(seed) - 0.5) * 11);
        (void)g.boulders->spawn(p.x, g.T().height_at(p.x, p.z) + 0.8, p.z, 0.25 + dice(seed) * 0.6);
    }
    g.put(f.x, f.z, f.yaw);
    (void)g.run(2);
    auto s = g.run(26, {.throttle = 1});
    g.steady("through them", s, 0.85);
    expect(s.went > 18, "gets through (m)", s.went);
    s = g.run(8, {.steer = 1});
    g.steady("turning among them", s, 0.85);
    g.clear();
}
void trench(Game& g, const Field& f) {
    std::printf("dug-up ground\n");
    // A trench across its way, one along under its left tracks, a wide pit.
    const Vec3 a = along(f, 13);
    const double h = g.T().height_at(a.x, a.z);
    g.dig(a.x, a.z, f.yaw + 1.5707963, 1.1, 9, h - 1.6);
    const Vec3 b = along(f, 30, -3);
    g.dig(b.x, b.z, f.yaw, 0.9, 6, g.T().height_at(b.x, b.z) - 1.3);
    const Vec3 c = along(f, 46);
    g.dig(c.x, c.z, f.yaw, 6, 4, g.T().height_at(c.x, c.z) - 1.2);
    g.put(f.x, f.z, f.yaw);
    (void)g.run(2);
    auto s = g.run(16, {.throttle = 1});
    g.steady("over a trench 2.2 m wide, 1.6 m deep", s, 0.85);
    expect(s.went > 14, "gets over (m)", s.went);
    const Vec3 p = along(f, 21);
    g.put(p.x, p.z, f.yaw);
    (void)g.run(2);
    s = g.run(14, {.throttle = 1});
    g.steady("one side in a trench", s, 0.8);
    const Vec3 q = along(f, 37);
    g.put(q.x, q.z, f.yaw);
    (void)g.run(2);
    s = g.run(18, {.throttle = 1});
    g.steady("down into a pit and out", s, 0.75);
    expect(s.went > 14, "gets out (m)", s.went);
}
void ledge(Game& g, const Field& f) {
    std::printf("ledges and drops\n");
    const Vec3 a = along(f, 20);
    const double h = g.T().height_at(a.x, a.z);
    g.dig(a.x, a.z, f.yaw, 9, 9, h - 2.6);
    g.put(f.x, f.z, f.yaw);
    (void)g.run(1);
    auto s = g.run(18, {.throttle = 1});
    g.steady("over the edge of a 2.6 m drop", s, 0.6, 2.0, 2.0);
    s = g.run(6);
    expect(s.spin < 0.1 && s.went < 0.3, "comes to rest (m)", s.went);
    expect(s.last_up > 0.75, "on its tracks", s.last_up);
    g.put(f.x, f.z, f.yaw, 2.5);
    s = g.run(5);
    g.steady("dropped from 2.5 m", s, 0.95, 3.0, 1.0);
    expect(s.over < 2.6, "does not bounce up (m over where it stands)", s.over);
    expect(s.sunk < 0.9, "nor sink (m)", s.sunk);
    g.put(f.x, f.z, f.yaw, 2.6, 0.5);
    s = g.run(6);
    expect(s.last_up > 0.97, "set down leaning 29 degrees: comes back onto its tracks", s.last_up);
    expect(s.rise < 3 && s.spin < 1.2, "and is not thrown (m/s up)", s.rise);
    // A sudden hole under one corner (another machine's digging).
    g.put(f.x - 24 * std::sin(f.yaw + 1.57), f.z - 24 * std::cos(f.yaw + 1.57), f.yaw);
    (void)g.run(2);
    const Vec3 at = g.at();
    Vec3 corner = g.axis({3.2, 0, 3.6});
    g.dig(at.x + corner.x, at.z + corner.z, f.yaw, 1.6, 3.2, g.T().height_at(at.x, at.z) - 2);
    s = g.run(4);
    g.steady("the ground gone from under one corner", s, 0.8);
    s = g.run(8, {.throttle = 1});
    g.steady("driving off it", s, 0.75);
}
void arm(Game& g, const Field& f) {
    std::printf("the arm out and loaded\n");
    auto& m = g.m();
    g.put(f.x, f.z, f.yaw);
    (void)g.run(1);
    constexpr double D = 57.29578;
    auto to = [&](double boom, double stick, double bucket, double swing, double seconds, double load) {
        return g.run(seconds, [&, boom, stick, bucket](double) {
            auto lever = [](double want, double now) { return std::clamp((want - now) / 4, -1.0, 1.0); };
            if (load > 0) m.bucket_h.load = load;
            return machines::Input{.swing = swing, .boom = lever(boom, m.boom_j.angle * D), .stick = lever(stick, m.stick_j.angle * D), .bucket = lever(bucket, m.bucket_j.angle * D)};
        });
    };
    auto s = to(20, -34, -60, 0, 8, 0);
    g.steady("arm out straight ahead", s, 0.96);
    s = to(20, -34, -60, 1, 18, 0);
    g.steady("swung all round", s, 0.95);
    const double full = m.bucket_capacity();
    s = to(20, -34, -100, 0, 3, full);
    s = to(20, -34, -100, 1, 18, full);
    g.steady("the same with the bucket full", s, 0.94);
    s = to(20, -34, -100, 0, 3, full);
    expect(s.went < 0.05, "stands still (m)", s.went);
    s = g.run(8, [&](double) { m.bucket_h.load = full; return machines::Input{.throttle = 1}; });
    g.steady("driving with it", s, 0.94);
    // Digs and heaves itself up on its bucket.
    m.bucket_h.load = 0;
    s = to(-40, -60, -90, 0, 9, 0);
    g.steady("pressing on the ground", s, 0.85);
    s = to(35, -80, -100, 0, 7, 0);
    g.steady("and up again", s, 0.9);
}
/// It digs as it did: ten seconds down and in, then up with what it has.
void digs(Game& g, const Field& f) {
    std::printf("digging\n");
    auto& m = g.m();
    g.put(f.x, f.z, f.yaw);
    (void)g.run(1);
    constexpr double D = 57.29578;
    double got = 0;
    for (int pass = 0; pass < 3; ++pass) {
        auto to = [&](double boom, double stick, double bucket, double seconds) {
            return g.run(seconds, [&, boom, stick, bucket](double) {
                auto lever = [](double want, double now) { return std::clamp((want - now) / 4, -1.0, 1.0); };
                return machines::Input{.boom = lever(boom, m.boom_j.angle * D), .stick = lever(stick, m.stick_j.angle * D), .bucket = lever(bucket, m.bucket_j.angle * D)};
            });
        };
        (void)to(20, -50, -20, 6);
        auto s = to(-20 - 5 * pass, -50, -20, 4);
        s = to(-20 - 5 * pass, -110, -100, 6);
        g.steady("dragging the bucket in", s, 0.93);
        s = to(35, -110, -140, 5);
        g.steady("up with it", s, 0.93);
        got = std::max(got, m.load());
        (void)to(35, -60, 40, 5);
    }
    expect(got > 4, "earth in the bucket (m3)", got);
}
/// The suspension itself: each module works alone, bears nothing in the air, and is back to work when it lands.
template <class X>
void springs(Game& g, const Field& f, X& m) {
    if constexpr (requires { m.modules->modules[0].h; }) {
        std::printf("the four modules\n");
        auto& M = m.modules->modules;
        auto sum = [&] { return M[0].load + M[1].load + M[2].load + M[3].load; };
        auto most = [&] { double a = 0; for (const auto& k : M) a = std::max(a, std::fabs(k.h)); return a; };
        g.put(f.x, f.z, f.yaw);
        (void)g.run(4);
        const double weight = (m.spec.mass + m.spec.arm_mass + m.spec.build.bucket_mass) * 9.81;
        expect(std::fabs(sum() / weight - 1) < 0.06, "at rest they bear the machine (of its weight)", sum() / weight);
        expect(most() < 0.13, "near the middle of their travel (m)", most());
        const Field spot{f.x, f.z, f.yaw};
        // Out of the ground's way first, then a mound under one module at a time.
        for (size_t k = 0; k < 4; ++k) {
            g.put(spot.x, spot.z, spot.yaw);
            (void)g.run(1.5);
            std::array<double, 4> before;
            for (size_t i = 0; i < 4; ++i) before[i] = M[i].h;
            const Vec3 pin = M[k].pin;
            for (double a = -2; a <= 2; a += 0.5)
                for (double b : {-0.5, 0.0, 0.5}) {
                    const Vec3 d = g.axis({b, 0, a});
                    g.T().deposit_at(pin.x + d.x, pin.z + d.z, 0.05);
                }
            const auto s = g.run(3);
            double others = 0;
            for (size_t i = 0; i < 4; ++i)
                if (i != k) others = std::max(others, M[i].h - before[i]);
            const char* name[4] = {"front left", "front right", "rear left", "rear right"};
            expect(M[k].h - before[k] > 0.05 && others < 0.6 * (M[k].h - before[k]), std::string("a mound under the ") + name[k] + " one: it goes up alone (m)", M[k].h - before[k]);
            g.steady("  meanwhile", s, 0.99, 0.4, 0.3);
        }
        // Set down over a hole under one corner: that one hangs, bears nothing; the machine stands on.
        const Vec3 c = along(f, 30);
        g.put(c.x, c.z, f.yaw);
        (void)g.run(2);
        const Vec3 pin = M[1].pin;
        g.dig(pin.x, pin.z, f.yaw, 1.3, 3.0, g.T().height_at(pin.x, pin.z) - 1.5);
        auto s = g.run(4);
        g.steady("a hole under the front right one", s, 0.97, 0.6, 0.6);
        expect(M[1].load < 1 && M[1].h < -0.2, "it hangs down (m), bears nothing", M[1].h);
        expect(std::fabs((sum()) / weight - 1) < 0.12, "the others bear the machine", sum() / weight);
        double lands = 0;
        s = g.run(9, [&](double t) { if (t > 6) lands = std::max(lands, M[1].load); return machines::Input{.throttle = 1}; });
        g.steady("driven off the hole", s, 0.9);
        expect(lands > 0.4 * weight / 4, "it bears again (kN)", lands / 1000);
        // Nothing under any of them.
        g.put(f.x, f.z, f.yaw, 1.5);
        double in_air = 0;
        s = g.run(0.35, [&](double) { in_air = std::max(in_air, sum()); return machines::Input{.throttle = 1}; });
        expect(in_air == 0, "all four in the air bear nothing (N)", in_air);
        s = g.run(4);
        expect(s.last_up > 0.99 && std::fabs(sum() / weight - 1) < 0.06, "and land", sum() / weight);
        // Made again as in a new game, or a saved one: it stands as it stood.
        m.restored();
        s = g.run(2);
        expect(s.rise < 0.35 && s.went < 0.05, "put back by a saved game, it does not jump (m/s)", s.rise);
    } else std::printf("(no modules)\n");
}
/// Everything at random, long: no loop of its own making.
void wild(Game& g, const Field& f, uint32_t seed) {
    std::printf("a minute and a half of anything, on bad ground\n");
    for (int k = 0; k < 90; ++k) {
        const Vec3 p = along(f, dice(seed) * 44, (dice(seed) - 0.5) * 24);
        if (dice(seed) < 0.6) g.heap(p.x, p.z, 0.5 + dice(seed) * 2.5);
        else g.dig(p.x, p.z, dice(seed) * 6.28, 0.8, 1.2, g.T().height_at(p.x, p.z) - 0.4 - dice(seed) * 1.1);
    }
    for (int k = 0; k < 14; ++k) {
        const Vec3 p = along(f, dice(seed) * 44, (dice(seed) - 0.5) * 20);
        (void)g.boulders->spawn(p.x, g.T().height_at(p.x, p.z) + 0.8, p.z, 0.3 + dice(seed) * 0.6);
    }
    const Vec3 mid = along(f, 20);
    g.put(mid.x, mid.z, f.yaw, 1.2);
    (void)g.run(2);
    machines::Input c;
    double next = 0;
    auto s = g.run(90, [&](double t) {
        if (t >= next) {
            next = t + 1 + dice(seed) * 4;
            auto pick = [&] { const double r = dice(seed); return r < 0.3 ? -1.0 : r < 0.6 ? 1.0 : r < 0.8 ? 0.0 : dice(seed) * 2 - 1; };
            c = {.throttle = pick(), .steer = pick() * 0.7, .swing = pick(), .boom = pick(), .stick = pick(), .bucket = pick()};
            if (arm_still) c.swing = c.boom = c.stick = c.bucket = 0;
            // Back to the middle when it strays.
            const Vec3 p = g.at();
            if (std::hypot(p.x - mid.x, p.z - mid.z) > 16) {
                Vec3 way{mid.x - p.x, 0, mid.z - p.z}, fwd = g.axis({0, 0, 1});
                c.throttle = way.dot(fwd) > 0 ? 1 : -1;
            }
        }
        return c;
    });
    // Driving alone it stays well upright. Its arm waved about may dig the ground from under it, metres deep: it may slide into
    // that pit and lean more (at any speed: 90 s of it ends on its side in 4 of 42 runs at 9 km/h, in 2 of 42 at 7), but not
    // be thrown about nor out of it.
    expect(s.least_up > (arm_still ? 0.9 : 0.7), "all that time: upright (least up)", s.least_up);
    expect(s.dug_up > (arm_still ? 0.9 : 0.5), "over a pit it dug: not on its side (least up)", s.dug_up);
    expect(s.rise < 2, "all that time: not thrown up (m/s)", s.rise);
    expect(s.tumble < 2, "all that time: no jerk (rad/s of lean)", s.tumble);
    expect(s.sunk < 1.6, "does not sink (m)", s.sunk);
    expect(s.over < 1.8, "nor climb the air (m)", s.over);
    (void)g.run(2);
    s = g.run(5);
    expect(s.spin < 0.1 && s.went < 0.1, "let go, it comes to rest (m)", s.went);
    g.clear();
}
}  // namespace

int main(int argc, char** argv) {
    const std::string own = argc > 1 ? argv[1] : "assets/models", models = argc > 2 ? argv[2] : "../public/models";
    std::string only;
    uint32_t seed = 0;  // --seed N: the random driving from another seed; --top KMH: at another top speed (0: as it was at 7)
    double top = -1;
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--arm-still")) arm_still = true;  // the random driving without the digging
        if (!std::strcmp(argv[k], "--only") && k + 1 < argc) only = argv[k + 1];
        if (!std::strcmp(argv[k], "--seed") && k + 1 < argc) seed = uint32_t(std::atoi(argv[k + 1])), only = "seed";
        if (!std::strcmp(argv[k], "--top") && k + 1 < argc) top = std::atof(argv[k + 1]);
    }
    mapgen::use_highland(true);
    try {
        core::Jobs jobs;
        Game g(jobs, own, models);
        if (top >= 0) g.m().spec.top_speed = top / 3.6;
        // How high it stands: at its door of the hangar.
        (void)g.run(3);
        const Vec3 p = g.at();
        g.stands = p.y - g.T().height_at(p.x, p.z);
        const Field f = find(g, 0, 52, false);
        std::printf("it stands %.2f m high; the field is at %.0f, %.0f\n", g.stands, f.x, f.z);
        auto part = [&](const char* name, auto&& fn) { if (only.empty() || only == name) fn(); };
        part("flat", [&] { flat(g, f); });
        part("rough", [&] { rough(g, f); });
        part("slope", [&] { slope(g); });
        part("rocks", [&] { rocks(g, f); });
        part("trench", [&] { trench(g, f); });
        part("ledge", [&] { ledge(g, f); });
        part("arm", [&] { arm(g, f); });
        part("digs", [&] { digs(g, f); });
        part("springs", [&] { springs(g, f, g.m()); });
        part("wild", [&] { wild(g, f, 23); });
        part("wild2", [&] { wild(g, f, 4711); });
        part("drive", [&] { arm_still = true; wild(g, f, 4711); });
        part("drive2", [&] { arm_still = true; wild(g, f, 90210); });
        if (seed) part("seed", [&] { wild(g, f, seed); });
        part("wild3", [&] { wild(g, f, 90210); });
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    std::printf(bad ? "walker: %d BAD\n" : "walker: all passed\n", bad);
    return bad ? 1 : 0;
}
