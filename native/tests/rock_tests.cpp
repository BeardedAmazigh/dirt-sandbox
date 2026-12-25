// Hard rock in the game (scenery/breaking.hpp): no machine digs it, the rock breaker breaks it into pieces of every size,
// buckets scoop them up and trucks carry and tip them; and each machine goes back to the hangar (Driven::to_hangar).
// Usage: dirt_rock_tests <the game's own models' dir> <the other models' dir> [--verbose] [--only breaker|chisel|chunks|ridge|scoop|slew|haul|hangar|grapple|sorting]
#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "net/protocol.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
#include "scenery/breaking.hpp"
#include "scenery/props.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <tuple>

namespace {
constexpr double STEP = sim::World::STEP;
int bad = 0;
bool verbose = false;
void expect(bool ok, const std::string& what, double v) {
    std::printf("  %-4s %-72s %9.3f\n", ok ? "ok" : "FAIL", what.c_str(), v);
    bad += !ok;
}
struct Game {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<machines::Fleet> fleet;
    std::unique_ptr<scenery::Boulders> boulders;
    std::unique_ptr<scenery::Rocks> rocks;
    std::unique_ptr<machines::Driven> driven;
    std::unique_ptr<scenery::Breaking> breaking;
    machines::Input in;

    Game(core::Jobs& jobs, const std::string& own, const std::string& models) {
        auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 2, {}});
        if (!made) throw std::runtime_error(made.error().message);
        world = std::move(*made);
        auto& W = *world;
        auto& T = W.terrain();
        std::string err;
        const auto pack = render::load_model_pack(models + "/rocks.glb", &err);
        if (!pack) throw std::runtime_error(err);
        std::vector<scenery::RockShape> shapes;
        for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) {
            const auto& g = pack->geo.at("rock" + std::to_string(v));
            shapes.push_back({&g.position, g.position});
        }
        boulders = std::make_unique<scenery::Boulders>(W.physics(), T, shapes, false, scenery::Boulders::GAME_MAX);
        boulders->dug_groups = scenery::Boulders::DUG_DEBRIS;
        rocks = std::make_unique<scenery::Rocks>(W.physics(), T, shapes);
        fleet = machines::build_fleet(T, models, own);
        driven = std::make_unique<machines::Driven>(W, *fleet);
        breaking = std::make_unique<scenery::Breaking>(W.physics(), *boulders, rocks.get());
        for (const auto& e : driven->entries())
            if (e.excavator && e.excavator->spec.hammer)
                e.excavator->on_blow = [this](const three::Vec3& p, const three::Vec3& way) { return breaking->strike(world->terrain(), p, way); };
        W.after_physics = [this](sim::World& w) { boulders->surface(w.terrain(), STEP); breaking->hold(STEP); };
        W.before_step = [this](sim::World&) { driven->step(STEP, in); };
    }
    size_t find(const std::string& name) {
        for (size_t i = 0; i < driven->size(); ++i)
            if (driven->at(i).name == name) return i;
        throw std::runtime_error("no " + name);
    }
    void put(const std::string& name, double x, double z, double yaw) {
        auto* m = driven->at(find(name)).machine.get();
        const float p[7] = {float(x), float(world->terrain().height_at(x, z) + 1.0), float(z), 0, float(std::sin(yaw / 2)), 0, float(std::cos(yaw / 2))};
        (void)world->physics().set_poses(std::span(&m->body, 1), p, true);
        m->restored();
    }
    void run(double seconds, const machines::Input& with = {}) {
        in = with;
        for (int k = 0; k < int(std::lround(seconds / STEP)); ++k) {
            if (auto r = world->frame(STEP); !r) throw std::runtime_error(r.error().message);
            driven->sync();
        }
        in = {};
    }
    double upright(size_t i) {
        float p[7];
        (void)world->physics().read_poses(std::span(&driven->at(i).machine->body, 1), p);
        return 1 - 2 * (double(p[3]) * p[3] + double(p[5]) * p[5]);
    }
    /// Pieces inside a box of `m`'s frame.
    int inside(const machines::Mat4& frame, const double (&lo)[3], const double (&hi)[3]) {
        const auto inv = frame.inverse();
        const auto& p = boulders->read_poses();
        int n = 0;
        for (size_t i = 0; i < boulders->items.size(); ++i) {
            machines::Vec3 v{p[i * 7], p[i * 7 + 1], p[i * 7 + 2]};
            v.apply_matrix4(inv);
            n += v.x > lo[0] && v.x < hi[0] && v.y > lo[1] && v.y < hi[1] && v.z > lo[2] && v.z < hi[2];
        }
        return n;
    }
};

void breaker(Game& g) {
    std::printf("the rock breaker\n");
    auto& T = g.world->terrain();
    using Terrain = sim::World::Terrain;
    // Bare rock level enough to stand by, out of the hangar's way.
    double at[3] = {0, 0, 0}, best = 1e9;
    for (double z = -235; z < 235; z += 3)
        for (double x = -235; x < 235; x += 3) {
            if (T.height_at(x, z + 8) - T.rock_at(x, z + 8) > 0.01) continue;
            double lo = 1e9, hi = -1e9;
            int rock = 0;
            for (double dz = -4; dz <= 4; dz += 1)
                for (double dx = -3; dx <= 3; dx += 1) {
                    const double h = T.height_at(x + dx, z + dz);
                    lo = std::min(lo, h); hi = std::max(hi, h);
                }
            const double mid = T.height_at(x, z);
            for (double dz = 6; dz <= 9; dz += 1)
                for (double dx = -3; dx <= 3; dx += 1) {
                    const double h = T.height_at(x + dx, z + dz);
                    rock += h - T.rock_at(x + dx, z + dz) < 0.01 && h < mid + 7 && h > mid - 1.5;
                }
            if (rock > 18 && hi - lo < best) { best = hi - lo; at[0] = x; at[1] = z; }
        }
    std::printf("    at %.0f %.0f, uneven by %.2f m\n", at[0], at[1], best);
    const int ix = int(Terrain::to_grid(at[0])), iz = int(Terrain::to_grid(at[1] + 8));
    expect(T.take(ix, iz, 1) == 0, "no machine digs rock (m3 taken)", 0);
    g.put("breaker", at[0], at[1], 0);
    const size_t b = g.find("breaker");
    g.driven->select(b);
    auto& m = *g.driven->at(b).excavator;
    auto point = [&] { machines::Vec3 v = m.rig.tip_local; return v.apply_matrix4(m.rig.rig.at(m.rig.bucket).world); };
    g.run(2);
    const size_t had = g.boulders->items.size();
    g.run(0.2, {.aux1 = 1});
    expect(m.hammering, "T starts the hammer", m.hammering);
    // Down on the rock, and along it, as a player works.
    for (int k = 0; k < 6; ++k) {
        for (int j = 0; j < 30; ++j) {
            const auto tip = point();
            const double over = tip.y - T.height_at(tip.x, tip.z);
            if (verbose && k == 0) std::printf("    over %.2f rock %.2f boom %.1f stalled %d\n", over, tip.y - T.rock_at(tip.x, tip.z), m.boom_j.angle * 57.3, m.stalled_by);
            g.run(0.1, {.boom = over > 0.0 || m.striking <= 0 ? -0.6 : -0.15});
        }
        if (verbose) { const auto p = point(); std::printf("    tip %.2f %.2f %.2f ground %.2f boom %.1f stick %.1f blows %d broken %.3f pieces %d\n", p.x, p.y, p.z, T.height_at(p.x, p.z), m.boom_j.angle * 57.3, m.stick_j.angle * 57.3, m.blows, g.breaking->broken, g.breaking->pieces); }
        g.run(0.6, {.boom = 0.8});
        g.run(0.7, {.swing = k % 2 ? -0.6 : 0.6, .stick = k % 2 ? 0.5 : 0});
    }
    g.run(0.2, {.aux1 = -1});
    expect(!m.hammering, "G stops it", m.hammering);
    expect(m.blows > 60, "blows struck", m.blows);
    expect(g.breaking->broken > 0.8, "rock broken out in about 25 s (m3)", g.breaking->broken);
    expect(g.breaking->pieces > 6, "pieces of rock lying there", g.breaking->pieces);
    double small_ = 9, big = 0;
    for (size_t i = had; i < g.boulders->items.size(); ++i) { small_ = std::min(small_, g.boulders->items[i].size); big = std::max(big, g.boulders->items[i].size); }
    expect(small_ < 0.25 && big <= scenery::Breaking::PIECE_MAX * 1.3 && big / small_ > 1.4, "from the smallest to the biggest (radius, x)", big / small_);
    const double up = m.root.e[5];
    expect(up > 0.95, "the machine stands (cos of its tilt)", up);
    expect(std::fabs(g.breaking->made + g.breaking->owed() - g.breaking->broken) < 1e-6, "its pieces add up to it (m3)", g.breaking->made + g.breaking->owed());
    g.run(3);
    double fast = 0;
    for (const auto& it : g.boulders->items) {
        std::vector<float> v(6);
        (void)g.world->physics().read_velocities(std::span(&it.body, 1), v);
        fast = std::max(fast, double(std::hypot(v[0], v[1], v[2])));
    }
    expect(fast < 3, "then everything lies still (fastest, m/s)", fast);
}

/// Loose and bedded rocks break only where the point touches, and nothing of them is lost.
void chisel(Game& g) {
    std::printf("the chisel's point on a rock\n");
    auto& T = g.world->terrain();
    auto& B = *g.boulders;
    auto total = [&] { double v = 0; for (const auto& it : B.items) v += B.volume(it); return v; };
    constexpr double CX = 60, CZ = 42;  // the hangar's apron: level
    auto mass = [&](DirtBody b) { return double((*g.world->physics().read_mass_props(b))[0]); };
    // A big boulder, poked on one side, then all over.
    const auto* it = B.chip(CX, T.height_at(CX, CZ) + 1.2, CZ, 1.1, 0, 0, 0);
    DirtBody rock = it->body;
    g.run(3);
    const auto t0 = std::chrono::steady_clock::now();
    g.run(2);
    const double quiet = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 120;
    std::printf("    a step at rest takes %.2f ms\n", quiet);
    const double all = total(), one = B.volume(B.items.back());
    expect(std::fabs(mass(rock) / 2600 / one - 1) < 0.01, "its volume is its body's", mass(rock) / 2600);
    // Down onto it from above, `off` from its middle: where the point first touches.
    auto poke = [&](double x, double z) {
        for (double y = T.height_at(x, z) + 4; y > T.height_at(x, z) - 0.2; y -= 0.05)
            if (const size_t n = B.items.size(); g.breaking->strike(T, {x, y, z}, {0, -1, 0})) return std::pair{y, B.items.size() != n};
        return std::pair{-1e9, false};
    };
    {
        expect(!g.breaking->strike(T, {CX, T.height_at(CX, CZ) + 4, CZ}, {0, -1, 0}), "a blow over it does nothing", 0);
        const float* p = &B.read_poses()[(B.items.size() - 1) * 7];
        const double x = p[0] + 0.45, z = p[2];
        int blows = 0;
        double y = 0;
        for (bool broke = false; blows < 20 && !broke; ++blows) std::tie(y, broke) = poke(x, z);
        expect(blows >= 3 && blows < 8, "blows on one spot before it gives", blows);
        // The biggest part is still most of it, where it was; the pieces lie round the point.
        const auto& q = B.read_poses();
        double big = 0, off = 0, farthest = 0;
        size_t rest = 0;
        for (size_t i = 0; i < B.items.size(); ++i) if (B.items[i].solid && B.volume(B.items[i]) > big) { big = B.volume(B.items[i]); rest = i; }
        for (size_t i = 0; i < B.items.size(); ++i)
            if (B.items[i].solid && i != rest) { off += B.volume(B.items[i]); farthest = std::max(farthest, double(std::hypot(q[i * 7] - x, q[i * 7 + 1] - y, q[i * 7 + 2] - z))); }
        expect(big / one > 0.75 && off > 0.02, "the rock stays, but for what broke off (its share)", big / one);
        expect(farthest < 0.9, "which was at the point (m)", farthest);
        expect(std::fabs(total() - all) < 1e-6 * all, "and no rock is lost (m3)", total() - all);
        g.run(2);
    }
    int blows = 0;
    const auto from = std::chrono::steady_clock::now();
    for (; blows < 400; ++blows) {
        // The biggest one left, at some place of it.
        double big = 0;
        size_t k = 0;
        for (size_t i = 0; i < B.items.size(); ++i) if (B.items[i].solid && B.volume(B.items[i]) > big) { big = B.volume(B.items[i]); k = i; }
        if (big < 0.15) break;
        // The point brought down onto one of its cells.
        const float* p = &B.read_poses()[k * 7];
        const auto& S = *B.items[k].solid;
        const three::Quat q{p[3], p[4], p[5], p[6]};
        three::Vec3 at = S.cells[size_t(blows / 5) % S.cells.size()].moments().second;
        at.apply_quaternion(q).add(three::Vec3{p[0], p[1], p[2]});
        for (at.y += 3;; at.y -= 0.03) {
            three::Vec3 l{at.x - p[0], at.y - p[1], at.z - p[2]};
            if (S.outside(l.apply_quaternion(three::Quat{-q.x, -q.y, -q.z, q.w})) < 0.05) break;
        }
        g.breaking->strike(T, at, {0, -1, 0});
        if (verbose && blows % 25 == 0) std::printf("    blow %d: the biggest %.2f m3, %zu rocks\n", blows, big, B.items.size());
        g.run(0.15);
    }
    int parts = 0;
    size_t cells = 0;
    double least = 1e9;
    const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count() / three::jmax(1, blows * 9);
    expect(took < quiet + 5, "a step takes not too long meanwhile (ms)", took);
    for (const auto& i : B.items) if (i.solid) { ++parts; cells = std::max(cells, i.solid->cells.size()); least = std::min(least, i.solid->volume); }
    expect(blows < 400 && parts > 12, "all of it broken small, in so many blows", blows);
    expect(least > 5e-4, "no crumbs (the least, m3)", least);
    std::printf("    %d parts, at most %zu cells in one, the least %.5f m3\n", parts, cells, least);
    expect(std::fabs(total() - all) < 1e-6 * all, "and no rock is lost (m3)", total() - all);
    double weight = 0;
    for (const auto& i : B.items) if (i.solid) weight += mass(i.body);
    expect(std::fabs(weight / 2600 / one - 1) < 0.01, "their weight is the rock's (share)", weight / 2600 / one);
    g.run(4);
    double fast = 0, low = 0;
    const auto& q = B.read_poses();
    for (size_t i = 0; i < B.items.size(); ++i) {
        if (!B.items[i].solid) continue;
        float v[6];
        (void)g.world->physics().read_velocities(std::span(&B.items[i].body, 1), v);
        fast = std::max(fast, double(std::hypot(v[0], v[1], v[2])));
        low = std::min(low, q[i * 7 + 1] - T.height_at(q[i * 7], q[i * 7 + 2]));
    }
    expect(fast < 0.3, "they lie still (fastest, m/s)", fast);
    expect(low > -0.1, "on the ground (lowest, m)", low);
    // As bytes, and back.
    for (const auto& i : B.items)
        if (i.solid) {
            net::Writer w;
            i.solid->write(w);
            net::Reader r(std::span<const uint8_t>(w.out));
            const auto back = scenery::RockSolid::read(r);
            if (!back || !r.done() || std::fabs(back->volume / i.solid->volume - 1) > 0.002) { expect(false, "a rock's bytes read back", back ? back->volume / i.solid->volume : 0); break; }
        }
    // With the machine itself: its chisel brought down on a boulder before it.
    {
        const size_t b = g.find("breaker");
        const double X = CX - 40;
        g.driven->select(b);
        g.put("breaker", X, CZ, 0);
        auto& m = *g.driven->at(b).excavator;
        g.run(2, {.boom = 0.5});
        machines::Vec3 tip = m.rig.tip_local;
        tip.apply_matrix4(m.rig.rig.at(m.rig.bucket).world);
        const double T0 = T.height_at(tip.x, tip.z);
        if (tip.y < T0 + 2.4) g.run(2, {.boom = 0.8});
        const auto* k = B.chip(tip.x, T0 + 1, tip.z, 1.0, 0, 0, 0);
        const DirtBody body = k->body;
        const double before = total();
        g.run(2.5);
        const int split = g.breaking->split;
        g.run(0.2, {.aux1 = 1});
        for (int n = 0; n < 80 && g.breaking->split < split + 3; ++n) {
            g.run(0.1, {.boom = -0.35});
            if (verbose && n % 10 == 0) {
                machines::Vec3 v = m.rig.tip_local;
                v.apply_matrix4(m.rig.rig.at(m.rig.bucket).world);
                float p[7];
                const bool there = g.world->physics().read_poses(std::span(&body, 1), p).has_value();
                std::printf("    tip %.2f over the ground, %.2f from the rock's middle; stalled %d striking %.1f splits %d\n", v.y - T0, there ? std::hypot(v.x - p[0], v.y - p[1], v.z - p[2]) : 0, m.stalled_by, m.striking, g.breaking->split - split);
            }
        }
        g.run(0.2, {.aux1 = -1});
        expect(g.breaking->split >= split + 2, "the machine's chisel breaks a boulder up (chunks in 8 s)", g.breaking->split - split);
        expect(std::fabs(total() - before) < 1e-6 * before, "and no rock is lost (m3)", total() - before);
        expect(m.root.e[5] > 0.95, "the machine stands", m.root.e[5]);
    }
    // A bedded one: its rest stays in the ground.
    const auto rock0 = g.rocks->placed[0];
    const double was = B.unit_volume(rock0.variant) * std::pow(rock0.size, 3), before = total();
    int k = 0;
    for (; k < 40 && !g.rocks->gone[0]; ++k) poke(rock0.x + 0.2, rock0.z);
    expect(g.rocks->gone[0] && k >= 4, "a bedded rock takes so many", k);
    int held = 0;
    double rest = 0;
    for (const auto& i : B.items) if (i.fixed) { ++held; rest = i.solid->volume; }
    expect(held == 1 && rest / was > 0.6, "the rest of it stays in the ground (share)", rest / was);
    expect(std::fabs(total() - before - was) < 1e-6 * was, "no rock is lost of it (m3)", total() - before - was);
}

/// Rocks of every shape and size struck all over, bedded and loose: what comes off is never a big block of its own.
void chunks(Game& g) {
    std::printf("what comes off big rocks\n");
    auto& T = g.world->terrain();
    auto& B = *g.boulders;
    scenery::Rng r(77);
    uint32_t first = 0;  // the ids from here on are this test's
    for (const auto& it : B.items) first = std::max(first, it.id + 1);
    // Bedded ones, the biggest first, each struck from above and from its sides till little of it stands.
    std::vector<size_t> order;
    for (size_t i = 0; i < g.rocks->placed.size(); ++i) order.push_back(i);
    auto was = [&](size_t i) { return B.unit_volume(g.rocks->placed[i].variant) * std::pow(g.rocks->placed[i].size, 3); };
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return was(a) > was(b); });
    double worst = 0, worst_of = 0, lost = 0, slowest = 0;
    int breaks = 0, over = 0, most = 0, blows = 0;
    size_t cells = 0;
    auto loose_ones = [&] { std::map<uint32_t, bool> v; for (const auto& it : B.items) v[it.id] = !it.fixed; return v; };
    auto bedded = [&] { double v = 0; for (size_t i = 0; i < g.rocks->placed.size(); ++i) if (!g.rocks->gone[i]) v += was(i); return v; };
    // One blow on the rock at (x, y, z), `reach` big, from a side: true when it broke.
    auto blow = [&](const three::Vec3& mid, double reach, const three::Vec3& from, double of) {
        const auto before = loose_ones();
        const int split = g.breaking->split;
        const auto t0 = std::chrono::steady_clock::now();
        for (double d = reach * 1.6; d > 0; d -= 0.04) {
            const three::Vec3 at{mid.x + from.x * d, mid.y + from.y * d, mid.z + from.z * d};
            if (g.breaking->strike(T, at, {-from.x, -from.y, -from.z})) break;
        }
        ++blows;
        if (g.breaking->split == split) return;
        slowest = std::max(slowest, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        ++breaks;
        // New ones that lie loose came off; of a loose rock, all but what is left of it, the biggest.
        std::vector<double> fresh;
        for (const auto& it : B.items) if (!before.count(it.id)) { if (!it.fixed) fresh.push_back(B.volume(it)); cells = std::max(cells, it.solid ? it.solid->cells.size() : 0); }
        std::sort(fresh.begin(), fresh.end(), [](double a, double b) { return a > b; });
        bool loose = false;  // (a boulder of the map's may lie in the way of the blow)
        for (const auto& [id, was_loose] : before)
            if (was_loose && std::none_of(B.items.begin(), B.items.end(), [&](const auto& it) { return it.id == id; })) loose = true;
        if (loose && !fresh.empty()) fresh.erase(fresh.begin());
        most = std::max(most, int(fresh.size()));
        if (verbose && !fresh.empty() && fresh[0] > 0.12) std::printf("    of %.2f m3: %.2f came off, %zu parts\n", of, fresh[0], fresh.size());
        if (!fresh.empty() && fresh[0] > scenery::Breaking::CHUNK * 1.0001) ++over;
        if (!fresh.empty() && fresh[0] > worst) { worst = fresh[0]; worst_of = of; }
    };
    auto total = [&] { double v = -g.breaking->made;  /* (a blow beside it crushes the ground's own rock) */ for (const auto& it : B.items) v += B.volume(it); return v; };
    for (size_t n = 0; n < 24 && n < order.size(); ++n) {
        const size_t i = order[n * std::max<size_t>(1, order.size() / 60)];
        const auto q = g.rocks->placed[i];
        const double of = was(i), had = total() + bedded();
        three::Vec3 way{0, 1, 0};
        for (int k = 0; k < 120; ++k) {
            if (k % 5 == 0) {
                const double a = r() * 6.2832, up = 0.25 + 0.75 * r();
                way = {std::cos(a) * std::sqrt(1 - up * up), up, std::sin(a) * std::sqrt(1 - up * up)};
            }
            blow({q.x, q.y, q.z}, q.size * 1.8, way, of);
        }
        lost = std::max(lost, std::fabs(total() + bedded() - had));
        if (verbose) std::printf("    rock %zu of %.2f m3: %.4f lost, %zu items\n", i, of, had - total() - bedded(), B.items.size());
        while (!B.items.empty() && B.items.back().solid) B.remove(B.items.size() - 1);
    }
    // Loose boulders of every size, struck the same way.
    for (const double size : {0.5, 0.8, 1.1, 1.4}) {
        constexpr double CX = 60, CZ = 42;
        const auto* it = B.chip(CX, T.height_at(CX, CZ) + size * 1.1, CZ, size, 0, 0, 0);
        const double of = B.volume(*it), had = total();
        g.run(2);
        for (int k = 0; k < 90; ++k) {
            size_t big = B.items.size();
            double v = scenery::Breaking::CHUNK;
            for (size_t i = 0; i < B.items.size(); ++i)
                if (!B.items[i].fixed && B.items[i].id >= first && B.volume(B.items[i]) > v) { v = B.volume(B.items[i]); big = i; }
            if (big == B.items.size()) break;
            const float* p = &B.read_poses()[big * 7];
            const double a = double(k / 4) * 2.4;
            blow({p[0], p[1], p[2]}, size * 1.8, {std::cos(a) * 0.6, 0.8, std::sin(a) * 0.6}, of);
            if (k % 4 == 3) g.run(0.1);
        }
        lost = std::max(lost, std::fabs(total() - had));
        while (!B.items.empty() && B.items.back().id >= first) B.remove(B.items.size() - 1);
    }
    expect(breaks > 200, "breaks looked at", breaks);
    std::printf("    the biggest rock %.2f m3; at most %zu cells in one, %d parts in one break, the slowest break %.1f ms\n", was(order[0]), cells, most, slowest);
    expect(over == 0, "breaks that let a big block go", over);
    expect(worst <= scenery::Breaking::CHUNK * 1.0001, "the biggest that came off (m3)", worst);
    expect(lost < 1e-6, "no rock is lost (m3)", lost);
    (void)worst_of;
}

/// The ridge across the canal's way (mapgen's ridge_depth), broken from the river's side of it.
void ridge(Game& g) {
    std::printf("the ridge across the canal\n");
    auto& T = g.world->terrain();
    const double cx = -107, cz = -101, yaw = std::atan2(-4.0, -6.0);
    double crest = -1e9;
    for (double u = -3; u <= 3; u += 0.25) crest = std::max(crest, T.rock_at(cx + u * std::sin(yaw), cz + u * std::cos(yaw)));
    expect(crest > mapgen::lake_at(cx, cz).level + 0.5, "it stands over the lake (m)", crest - mapgen::lake_at(cx, cz).level);
    g.put("breaker", cx - 6.4 * std::sin(yaw), cz - 6.4 * std::cos(yaw), yaw);
    const size_t b = g.find("breaker");
    g.driven->select(b);
    auto& m = *g.driven->at(b).excavator;
    g.run(2);
    g.run(0.2, {.aux1 = 1});
    const double had = g.breaking->broken;
    for (int k = 0; k < 6; ++k) {
        g.run(3, {.boom = -0.5});
        g.run(0.6, {.boom = 0.8});
        g.run(0.7, {.swing = k % 2 ? -0.6 : 0.6, .stick = k % 2 ? 0.4 : 0});
    }
    g.run(0.2, {.aux1 = -1});
    expect(g.breaking->broken - had > 1, "26 s of work on it (m3 broken)", g.breaking->broken - had);
    expect(m.root.e[5] > 0.9, "the machine stands upright", m.root.e[5]);
}
/// The arm slews at its own speed whatever rock lies in the bucket: pieces of every size, wedged between its sides, a tonne
/// or more of them, the arm drawn in or reaching out.
void slew(Game& g) {
    std::printf("the arm slews with broken rock in the bucket\n");
    constexpr double CX = 60, CZ = 42, D = 57.29578;
    int at = 0;
    for (const std::string name : {"excavator", "excavator90"}) {
        const bool big = name == "excavator90";
        const size_t i = g.find(name);
        g.driven->select(i);
        g.put(name, big ? CX + 34 : CX - 32, CZ, 0);
        auto& m = *g.driven->at(i).excavator;
        auto go = [&](double boom, double stick, double bucket, double seconds) {
            auto lever = [](double to, double now) { return std::clamp((to - now) / 4, -1.0, 1.0); };
            for (int k = 0; k < int(seconds * 10); ++k) g.run(0.1, {.boom = lever(boom, m.boom_j.angle * D), .stick = lever(stick, m.stick_j.angle * D), .bucket = lever(bucket, m.bucket_j.angle * D)});
        };
        const auto& S = m.bucket_h.shape;
        for (const double size : {0.2, 0.32, 0.45, 0.62}) {
            const double roll = big ? -150 : -110;
            go(25, -100, roll, at % 4 ? 5 : 7);
            std::vector<DirtBody> mine;
            for (int k = 0; k < (size < 0.25 ? 10 : size < 0.4 ? 5 : size < 0.5 ? 3 : 2); ++k) {
                machines::Vec3 mid{S.cx, 0, 0};
                for (const auto& p : S.hull) { mid.y += p.x / double(S.hull.size()); mid.z += p.y / double(S.hull.size()); }
                mid.apply_matrix4(m.bucket_h.world);
                if (auto* r = g.boulders->chip(mid.x + (k % 3 - 1) * 0.3, mid.y + 0.9 + size, mid.z, size, 0, -1.5, 0)) mine.push_back(r->body);
                g.run(0.4);
            }
            // Reaching out, the bucket kept rolled in.
            go(25, -75, roll + 5, 3);
            g.run(1);
            // (One that fell beside it would be pushed along the ground: another matter.)
            std::erase_if(mine, [&](DirtBody b) {
                float c[3];
                (void)g.world->physics().read_world_com(std::span(&b, 1), c);
                if (machines::lies_in(m.bucket_h, {c[0], c[1], c[2]})) return false;
                for (size_t k = 0; k < g.boulders->items.size(); ++k)
                    if (g.boulders->items[k].body == b) { g.boulders->remove(k); break; }
                return true;
            });
            int in = 0;
            double mass = 0;
            for (const DirtBody b : mine) {
                float c[3];
                (void)g.world->physics().read_world_com(std::span(&b, 1), c);
                if (!machines::lies_in(m.bucket_h, {c[0], c[1], c[2]})) continue;
                ++in;
                mass += (*g.world->physics().read_mass_props(b))[0];
            }
            double least = 1e9;
            int stalls = 0;
            for (const double way : {1.0, -1.0}) {
                const double from = m.swing.angle;
                for (int k = 0; k < 25; ++k) {
                    g.run(0.1, {.swing = way});
                    stalls += (m.stalled_by & 2) != 0;
                }
                least = std::min(least, std::fabs(m.swing.angle - from));
                g.run(1.5);
            }
            const double free = m.swing.speed * 2.5 - 0.5 * m.swing.speed * m.swing.speed / m.swing.accel;
            char what[160];
            std::snprintf(what, sizeof what, "%s, %d pieces of %.2f m, %.1f t (stalls %d): slews", name.c_str(), in, size, mass / 1000, stalls);
            expect(in > 0 && least > 0.95 * free, what, least / free);
            go(25, -70, 10, 5);
            for (const DirtBody b : mine)
                for (size_t k = 0; k < g.boulders->items.size(); ++k)
                    if (g.boulders->items[k].body == b) { g.boulders->remove(k); break; }
            ++at;
        }
    }
}
void scoop(Game& g) {
    std::printf("buckets pick rocks up\n");
    auto& T = g.world->terrain();
    constexpr double CX = 60, CZ = 42;  // the hangar's apron: level
    {
        const size_t i = g.find("loader");
        g.driven->select(i);
        g.put("loader", CX, CZ, 0);
        auto& m = *g.driven->at(i).loader;
        g.run(2, {.boom = -1});
        for (int k = 0; k < 14; ++k) g.boulders->chip(CX + (k % 5 - 2) * 0.55, T.height_at(CX, CZ) + 0.4 + 0.3 * (k / 5), CZ + 6.5 + (k / 5) * 0.6, 0.17 + 0.012 * k, 0, 0, 0);
        g.run(1.5, {.boom = -1});
        g.run(3.2, {.throttle = 0.45, .boom = -0.3});
        g.run(1.5, {.throttle = 0.15, .bucket = -1});
        g.run(3, {.boom = 1, .bucket = -0.2});
        g.run(1.5);
        const auto& p = g.boulders->read_poses();
        int up = 0;
        for (size_t k = 0; k < g.boulders->items.size(); ++k) up += std::hypot(p[k * 7] - m.root.e[12], p[k * 7 + 2] - m.root.e[14]) < 7 && p[k * 7 + 1] > T.height_at(CX, CZ) + 1.2;
        expect(up >= 3, "the loader lifts rocks in its bucket", up);
        // And tips them out.
        if (verbose) std::printf("    arm %.2f bucket %.2f\n", m.arm, m.tilt);
        g.run(4, {.bucket = 1});
        if (verbose) std::printf("    arm %.2f bucket %.2f\n", m.arm, m.tilt);
        const auto& q = g.boulders->read_poses();
        int left = 0;
        for (size_t k = 0; k < g.boulders->items.size(); ++k) left += std::hypot(q[k * 7] - m.root.e[12], q[k * 7 + 2] - m.root.e[14]) < 7 && q[k * 7 + 1] > T.height_at(CX, CZ) + 1.2;
        expect(left <= 1, "and tips them out (left)", left);
    }
    for (const std::string name : {"excavator", "excavator90"}) {
        const bool big = name == "excavator90";
        const size_t i = g.find(name);
        g.driven->select(i);
        const double x0 = big ? CX + 34 : CX - 32;
        g.put(name, x0, CZ, 0);
        auto& m = *g.driven->at(i).excavator;
        auto go = [&](double boom, double stick, double bucket, double seconds) {
            constexpr double D = 57.29578;
            auto lever = [](double to, double now) { return std::clamp((to - now) / 4, -1.0, 1.0); };
            for (int k = 0; k < int(seconds * 10); ++k) g.run(0.1, {.boom = lever(boom, m.boom_j.angle * D), .stick = lever(stick, m.stick_j.angle * D), .bucket = lever(bucket, m.bucket_j.angle * D)});
        };
        // Rolled in till its mouth looks up, held up.
        const auto& S = m.bucket_h.shape;
        machines::Vec3 mid, up;
        double best = -2, roll = -140;
        for (double b = -60; b >= -160; b -= 10) {
            go(25, -100, b, b == -60 ? 4 : 0.8);
            double ly = 0, lz = 0;
            for (const auto& p : S.hull) { ly += p.x / double(S.hull.size()); lz += p.y / double(S.hull.size()); }
            const auto &a = S.hull[size_t(S.mouth_edge)], &c = S.hull[(size_t(S.mouth_edge) + 1) % S.hull.size()];
            const auto world = m.bucket_h.world;
            mid = {S.cx, ly, lz};
            mid.apply_matrix4(world);
            up = {S.cx, (a.x + c.x) / 2, (a.y + c.y) / 2};
            up.apply_matrix4(world).sub(mid).normalize();
            if (up.y > best) { best = up.y; roll = b; }
        }
        go(25, -100, roll, 3);
        if (verbose) std::printf("    mouth up %.2f at %.0f\n", best, roll);
        // Dropped in, as from a heap.
        mid = {S.cx, 0, 0};
        for (const auto& p : S.hull) { mid.y += p.x / double(S.hull.size()); mid.z += p.y / double(S.hull.size()); }
        mid.apply_matrix4(m.bucket_h.world);
        const int n = big ? 8 : 5;
        for (int k = 0; k < n; ++k) { g.boulders->chip(mid.x + (k % 3 - 1) * 0.35, mid.y + (big ? 1.5 : 1.0), mid.z, big ? 0.24 : 0.17, 0, -1, 0); g.run(0.35); }
        g.run(1.5);
        auto held = [&] {
            mid = {S.cx, 0, 0};
            for (const auto& p : S.hull) { mid.y += p.x / double(S.hull.size()); mid.z += p.y / double(S.hull.size()); }
            mid.apply_matrix4(m.bucket_h.world);
            const auto& p = g.boulders->read_poses();
            int h = 0;
            for (size_t k = 0; k < g.boulders->items.size(); ++k) h += std::hypot(p[k * 7] - mid.x, p[k * 7 + 1] - mid.y, p[k * 7 + 2] - mid.z) < (big ? 2.2 : 1.4);
            return h;
        };
        const int in = held();
        if (verbose) {
            const auto& p = g.boulders->read_poses();
            std::printf("    mid %.2f %.2f %.2f\n", mid.x, mid.y, mid.z);
            for (size_t k = g.boulders->items.size() - size_t(n); k < g.boulders->items.size(); ++k) std::printf("      %.2f %.2f %.2f\n", p[k * 7], p[k * 7 + 1], p[k * 7 + 2]);
        }
        expect(in >= n / 2, name + " holds rocks in its bucket", in);
        g.run(1.5, {.swing = 0.7});
        g.run(1.5, {.swing = -0.7});
        // Loaded, it slews as far as it does empty.
        {
            g.run(1);
            const double from = m.swing.angle;
            g.run(4, {.swing = 1});
            const double turned = std::fabs(m.swing.angle - from), free = m.swing.speed * 4 - 0.5 * m.swing.speed * m.swing.speed / m.swing.accel;
            expect(turned > 0.95 * free, name + " slews with rocks in its bucket (of what it does empty)", turned / free);
            g.run(4, {.swing = -1});
            g.run(0.6);
        }
        expect(held() >= in - 1, name + " still holds them after swinging", held());
        go(25, -70, 10, 7);
        if (verbose) std::printf("    boom %.0f stick %.0f bucket %.0f\n", m.boom_j.angle * 57.3, m.stick_j.angle * 57.3, m.bucket_j.angle * 57.3);
        expect(held() <= 1, name + " tips them out (left)", held());
    }
}

void haul(Game& g) {
    std::printf("trucks carry them\n");
    auto& T = g.world->terrain();
    int lane = 0;
    for (const std::string name : {"truck", "hauler"}) {
        const size_t i = g.find(name);
        g.driven->select(i);
        const double x0 = 40 + 30 * lane++, z0 = 34;
        g.put(name, x0, z0, 0);
        auto& m = dynamic_cast<machines::DumpTruck&>(*g.driven->at(i).machine);
        g.run(1.5);
        const auto& s = m.rig.bed;
        const double lo[3] = {-s.half_w - 0.3, s.bottom_y, s.z_tail - 0.4}, hi[3] = {s.half_w + 0.3, s.front_top + 1.2, s.z_front + 0.3};
        auto in = [&] { return g.inside(m.rig.rig.at(m.rig.body).world, lo, hi); };
        const auto frame = m.rig.rig.at(m.rig.body).world;
        for (int k = 0; k < 12; ++k) {
            machines::Vec3 p{(k % 3 - 1) * s.half_w * 0.55, s.wall_top + 0.6, s.z_ramp + (s.z_front - s.z_ramp) * (0.2 + 0.2 * (k / 3))};
            p.apply_matrix4(frame);
            g.boulders->chip(p.x, p.y, p.z, 0.2 + 0.02 * k, 0, -1, 0);
            g.run(0.2);
        }
        g.run(2);
        const int loaded = in();
        expect(loaded >= 11, name + ": rocks lie in the bed", loaded);
        const auto a = m.translation();
        g.run(4, {.throttle = 0.6});
        g.run(2.5);
        const auto b = m.translation();
        expect(std::hypot(b[0] - a[0], b[2] - a[2]) > 6, name + ": drives (m)", std::hypot(b[0] - a[0], b[2] - a[2]));
        expect(in() >= loaded - 1, name + ": they are still in it", in());
        g.run(9, {.boom = 1});
        g.run(1);
        const double up = m.root.e[5];
        expect(in() <= 1, name + ": tipped out (left)", in());
        expect(up > 0.97, name + ": stands (cos of its tilt)", up);
        (void)T;
    }
}

void hangar(Game& g) {
    std::printf("back to the hangar\n");
    g.run(1);
    int homes = 0, spread = 0;
    double worst = 0, sunk = 0;
    for (size_t i = 0; i < g.driven->size(); ++i) {
        auto& e = g.driven->at(i);
        const auto home = e.machine->translation();
        // Away, on the meadow, and back with its bay free.
        g.put(e.name, -30 - double(i % 4) * 4, -36, 0.7);
        g.run(0.5);
        if (!g.driven->to_hangar(i, g.world->terrain())) { expect(false, e.name + ": finds a place", 0); continue; }
        g.run(1.2);
        const auto t = e.machine->translation();
        const double off = std::hypot(t[0] - home[0], t[2] - home[2]);
        worst = std::max(worst, off);
        sunk = std::max(sunk, std::fabs(t[1] - home[1]));
        homes += off < 1;
        if (off >= 1) std::printf("    %s: %.2f m from its bay\n", e.name.c_str(), off);
    }
    expect(homes == int(g.driven->size()), "machines back in their own bays", homes);
    expect(sunk < 0.4, "standing as they first stood (m)", sunk);
    // The bays taken: each in turn finds its place taken by another, and gets a free one.
    for (const std::string name : {"excavator", "crane MC-60", "transporter", "walker", "truck", "breaker", "rock handler"}) {
        const size_t i = g.find(name), other = g.find("car");
        const std::array<double, 3> home{g.driven->at(i).home.x, 0, g.driven->at(i).home.z};
        // (The transporter goes as a whole: its trailer, left behind, would be dragged through the others.)
        if (name != "transporter") g.put(name, -40, -36, 0.7);
        g.put("car", home[0], home[2], 0);
        g.run(0.5);
        const bool ok = g.driven->to_hangar(i, g.world->terrain());
        g.run(1.5);
        const auto t = g.driven->at(i).machine->translation();
        const double off = std::hypot(t[0] - home[0], t[2] - home[2]);
        using H = mapgen::HangarSite;
        const bool on_pad = std::fabs(t[0] - H::CX) < H::HX && std::fabs(t[2] - H::CZ) < H::HZ + 4;  // (before the first one, the transporter's cab is past the edge)
        const bool before = std::fabs(t[0] - home[0]) < 0.6 && t[2] > home[2] + 3;
        double nearest = 1e9;
        for (size_t k = 0; k < g.driven->size(); ++k)
            if (k != i) { const auto o = g.driven->at(k).machine->translation(); nearest = std::min(nearest, std::hypot(o[0] - t[0], o[2] - t[2])); }
        expect(ok && before && on_pad && nearest > 3 && g.upright(i) > 0.97, name + ": its bay taken, it stands right in front (m away)", off);
        spread += ok;
        (void)g.driven->to_hangar(other, g.world->terrain());
        g.run(0.3);
        (void)g.driven->to_hangar(i, g.world->terrain());
        g.run(0.3);
    }
}

/// The rock handler's driver: arms by angle, the grapple by height over the ground.
struct Handler {
    Game& g;
    machines::Excavator& m;
    size_t i;
    static constexpr double D = 57.29578;
    Handler(Game& game, double x, double z) : g(game), m(*game.driven->at(game.find("rock handler")).excavator), i(game.find("rock handler")) {
        g.driven->select(i);
        g.put("rock handler", x, z, 0);
        g.run(1);
    }
    static double lever(double to, double now) { return std::clamp((to - now) / 4, -1.0, 1.0); }
    void arm(double boom, double stick, double seconds, double aux1 = 0) {
        for (int k = 0; k < int(seconds * 10); ++k) g.run(0.1, {.boom = lever(boom, m.boom_j.angle * D), .stick = lever(stick, m.stick_j.angle * D), .aux1 = aux1});
    }
    machines::Vec3 at() { const auto& w = m.rig.rig.at(m.rig.tool_node()).world; machines::Vec3 v; return v.apply_matrix4(w); }
    /// Off straight down (degrees).
    double lean() { const auto& w = m.rig.rig.at(m.rig.tool_node()).world; return std::acos(std::clamp(w.e[5], -1.0, 1.0)) * D; }
    /// Boom down till the grapple's middle is `h` over the ground (or it stands on something).
    void down(double h, double limit = 12) {
        double lowest = 1e9;
        for (int k = 0, still = 0; k < int(limit * 10); ++k) {
            const auto p = at();
            const double over = p.y - g.world->terrain().height_at(p.x, p.z) - h;
            if (over < 0.03) break;
            still = p.y < lowest - 0.02 ? 0 : still + 1;  // it stands on something: leaning on, it would shove a boulder aside
            lowest = std::min(lowest, p.y);
            if (still > 8) break;
            g.run(0.1, {.boom = -std::clamp(over, 0.15, 1.0)});
        }
    }
    /// A boulder at rest there: come to rest, then moved back if it rolled aside.
    DirtBody lay(double x, double z, double size) {
        auto& ph = g.world->physics();
        const auto* made = g.boulders->spawn(x, g.world->terrain().height_at(x, z) + size, z, size);
        if (!made) return DIRT_NONE;
        const DirtBody rock = made->body;
        g.run(3);
        float c[3], p[7];
        const float still[6] = {};
        (void)ph.read_world_com(std::span(&rock, 1), c);
        (void)ph.read_poses(std::span(&rock, 1), p);
        if (verbose) std::printf("    (a boulder of %.2f m rolled %.2f m)\n", size, std::hypot(x - c[0], z - c[2]));
        p[0] += float(x - c[0]); p[2] += float(z - c[2]);
        (void)ph.set_poses(std::span(&rock, 1), p, true);
        (void)ph.set_velocities(std::span(&rock, 1), still, true);
        g.run(0.3);
        return rock;
    }
    void grip() { for (int k = 0; k < 40 && !m.grip->holding; ++k) g.run(0.1, {.aux1 = 1}); }
    void open() { g.run(2, {.aux1 = -1}); }
};

void grapple(Game& g) {
    std::printf("the rock handler's rock grapple\n");
    Handler h(g, 30, 40);
    auto& m = h.m;
    auto& ph = g.world->physics();
    double lean = 0;
    for (const auto& [b, s] : {std::pair{45.0, -100.0}, {10.0, -62.0}, {25.0, -80.0}}) { h.arm(b, s, 5); lean = std::max(lean, h.lean()); }
    expect(lean < 1.5, "the grapple hangs straight as the arm moves (degrees off)", lean);
    const double turned = m.rig.grapple->turn;
    g.run(3, {.aux2 = 1});
    g.run(1);
    expect(m.rig.grapple->turn - turned > 2.5, "N turns it (rad in 3 s)", m.rig.grapple->turn - turned);
    g.run(3, {.aux2 = -1});
    h.open();
    expect(std::fabs(m.rig.grapple->open[0] - m.rig.grapple->tool().open) < 1e-6, "G opens the jaws (degrees)", m.rig.grapple->open[0] * h.D);
    struct Try { double size, dx, dz; };
    for (const Try t : {Try{0.45, 0, 0}, {0.7, 0.2, 0.2}, {1.0, 0, 0}, {1.0, 0.3, -0.3}, {1.3, 0, 0.1}, {1.55, 0, 0}}) {
        h.arm(50, -80, 5, -1);
        const auto over = h.at();
        const double floor = g.world->terrain().height_at(over.x, over.z);
        const DirtBody rock = h.lay(over.x + t.dx, over.z + t.dz, t.size);
        if (rock == DIRT_NONE) { expect(false, "a boulder to take", t.size); continue; }
        const double mass = (*ph.read_mass_props(rock))[0];
        auto com = [&] { float c[3]; (void)ph.read_world_com(std::span(&rock, 1), c); return machines::Vec3{c[0], c[1], c[2]}; };
        h.down(2.2);
        g.run(0.3);
        h.grip();
        char what[160];
        const bool got = !m.grip->held.empty();
        if (verbose) { const auto p = h.at(); const auto c = com(); std::printf("    grapple %.2f %.2f %.2f rock %.2f %.2f %.2f open %.1f %.1f over %.2f\n", p.x, p.y, p.z, c.x, c.y, c.z, m.rig.grapple->open[0] * h.D, m.rig.grapple->open[1] * h.D, p.y - floor); }
        std::snprintf(what, sizeof what, "a boulder of %.1f t, %.2f m off: gripped (jaws %.0f and %.0f degrees open)", mass / 1000, std::hypot(t.dx, t.dz), m.rig.grapple->open[0] * h.D, m.rig.grapple->open[1] * h.D);
        if (got || mass < machines::GRAPPLES[0].most) expect(got, what, m.lift_capacity() / 1000);  // (one too big for it may slip out of the jaws)
        if (!got) continue;
        machines::Vec3 rel = com();
        rel.apply_matrix4(m.rig.rig.at(m.rig.tool_node()).world.inverse());
        const double y0 = floor + 0.1 + t.size * 0.5;  // (as it lies)
        h.arm(50, -70, 4);
        const double up = com().y - y0;
        const double yaw = m.swing.angle;
        double slip = 0;
        for (int k = 0; k < 30; ++k) {
            g.run(0.1, {.swing = 1});
            machines::Vec3 now = com();
            now.apply_matrix4(m.rig.rig.at(m.rig.tool_node()).world.inverse());
            slip = std::max(slip, now.distance_to(rel));
        }
        const double slewed = std::fabs(m.swing.angle - yaw);
        g.run(1.5);
        const bool heavy = mass > m.lift_capacity();
        expect(heavy ? up < 0.6 : up > 1.2, heavy ? "  too heavy: it stays down (m up)" : "  lifted (m up)", up);
        if (!heavy) {
            expect(slewed > 0.55, "  slews with it (rad in 3 s)", slewed);
            expect(slip < 0.35, "  held fast (m of slip)", slip);
            expect(g.upright(h.i) > 0.985, "  the machine stands", g.upright(h.i));
        }
        for (int k = 0; k < 40 && std::fabs(m.swing.angle) > 0.05; ++k) g.run(0.1, {.swing = std::clamp(-m.swing.angle * 3, -1.0, 1.0)});
        h.down(3.2, 5);
        g.run(2, {.aux1 = -1});
        g.run(1);
        expect(m.grip->held.empty() && com().y - g.world->terrain().height_at(com().x, com().z) < t.size * 1.6, "  let go, it lies on the ground (m up)", com().y - g.world->terrain().height_at(com().x, com().z));
        for (size_t k = 0; k < g.boulders->items.size(); ++k)
            if (g.boulders->items[k].body == rock) { g.boulders->remove(k); break; }
        g.run(1);
    }
    // Let go, a rock drops: it is not thrown, however tightly it sat in the grapple.
    {
        double highest = 0;
        for (int k = 0; k < 10; ++k) {
            const double size = 1.1 + 0.05 * k;
            h.arm(50, -80, 4, -1);
            const auto over = h.at();
            const DirtBody rock = h.lay(over.x, over.z, size);
            if (rock == DIRT_NONE) continue;
            h.down(k % 2 ? 1.6 : 2.2, 5);
            h.grip();
            g.run(1, {.boom = k % 3 ? 0.0 : -1.0});
            const bool got = !m.grip->held.empty();
            auto y = [&] { float c[3]; (void)ph.read_world_com(std::span(&rock, 1), c); return double(c[1]); };
            const double from = y();
            double top = from, last = from, fast = 0;
            for (int j = 0; j < 90; ++j) {
                g.run(STEP, {.aux1 = -1});
                const double now = y();
                top = std::max(top, now);
                fast = std::max(fast, (now - last) / STEP);
                last = now;
            }
            if (verbose) std::printf("    %.2f m: %s, up %.2f m, at %.2f m/s\n", size, got ? "held" : "missed", top - from, fast);
            highest = std::max(highest, top - from);
            for (size_t j = 0; j < g.boulders->items.size(); ++j)
                if (g.boulders->items[j].body == rock) { g.boulders->remove(j); break; }
        }
        expect(highest < 0.8, "let go, no rock is thrown up: pressed into the ground, it comes up to it (m)", highest);
    }
    // A saved game's grip: taken hold of again.
    h.arm(50, -80, 4, -1);
    {
        const auto over = h.at();
        if (const DirtBody rock = h.lay(over.x, over.z, 0.8); rock != DIRT_NONE) {
            h.down(2.2);
            h.grip();
            h.arm(50, -70, 3);
            const bool had = m.grip->held.size() == 1;
            m.grip->release();
            m.grip->holding = true;
            g.run(2);
            expect(had && m.grip->held.size() == 1 && m.grip->held[0].body == rock, "a loaded game: the grapple still holds its boulder", double(m.grip->held.size()));
            (void)g.driven->to_hangar(h.i, g.world->terrain());
            g.run(1.5);
            float c[3];
            (void)ph.read_world_com(std::span(&rock, 1), c);
            expect(m.grip->held.empty() && c[1] - g.world->terrain().height_at(c[0], c[2]) < 1.2, "back to the hangar: it leaves the boulder there (m up)", c[1] - g.world->terrain().height_at(c[0], c[2]));
            for (size_t k = 0; k < g.boulders->items.size(); ++k)
                if (g.boulders->items[k].body == rock) { g.boulders->remove(k); break; }
            g.put("rock handler", 30, 40, 0);
            g.run(1);
        }
    }
    // A boulder into each truck's bed.
    for (const std::string name : {"truck", "hauler"}) {
        auto& t = dynamic_cast<machines::DumpTruck&>(*g.driven->at(g.find(name)).machine);
        h.arm(50, -80, 5, -1);
        for (int k = 0; k < 60 && h.lean() > 3; ++k) g.run(0.1, {.bucket = -1});
        const auto over = h.at();
        const DirtBody rock = h.lay(over.x, over.z, 0.7);
        if (rock == DIRT_NONE) { expect(false, "a boulder to load", 0); continue; }
        h.down(2.2);
        h.grip();
        // Up, the stick right out, tilted out till it clears the truck's side; then round over the bed.
        const auto& s = t.rig.bed;
        const double mid = (s.z_front + s.z_ramp) / 2;
        double clear = 0;
        auto lowest = [&] {
            std::vector<machines::Vec3> feet;
            m.grip->feet(feet);
            double low = 1e9;
            for (const auto& f : feet) low = std::min(low, f.y - g.world->terrain().height_at(f.x, f.z));
            return low;
        };
        h.arm(52, -32, 6);
        for (int k = 0; k < 40 && lowest() < (name == "truck" ? 4.2 : 4.7); ++k) g.run(0.1, {.bucket = 1});
        clear = lowest();
        machines::Vec3 load = m.grip->load_at();
        for (int k = 0; k < 40 && m.swing.angle < 1.1; ++k) g.run(0.1, {.swing = 1});
        g.run(1);
        machines::Vec3 bed{0, s.wall_top, mid};
        bed.apply_matrix4(t.rig.rig.at(t.rig.body).world).sub(machines::Vec3{t.translation()[0], 0, t.translation()[2]});
        g.put(name, load.x - std::hypot(bed.x, bed.z) * (mid + t.rig.hinge.z > 0 ? 1 : -1), load.z, 1.5707963);  // across, its bed where the load was
        g.run(1.5);
        bed = machines::Vec3{0, s.wall_top, mid};
        bed.apply_matrix4(t.rig.rig.at(t.rig.body).world);
        const auto before = t.translation();
        for (int k = 0; k < 60 && m.swing.angle > 0.02; ++k) g.run(0.1, {.swing = std::clamp(-m.swing.angle * 3, -1.0, -0.1)});
        g.run(0.7);
        load = m.grip->load_at();
        const auto after = t.translation();
        if (verbose) std::printf("    %s: held %d, points %.2f m up, the bed's side %.2f, bed %.2f %.2f load %.2f %.2f swing %.2f\n", name.c_str(), int(m.grip->held.size()), clear, bed.y - g.world->terrain().height_at(bed.x, bed.z), bed.x, bed.z, load.x, load.z, m.swing.angle);
        expect(std::hypot(after[0] - before[0], after[2] - before[2]) < 0.1 && std::fabs(m.swing.angle) < 0.1, name + ": the grapple swings in over its side (m up)", clear);
        g.run(2.5, {.aux1 = -1});
        g.run(1);
        machines::Vec3 v;
        float c[3];
        (void)ph.read_world_com(std::span(&rock, 1), c);
        v = machines::Vec3{c[0], c[1], c[2]};
        v.apply_matrix4(t.rig.rig.at(t.rig.body).world.inverse());
        expect(std::fabs(v.x) < s.half_w && v.z > s.z_tail && v.z < s.z_front && v.y > s.bottom_y, name + ": loaded with a boulder (m over the bed's floor)", v.y - s.bottom_y);
        g.put(name, -20, 40 + (name == "truck" ? 0 : 12), 0);
        g.run(0.5);
        for (size_t k = 0; k < g.boulders->items.size(); ++k)
            if (g.boulders->items[k].body == rock) { g.boulders->remove(k); break; }
    }
    // Other large things: a container, a concrete pipe, a pallet of blocks.
    {
        scenery::Props props(ph, g.world->terrain());
        for (const auto& [what, kg] : {std::pair{"a container", 3800.0}, {"a concrete pipe", 2700.0}, {"a pallet", 1200.0}}) {
            DirtBody b = DIRT_NONE;
            for (const auto& mv : props.movers)
                if (std::fabs((*ph.read_mass_props(mv.body))[0] - kg) < 1) { b = mv.body; break; }
            if (b == DIRT_NONE) { expect(false, std::string(what) + ": there is one", kg); continue; }
            h.arm(50, -70, 5, -1);
            for (int k = 0; k < 60 && h.lean() > 3; ++k) g.run(0.1, {.bucket = -1});
            for (int k = 0; k < 40 && std::fabs(m.swing.angle) > 0.02; ++k) g.run(0.1, {.swing = std::clamp(-m.swing.angle * 3, -1.0, 1.0)});
            const auto over = h.at();
            float p[7], c[3];
            const float still[6] = {};
            (void)ph.read_poses(std::span(&b, 1), p);
            const double by = p[1] - g.world->terrain().height_at(p[0], p[2]);
            (void)ph.read_world_com(std::span(&b, 1), c);
            p[0] += float(over.x - c[0]); p[2] += float(over.z - c[2]);
            p[1] = float(g.world->terrain().height_at(over.x, over.z) + by + 0.05);
            (void)ph.set_poses(std::span(&b, 1), p, true);
            (void)ph.set_velocities(std::span(&b, 1), still, true);
            g.run(1);
            h.down(kg > 3000 ? 3.3 : 2.2);
            h.grip();
            const bool got = m.grip->held.size() == 1 && m.grip->held[0].body == b;
            (void)ph.read_world_com(std::span(&b, 1), c);
            const float y0 = c[1];
            h.arm(52, -40, 5);
            (void)ph.read_world_com(std::span(&b, 1), c);
            if (verbose) std::printf("    %s: held %d, jaws %.0f %.0f\n", what, int(m.grip->held.size()), m.rig.grapple->open[0] * h.D, m.rig.grapple->open[1] * h.D);
            expect(got && c[1] - y0 > 0.8, std::string(what) + ": gripped and lifted (m up)", c[1] - y0);
            h.down(3.4, 6);
            h.open();
            const float away[7] = {-20, float(g.world->terrain().height_at(-20, 45) + 2), 45, 0, 0, 0, 1};
            (void)ph.set_poses(std::span(&b, 1), away, true);
        }
    }
    // The points on hard ground do not push the machine over.
    h.arm(25, -80, 6);
    for (int k = 0; k < 60; ++k) g.run(0.1, {.boom = -1, .aux1 = k < 30 ? -1.0 : 1.0});
    expect(g.upright(h.i) > 0.985, "pressed on the ground, jaws closing: the machine stands", g.upright(h.i));
    g.run(3, {.boom = 1});
    g.run(0.2, {.aux3 = 1});
    g.run(0.2);
    expect(m.rig.grapple->on == 1, "C changes the grapple", m.rig.grapple->on);
    g.run(0.2, {.aux3 = 1});
    expect(m.rig.grapple->on == 0, "and back", m.rig.grapple->on);
}

void sorting(Game& g) {
    std::printf("the rock handler's sorting grapple\n");
    Handler h(g, 90, 40);
    auto& m = h.m;
    auto& ph = g.world->physics();
    g.run(0.2, {.aux3 = 1});
    h.open();
    h.arm(25, -80, 5);
    const auto over = h.at();
    std::vector<DirtBody> mine;
    for (int k = 0; k < 14; ++k) {  // a heap of rubble
        if (const auto* r = g.boulders->chip(over.x + ((k * 7) % 5 - 2) * 0.22, over.y - 2.3, over.z + ((k * 3) % 5 - 2) * 0.22, 0.12 + 0.03 * (k % 6), 0, -1, 0)) mine.push_back(r->body);
        g.run(0.15);
    }
    g.run(1.5);
    h.down(1.98);
    h.grip();
    const size_t n = m.grip->held.size();
    if (verbose) std::printf("    %d of %d, %.0f kg, jaws %.1f %.1f\n", int(n), int(mine.size()), m.grip->load(), m.rig.grapple->open[0] * h.D, m.rig.grapple->open[1] * h.D);
    expect(n >= 5, "a handful of rubble (pieces)", double(n));
    h.arm(50, -70, 4);
    g.run(3, {.swing = 1});
    g.run(1);
    int up = 0;
    for (const DirtBody b : mine) {
        float c[3];
        if (ph.read_world_com(std::span(&b, 1), c)) up += c[1] - g.world->terrain().height_at(c[0], c[2]) > 1;
    }
    expect(up >= int(n), "lifted and carried round (pieces)", up);
    g.run(0.2, {.aux3 = 1});
    expect(m.rig.grapple->on == 1, "the grapple is not changed while it holds something", m.rig.grapple->on);
    h.open();
    g.run(2);
    up = 0;
    for (const DirtBody b : mine) {
        float c[3];
        if (ph.read_world_com(std::span(&b, 1), c)) up += c[1] - g.world->terrain().height_at(c[0], c[2]) > 1;
    }
    expect(up == 0, "let go, all of it falls (pieces still up)", up);
}
}  // namespace

int main(int argc, char** argv) try {
    const std::string own = argc > 1 ? argv[1] : "assets/models", models = argc > 2 ? argv[2] : "../public/models";
    std::string only;
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--only") && k + 1 < argc) only = argv[++k];
    }
    mapgen::use_highland(true);
    core::Jobs jobs;
    Game g(jobs, own, models);
    if (only.empty() || only == "breaker") breaker(g);
    if (only.empty() || only == "chisel") chisel(g);
    if (only.empty() || only == "chunks") chunks(g);
    if (only.empty() || only == "ridge") ridge(g);
    if (only.empty() || only == "scoop") scoop(g);
    if (only.empty() || only == "slew") slew(g);
    if (only.empty() || only == "haul") haul(g);
    if (only.empty() || only == "hangar") hangar(g);
    if (only.empty() || only == "grapple") grapple(g);
    if (only.empty() || only == "sorting") sorting(g);
    std::printf("rock: %s\n", bad ? "FAILED" : "all passed");
    return bad ? 1 : 0;
} catch (const std::exception& e) {
    std::printf("FATAL %s\n", e.what());
    return 2;
}
