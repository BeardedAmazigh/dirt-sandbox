// Hard rock in the game (scenery/breaking.hpp): no machine digs it, the rock breaker breaks it into pieces of every size,
// buckets scoop them up and trucks carry and tip them; and each machine goes back to the hangar (Driven::to_hangar).
// Usage: dirt_rock_tests <the game's own models' dir> <the other models' dir> [--verbose] [--only breaker|ridge|scoop|slew|haul|hangar]
#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
#include "scenery/breaking.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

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
            shapes.push_back({&g.position, scenery::hull_source(g.position, g.colour)});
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
        W.after_physics = [this](sim::World& w) { boulders->surface(w.terrain(), STEP); };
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
    expect(small_ < 0.25 && big > 0.3 && big / small_ > 1.7, "from the smallest to the biggest (radius, x)", big / small_);
    const double up = m.root.e[5];
    expect(up > 0.95, "the machine stands (cos of its tilt)", up);
    // A boulder, and a bedded rock.
    {
        const auto* it = g.boulders->chip(at[0] - 30, T.height_at(at[0] - 30, at[1]) + 1, at[1], 0.9, 0, 0, 0);
        const DirtBody body = it->body;
        g.run(1.5);
        int blows = 0;
        const int split = g.breaking->split;
        for (; blows < 40 && g.breaking->split == split; ++blows) {
            const auto& p = g.boulders->read_poses();
            for (size_t i = 0; i < g.boulders->items.size(); ++i)
                if (g.boulders->items[i].body == body) { g.breaking->strike(T, {p[i * 7], p[i * 7 + 1] + 0.7, p[i * 7 + 2]}, {0, -1, 0}); break; }
        }
        expect(g.breaking->split == split + 1 && blows > 3 && blows < 15, "a big boulder splits after so many blows", blows);
        const auto& q = g.rocks->placed[0];
        for (blows = 0; blows < 80 && !g.rocks->gone[0]; ++blows) g.breaking->strike(T, {q.x, q.y + q.size * 0.7, q.z}, {0, -1, 0});
        expect(g.rocks->gone[0] && blows > 10, "a bedded rock takes so many", blows);
    }
    g.run(3);
    double fast = 0;
    for (const auto& it : g.boulders->items) {
        std::vector<float> v(6);
        (void)g.world->physics().read_velocities(std::span(&it.body, 1), v);
        fast = std::max(fast, double(std::hypot(v[0], v[1], v[2])));
    }
    expect(fast < 3, "then everything lies still (fastest, m/s)", fast);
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
                for (int k = 0; k < 25; ++k) { g.run(0.1, {.swing = way}); stalls += (m.stalled_by & 2) != 0; }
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
    for (const std::string name : {"excavator", "crane MC-60", "transporter", "walker", "truck", "breaker"}) {
        const size_t i = g.find(name), other = g.find("car");
        const auto home = g.driven->at(i).machine->translation();
        g.put(name, -40, -36, 0.7);
        g.put("car", home[0], home[2], 0);
        g.run(0.5);
        const bool ok = g.driven->to_hangar(i, g.world->terrain());
        g.run(1.5);
        const auto t = g.driven->at(i).machine->translation();
        const double off = std::hypot(t[0] - home[0], t[2] - home[2]);
        using H = mapgen::HangarSite;
        const bool on_pad = std::fabs(t[0] - H::CX) < H::HX && std::fabs(t[2] - H::CZ) < H::HZ;
        double nearest = 1e9;
        for (size_t k = 0; k < g.driven->size(); ++k)
            if (k != i) { const auto o = g.driven->at(k).machine->translation(); nearest = std::min(nearest, std::hypot(o[0] - t[0], o[2] - t[2])); }
        expect(ok && off > 2 && on_pad && nearest > 3 && g.upright(i) > 0.97, name + ": its bay taken, it stands elsewhere on the apron (m away)", off);
        spread += ok;
        (void)g.driven->to_hangar(other, g.world->terrain());
        g.run(0.3);
        (void)g.driven->to_hangar(i, g.world->terrain());
        g.run(0.3);
    }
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
    if (only.empty() || only == "ridge") ridge(g);
    if (only.empty() || only == "scoop") scoop(g);
    if (only.empty() || only == "slew") slew(g);
    if (only.empty() || only == "haul") haul(g);
    if (only.empty() || only == "hangar") hangar(g);
    std::printf("rock: %s\n", bad ? "FAILED" : "all passed");
    return bad ? 1 : 0;
} catch (const std::exception& e) {
    std::printf("FATAL %s\n", e.what());
    return 2;
}
