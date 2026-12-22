// The ground's physics collider (sim::TerrainColliders) against the browser's own: the real map
// (mapgen::build_map), its 1,024 Rapier heightfield tiles made through the FFI, 24 bodies dropped in
// three places (two carrying the game's collision groups), the ground dug and dumped under them and settling every step, the collider rebuilt on
// the browser's 0.1 s cadence, rays cast before and after (data/colliders_ref.f64, made by
// tests/reference/make_colliders_reference.ts). Every pose, ray distance and hit tile must match to
// the bit.
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <fstream>
#include <string>
#include <vector>

#include "core/jobs.hpp"
#include "ffi/dirt.hpp"
#include "sim/terrain_colliders.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

namespace {
int failures = 0, checks = 0;
#define CHECK(c, ...)                                                                                     \
    do {                                                                                                  \
        ++checks;                                                                                         \
        if (!(c)) {                                                                                       \
            ++failures;                                                                                   \
            std::printf("  FAIL %s:%d: %s %s\n", __FILE__, __LINE__, #c, std::format("" __VA_ARGS__).c_str()); \
        }                                                                                                 \
    } while (0)
#define MUST(e)                                                                                          \
    do {                                                                                                 \
        auto&& r_ = (e);                                                                                \
        if (!r_) { std::printf("FATAL %s: %s\n", #e, r_.error().message.c_str()); std::exit(2); }      \
    } while (0)

struct Ref {
    std::vector<double> v;
    size_t p = 0;
    double next() { return v.at(p++); }
};
bool same(float a, double b) { return std::bit_cast<uint32_t>(a) == std::bit_cast<uint32_t>(float(b)) && double(a) == b; }
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    Ref ref;
    {
        std::ifstream f(data + "/colliders_ref.f64", std::ios::binary | std::ios::ate);
        if (!f) { std::printf("FATAL %s/colliders_ref.f64 missing\n", data.c_str()); return 2; }
        ref.v.resize(size_t(f.tellg()) / 8);
        f.seekg(0);
        f.read(reinterpret_cast<char*>(ref.v.data()), std::streamsize(ref.v.size() * 8));
    }
    if (ref.next() != 0x314c4f43) { std::printf("FATAL bad magic\n"); return 2; }
    MUST(dirt::check_abi());

    core::Jobs jobs;
    terrain::CompactTerrain t{terrain::CompactStore(mapgen::build_map(&jobs))};
    auto world = dirt::Physics::create({0, -9.81f, 0}, float(1.0 / 60));
    MUST(world);
    dirt::Physics& w = *world;
    sim::TerrainColliders colliders;
    MUST(colliders.rebuild(w, t));  // as the Terrain constructor

    const int nb = int(ref.next());
    std::vector<DirtBody> bodies;
    for (int i = 0; i < nb; ++i) {
        const int box = int(ref.next());
        DirtBodyDesc b{};
        b.kind = DIRT_BODY_DYNAMIC;
        for (float& x : b.position) x = float(ref.next());
        for (float& x : b.rotation) x = float(ref.next());
        for (float& x : b.linvel) x = float(ref.next());
        b.can_sleep = 1;
        DirtColliderDesc c{};
        c.shape = box ? DIRT_SHAPE_CUBOID : DIRT_SHAPE_BALL;
        for (float& x : c.half) x = float(ref.next());
        c.rotation[3] = 1;
        c.density = float(ref.next());
        c.friction = float(ref.next());
        c.restitution = float(ref.next());
        const uint32_t groups = uint32_t(ref.next());
        auto body = w.add_body(b);
        MUST(body);
        auto coll = w.add_collider(*body, c);
        MUST(coll);
        if (groups != 0xffffffffu) MUST(w.set_collider_groups(*coll, groups));
        bodies.push_back(*body);
    }
    double cl[3][2];
    for (auto& c : cl) { c[0] = ref.next(); c[1] = ref.next(); }
    {
        auto n = w.counts();
        MUST(n);
        const double rb = ref.next(), rc = ref.next();
        CHECK(n->bodies - uint32_t(nb) == rb && n->colliders - uint32_t(nb) == rc,
              "terrain bodies/colliders {}/{}, browser {}/{}", n->bodies - nb, n->colliders - nb, rb, rc);
    }

    size_t ray_bad = 0, tile_bad = 0, pose_bad = 0, nrays = 0, nposes = 0, hits = 0;
    std::string first;
    auto rays = [&] {
        const size_t n = size_t(ref.next());
        std::vector<float> in(n * 6), toi(n);
        std::vector<DirtCollider> hit(n);
        std::vector<double> want_toi(n), want_tile(n);
        for (size_t k = 0; k < n; ++k) {
            for (int j = 0; j < 6; ++j) in[k * 6 + size_t(j)] = float(ref.next());
            want_toi[k] = ref.next();
            want_tile[k] = ref.next();
        }
        MUST(w.cast_rays(in, 500, toi, hit));
        for (size_t k = 0; k < n; ++k) {
            const int tile = toi[k] < 0 ? -1 : colliders.tile_of(hit[k]);
            if (toi[k] >= 0) ++hits;
            if (!same(toi[k], want_toi[k])) {
                if (!ray_bad++ && first.empty()) first = std::format("ray {}: toi {} vs browser {}", nrays + k, toi[k], want_toi[k]);
            }
            if (tile != int(want_tile[k])) ++tile_bad;
        }
        nrays += n;
    };
    auto poses = [&] {
        std::vector<float> got(bodies.size() * 7);
        MUST(w.read_poses(bodies, got));
        for (size_t i = 0; i < got.size(); ++i) {
            const double want = ref.next();
            if (!same(got[i], want)) {
                if (!pose_bad++ && first.empty())
                    first = std::format("pose record {} body {} value {}: {} vs browser {}", nposes, i / 7, i % 7, got[i], want);
            }
        }
        ++nposes;
    };

    constexpr double DT = 1.0 / 60;
    for (int s = 1; s <= 90; ++s) {
        MUST(colliders.update(w, t, DT));
        MUST(w.step());
        if (s == 1) rays();
        if (s % 15 == 0) poses();
    }
    const uint64_t built_a = colliders.tiles_rebuilt();
    const double mx = cl[0][0], mz = cl[0][1], rx = cl[2][0], rz = cl[2][1];
    for (int s = 0; s < 10; ++s) {
        const double x = mx - 1.5 + s * 0.3, z = mz;
        t.cut(x, z, 1, 0, 0.6, 0.4, t.height_at(x, z) - 0.5, 0.25);
        t.relax(4);
    }
    for (int s = 0; s < 6; ++s) t.deposit_at(rx + (s % 3 - 1) * 0.6, rz + 0.8, 0.5);
    for (int s = 1; s <= 150; ++s) {
        t.relax(4);
        MUST(colliders.update(w, t, DT));
        MUST(w.step());
        if (s % 15 == 0) poses();
    }
    rays();
    {
        auto n = w.counts();
        MUST(n);
        const double rb = ref.next(), rc = ref.next();
        CHECK(n->bodies == rb && n->colliders == rc, "bodies/colliders {}/{}, browser {}/{}", n->bodies, n->colliders, rb, rc);
    }
    CHECK(ref.p == ref.v.size(), "read {} of {} reference values", ref.p, ref.v.size());

    std::printf("colliders: %llu tiles built at start, %llu rebuilt after the edits\n",
                static_cast<unsigned long long>(built_a), static_cast<unsigned long long>(colliders.tiles_rebuilt() - built_a));
    std::printf("rays: %zu cast, %zu hit; %zu distances and %zu hit tiles differ from the browser\n", nrays, hits, ray_bad, tile_bad);
    std::printf("poses: %zu records of %d bodies; %zu values differ from the browser%s%s\n", nposes, nb, pose_bad,
                first.empty() ? "" : "; first: ", first.c_str());
    CHECK(built_a == 1024, "{} tiles built at start", built_a);
    CHECK(colliders.tiles_rebuilt() > built_a, "the edits must rebuild some tiles");
    CHECK(hits > 250, "only {} rays hit", hits);
    CHECK(ray_bad == 0 && tile_bad == 0, "ray results differ");
    {
        // The game's groups: a hull rests on the ground, a tyre (felt through rays in the game) falls through it.
        std::vector<float> p(bodies.size() * 7);
        MUST(w.read_poses(bodies, p));
        const size_t hull = size_t(nb - 2) * 7, tyre = size_t(nb - 1) * 7;
        std::printf("groups: hull at y %.2f over ground %.2f; tyre at y %.2f\n", p[hull + 1], t.height_at(p[hull], p[hull + 2]), p[tyre + 1]);
        CHECK(std::fabs(p[hull + 1] - t.height_at(p[hull], p[hull + 2])) < 1, "a hull must rest on the ground");
        CHECK(p[tyre + 1] < t.height_at(p[tyre], p[tyre + 2]) - 5, "a tyre must pass through the ground");
    }
    CHECK(pose_bad == 0, "native Rapier on the native terrain must compute the browser's poses bit for bit");
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
