// The native game loop (sim::World) against the browser's own pieces run in the browser's own order on
// the real map (data/world_ref.f64, from tests/reference/make_world_reference.ts): a trench dug on a
// river bank, spoil heaped and slumping (as mud under the water), grains poured, bodies dropped. The
// scene's calls are replayed from the file; every step's bodies, grains and ground, and every frame's
// step count and changed surface, must be the browser's to the bit.
#include "core/jobs.hpp"
#include "sim/riverbank_demo.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <format>
#include <fstream>
#include <string>
#include <vector>

namespace {
int failures = 0;
int shown = 0;
void fail(const std::string& what) {
    ++failures;
    if (shown++ < 12) std::printf("  FAIL %s\n", what.c_str());
}

struct Reader {
    std::vector<double> d;
    size_t k = 0;
    double next() { return k < d.size() ? d[k++] : 0; }
    int i() { return int(next()); }
};

uint32_t hash_f32(const float* a, size_t n) {
    uint32_t h = 0x811c9dc5u;
    for (size_t i = 0; i < n; ++i) h = (h ^ std::bit_cast<uint32_t>(a[i])) * 0x01000193u;
    return h;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    Reader r;
    {
        std::ifstream f(data + "/world_ref.f64", std::ios::binary | std::ios::ate);
        if (!f) { std::printf("FAIL: no %s/world_ref.f64\n", data.c_str()); return 1; }
        r.d.resize(size_t(f.tellg()) / 8);
        f.seekg(0);
        f.read(reinterpret_cast<char*>(r.d.data()), std::streamsize(r.d.size() * 8));
    }
    if (r.next() != double(0x31444c57)) { std::printf("FAIL: bad reference\n"); return 1; }
    const int frames = r.i(), steps = r.i();
    const double site_x = r.next(), site_z = r.next(), dir = r.next();
    const int ix0 = r.i(), iz0 = r.i(), W = r.i();
    std::printf("  site (%.2f, %.2f), water towards %cz; %d frames, %d steps\n", site_x, site_z, dir > 0 ? '+' : '-', frames, steps);

    core::Jobs jobs;
    const auto t0 = std::chrono::steady_clock::now();
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FAIL: world: %s\n", made.error().message.c_str()); return 1; }
    sim::World& w = **made;
    using T = sim::World::Terrain;
    T& t = w.terrain();
    std::printf("  world built in %.1f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());

    std::vector<DirtBody> bodies;
    int step = 0;
    double frame_dt = 0;
    int ops_done = 0, bodies_checked = 0;
    // The scene's calls for this step, from the file, with the browser's results.
    int budget = 0;  // steps the browser ran in this frame and not yet replayed
    bool desync = false;
    w.before_step = [&](sim::World& world) {
        if (budget-- <= 0 || desync) {
            if (!desync) fail(std::format("step {}: a step the browser did not run in this frame", step));
            desync = true;
            return;
        }
        const int n_ops = r.i();
        const size_t end = r.k + size_t(n_ops);
        while (r.k < end) {
            const int code = r.i();
            ++ops_done;
            if (code == 0) {
                const int ix = r.i(), iz = r.i();
                const double depth = r.next(), want = r.next();
                const double got = t.take(ix, iz, depth);
                if (got != want) fail(std::format("step {}: take({}, {}) {} vs {}", step, ix, iz, got, want));
            } else if (code == 1) {
                const double x = r.next(), z = r.next(), v = r.next();
                r.next();
                t.deposit(x, z, v);
            } else if (code == 2) {
                double a[6];
                for (double& x : a) x = r.next();
                const bool want = r.next() != 0;
                if (world.grains().spill(a[0], a[1], a[2], a[3], a[4], a[5]) != want) fail(std::format("step {}: spill", step));
            } else if (code == 3) {
                const bool box = r.next() != 0;
                DirtBodyDesc b{};
                b.kind = DIRT_BODY_DYNAMIC;
                for (float& x : b.position) x = float(r.next());
                for (float& x : b.rotation) x = float(r.next());
                for (float& x : b.linvel) x = float(r.next());
                b.can_sleep = 1;
                DirtColliderDesc c{};
                c.shape = box ? DIRT_SHAPE_CUBOID : DIRT_SHAPE_BALL;
                for (float& x : c.half) x = float(r.next());
                c.rotation[3] = 1;
                c.density = float(r.next());
                c.friction = float(r.next());
                c.restitution = float(r.next());
                r.next();
                auto body = world.physics().add_body(b);
                if (!body) { fail("add_body"); continue; }
                if (auto cl = world.physics().add_collider(*body, c); !cl) fail("add_collider");
                bodies.push_back(*body);
            } else {
                fail(std::format("step {}: unknown op {}", step, code));
                return;
            }
        }
    };
    // What the browser had at the end of the step.
    std::vector<float> poses, win(size_t(W) * W * 2);
    int first_body = -1, first_grain = -1, first_ground = -1;
    w.after_step = [&](sim::World& world) {
        if (desync) return;
        const int nb = r.i();
        if (nb != int(bodies.size())) fail(std::format("step {}: {} bodies, browser {}", step, bodies.size(), nb));
        poses.resize(bodies.size() * 7);
        if (!world.physics().read_poses(bodies, poses)) fail("read_poses");
        for (int b = 0; b < nb; ++b)
            for (int c = 0; c < 7; ++c) {
                const float want = float(r.next());
                const float got = size_t(b) < bodies.size() ? poses[size_t(b) * 7 + size_t(c)] : 0.f;
                if (got != want && first_body < 0) {
                    first_body = step;
                    fail(std::format("step {}: body {} pose[{}] {} vs {}", step, b, c, got, want));
                }
            }
        bodies_checked += nb;
        const uint32_t n = uint32_t(r.i()), gh = uint32_t(r.next()), wh = uint32_t(r.next());
        auto& g = world.grains();
        if (g.count() != n && first_grain < 0) { first_grain = step; fail(std::format("step {}: {} grains, browser {}", step, g.count(), n)); }
        else if (hash_f32(g.positions().data(), size_t(n) * 3) != gh && first_grain < 0) {
            first_grain = step;
            fail(std::format("step {}: grain positions differ", step));
        }
        for (int z = 0; z < W; ++z)
            for (int x = 0; x < W; ++x) {
                const size_t i = t.index(ix0 + x, iz0 + z);
                win[size_t(z) * W + size_t(x)] = t.soil(i);
                win[size_t(W) * W + size_t(z) * W + size_t(x)] = t.loose(i);
            }
        if (hash_f32(win.data(), win.size()) != wh && first_ground < 0) {
            first_ground = step;
            fail(std::format("step {}: ground in the window differs", step));
        }
        ++step;
    };

    int rects = 0;
    const auto t1 = std::chrono::steady_clock::now();
    for (int f = 0; f < frames && failures < 50; ++f) {
        frame_dt = r.next();
        const int want_steps = r.i();
        budget = want_steps;
        auto fr = w.frame(frame_dt);
        if (desync) break;
        if (!fr) { fail(std::format("frame {}: {}", f, fr.error().message)); break; }
        if (fr->steps != want_steps) fail(std::format("frame {}: {} steps, browser {}", f, fr->steps, want_steps));
        const double x0 = r.next();
        if (x0 < 0) {
            if (fr->surface) fail(std::format("frame {}: a surface change the browser did not have", f));
        } else {
            const int want[4] = {int(x0), r.i(), r.i(), r.i()};
            ++rects;
            if (!fr->surface) fail(std::format("frame {}: no surface change", f));
            else
                for (int c = 0; c < 4; ++c)
                    if ((*fr->surface)[size_t(c)] != want[c]) {
                        fail(std::format("frame {}: surface rectangle [{}] {} vs {}", f, c, (*fr->surface)[size_t(c)], want[c]));
                        break;
                    }
        }
    }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
    // The end state in full.
    const double mat = r.next();
    const uint32_t n = uint32_t(r.i());
    size_t grain_diff = 0, ground_diff = 0;
    const auto& x = w.grains().positions();
    for (uint32_t i = 0; i < n * 3; ++i) grain_diff += i >= x.size() || x[i] != float(r.next());
    for (int layer = 0; layer < 2; ++layer)
        for (int z = 0; z < W; ++z)
            for (int xx = 0; xx < W; ++xx) {
                const size_t i = t.index(ix0 + xx, iz0 + z);
                ground_diff += (layer ? t.loose(i) : t.soil(i)) != float(r.next());
            }
    if (t.total_material() != mat) fail(std::format("total material {} vs {}", t.total_material(), mat));
    if (grain_diff || ground_diff) fail(std::format("end: {} grain values, {} ground values differ", grain_diff, ground_diff));
    if (step != steps) fail(std::format("{} steps run, browser {}", step, steps));
    if (r.k != r.d.size()) fail("reference not read to its end");

    const auto& s = w.stats();
    std::printf("  %d steps in %.2f s (%.2f ms a step): %d scene calls replayed, %d body poses, %d surface changes,"
                " %llu collider tiles rebuilt\n",
                step, secs, secs * 1000 / std::max(step, 1), ops_done, bodies_checked, rects,
                static_cast<unsigned long long>(s.tiles_rebuilt));
    std::printf("  first difference: bodies %d, grains %d, ground %d (-1: none)\n", first_body, first_grain, first_ground);

    // The app's diagnostic scene (sim::RiverbankDemo, the same scene driven procedurally) on the CPU solver,
    // 900 frames: the grains' volume is all accounted for, and the trench floor ends below the river's
    // surface (so the GPU water must run into it: tests/gpu_world_tests.cpp). The terrain keeps its
    // layers in f32, so its own sums drift by rounding over the many slumping moves: the same scene
    // without grains gives that drift, and the grains must add nothing to it.
    struct Demo { uint32_t spilled, left; double err, lowest, surface; uint64_t added, baked, bedded; };
    auto run_demo = [&](bool pour) -> Demo {
        auto made2 = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
        if (!made2) { fail("demo world: " + made2.error().message); return {}; }
        sim::World& w2 = **made2;
        auto& t2 = w2.terrain();
        sim::RiverbankDemo demo;
        demo.pour = pour;
        if (demo.x != site_x || demo.z != site_z || demo.dir != dir) fail("the demo's site is not the reference's");
        w2.before_step = [&](sim::World& world) { demo(world, world.stats().steps); };
        Demo o{};
        o.surface = t2.height_at(demo.x, demo.z + demo.dir * 12) + w2.depth_at(demo.x, demo.z + demo.dir * 12);
        const double v0 = t2.total_material();
        for (int f = 0; f < 900; ++f)
            if (!w2.frame(1.0 / 60)) { fail("demo frame"); break; }
        o.spilled = demo.spilled;
        o.left = w2.grains().count();
        const auto& ty = w2.grains().tally();
        o.added = ty.added;
        o.baked = ty.baked;
        o.bedded = ty.bedded;
        o.err = (t2.total_material() - v0) + o.left * sim::grain::VOL - o.spilled * sim::grain::VOL;
        o.lowest = 1e9;
        for (double d = 4; d <= 6; d += 0.25) o.lowest = std::min(o.lowest, t2.height_at(demo.x, demo.z + demo.dir * d));
        return o;
    };
    {
        const Demo g = run_demo(true), bare = run_demo(false);
        std::printf("  demo scene (CPU solver): %u grains spilled, %u left; volume unaccounted for %.2e m3"
                    " (%.2e without the grains: the terrain's f32 rounding); trench floor %.3f m, river surface %.3f m\n",
                    g.spilled, g.left, g.err, bare.err, g.lowest, g.surface);
        if (g.spilled != sim::RiverbankDemo::GRAINS) fail(std::format("{} grains spilled", g.spilled));
        // No grain lost or made twice: every grain added is still in play or went into the ground.
        std::printf("  grain tally: %llu added, %llu baked into the ground, %llu into bodies, %u in play\n",
                    static_cast<unsigned long long>(g.added), static_cast<unsigned long long>(g.baked),
                    static_cast<unsigned long long>(g.bedded), g.left);
        if (g.added != g.spilled) fail(std::format("{} grains added for {} spilled", g.added, g.spilled));
        if (g.added != g.baked + g.bedded + g.left) fail("grains lost or duplicated");
        if (std::fabs(g.err - bare.err) > 1e-4) fail(std::format("the grains lose {} m3", g.err - bare.err));
        if (std::fabs(bare.err) > 1e-3) fail(std::format("terrain drift {}", bare.err));
        if (g.left >= g.spilled / 10) fail(std::format("{} grains left", g.left));
        if (!(g.lowest < g.surface - 0.05)) fail("the trench does not reach below the river");
    }
    std::printf("%s\n", failures ? "FAILED" : "passed");
    return failures ? 1 : 0;
}
