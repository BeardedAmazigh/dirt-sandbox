// The game loop with its GPU half (Phase 4.4): sim::World (terrain, Rapier, grains, slumping) with the
// grains on the GPU solver, and gpu::WorldGpu (the ground mirrored on the GPU, the GPU water started
// from the browser's starting water, its read-back depths fed to the ground). WARP in CI.
//
// The scene is the world reference's river bank (data/world_ref.f64 gives the site): a trench dug from
// dry land into the river, its spoil heaped beside it, grains poured on the spoil, every frame paced at
// 60 Hz as the game runs. The trench floor ends up below the river's surface (about 0.1 to 0.45 m 4 to
// 6 m from where the water stood), so the river must run into it, through the whole chain: terrain edit,
// surface rectangle, ground mirror upload, water beds, water ticks, band read back, world depths.
//
// Checks: the GPU's copy of the ground is the terrain's, bit for bit; water stands in the dry part of the
// trench; the river keeps its depth; the grains' volume is accounted for (to the terrain's f32 drift) and
// most have settled; the
// device and the grain solver are never lost.
#include "core/jobs.hpp"
#include "gpu/grains_gpu.hpp"
#include "gpu/world_gpu.hpp"
#include "sim/riverbank_demo.hpp"
#include "terrain/mapgen.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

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
template <class R>
auto must(R&& r, const char* what) {
    if (!r) {
        std::printf("FATAL %s: %s\n", what, gpu::describe(r.error()).c_str());
        std::exit(2);
    }
    if constexpr (!std::is_void_v<typename std::remove_cvref_t<R>::value_type>) return std::move(*r);
}
}  // namespace

int main(int argc, char** argv) {
    bool warp = true, debug = false;
    std::string data = "tests/data";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--warp") warp = true;
        else if (a == "--hardware") warp = false;
        else if (a == "--debug") debug = true;
        else data = a;
    }
    // The site: the world reference's river bank.
    double site[3];
    {
        std::ifstream f(data + "/world_ref.f64", std::ios::binary);
        double h[6];
        if (!f.read(reinterpret_cast<char*>(h), sizeof h)) { std::printf("FATAL: no world_ref.f64\n"); return 2; }
        site[0] = h[3]; site[1] = h[4]; site[2] = h[5];
    }
    const double sx = site[0], sz = site[1], dir = site[2];
    std::printf("site (%.2f, %.2f), water towards %cz\n", sx, sz, dir > 0 ? '+' : '-');

    auto dev = must(gpu::Device::create({warp, debug}), "device");
    std::printf("adapter: %s\n", dev.info().name.c_str());
    auto ring = must(gpu::FrameRing::create(dev.raw()), "frame ring");
    core::Jobs jobs;
    gpu::GpuGrains* grains_gpu = nullptr;
    sim::World::Options opt{&jobs, 4, [&](sim::GrainGround g) -> dirt::Result<std::unique_ptr<sim::GrainBackend>> {
        auto r = gpu::GpuGrains::create(dev, sim::grain::params(), std::move(g));
        if (!r) return std::unexpected(dirt::Error{DIRT_ERR_INVALID, gpu::describe(r.error())});
        grains_gpu = r->get();
        return std::unique_ptr<sim::GrainBackend>(std::move(*r));
    }};
    auto t0 = std::chrono::steady_clock::now();
    auto made = sim::World::create(mapgen::build_map(&jobs), std::move(opt));
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& w = **made;
    auto wg = must(gpu::WorldGpu::create(dev, ring, w), "WorldGpu");
    std::printf("world and its GPU half built in %.1f s; GPU memory %.0f MB (ground mirror and water)\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), wg->bytes() / 1048576.0);
    auto& t = w.terrain();
    using T = sim::World::Terrain;

    // The scene, driven from the world's step (before grains, Rapier and slumping, as the machines are).
    sim::RiverbankDemo demo{sx, sz, dir};
    w.before_step = [&](sim::World& world) { demo(world, world.stats().steps); };
    const double v0 = t.total_material();

    // 900 frames at 60 Hz, paced as the game is (the GPU grain solver runs a few steps behind).
    const int frames = 900;
    const double dt = 1.0 / 60;
    auto next = std::chrono::steady_clock::now();
    t0 = next;
    bool lost = false;
    for (int f = 0; f < frames && !lost; ++f) {
        next += std::chrono::microseconds(16667);
        auto fr = w.frame(dt);
        if (!fr) { std::printf("FATAL frame %d: %s\n", f, fr.error().message.c_str()); return 2; }
        const uint32_t slot = ring.slot();
        auto cl = ring.begin(dev);
        if (!cl) { std::printf("FATAL begin: %s\n", gpu::describe(cl.error()).c_str()); return 2; }
        if (auto r = wg->record(*cl, slot, dt, fr->surface); !r) { std::printf("FATAL record: %s\n", gpu::describe(r.error()).c_str()); return 2; }
        if (auto r = ring.end(dev); !r) { std::printf("FATAL end: %s\n", gpu::describe(r.error()).c_str()); return 2; }
        lost = w.grains().backend().lost();
        std::this_thread::sleep_until(next);
    }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    CHECK(!lost, "the grain solver was lost: {}", grains_gpu ? grains_gpu->error() : std::string());
    if (grains_gpu) CHECK(grains_gpu->idle().has_value(), "the grain solver did not finish");
    must(dev.wait_idle(), "wait");

    // The GPU's copy of the ground, bit for bit.
    {
        const uint64_t bytes = uint64_t(T::V) * T::V * 4;
        auto rb = must(dev.buffer(bytes * 3, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST), "readback");
        auto* cl = must(ring.begin(dev), "begin");
        auto g = wg->ground();
        gpu::Resource* L[3] = {g.rock, g.soil, g.loose};
        for (int k = 0; k < 3; ++k) {
            const auto was = L[k]->state;
            L[k]->transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
            cl->CopyBufferRegion(rb.get(), bytes * uint64_t(k), L[k]->get(), 0, bytes);
            L[k]->transition(cl, was);
        }
        must(ring.end(dev), "end");
        must(dev.wait_idle(), "wait");
        void* p = nullptr;
        D3D12_RANGE all{0, SIZE_T(bytes * 3)};
        CHECK(SUCCEEDED(rb.res->Map(0, &all, &p)), "map");
        auto& st = t.store();
        const float* cpu[3] = {st.rock(), st.soil(), st.loose()};
        size_t diff = 0;
        for (int k = 0; k < 3; ++k)
            diff += size_t(std::memcmp(static_cast<const uint8_t*>(p) + bytes * uint64_t(k), cpu[k], bytes) != 0);
        rb.res->Unmap(0, nullptr);
        std::printf("  ground mirror: %zu of 3 layers differ from the terrain (%llu uploads, %.2f MB)\n", diff,
                    static_cast<unsigned long long>(wg->stats().uploads), wg->stats().uploaded_bytes / 1048576.0);
        CHECK(diff == 0, "the GPU's ground is not the terrain's");
    }

    // Water along the trench, as the world now reads it (the GPU water's bands).
    std::printf("  along the trench (m from the site towards the water): ground, water depth\n");
    for (int d = 0; d <= 12; d += 2) {
        const double z = sz + dir * d;
        std::printf("    %2d m  %7.3f  %.3f\n", d, t.height_at(sx, z), double(w.depth_at(sx, z)));
    }
    const float in_trench = std::max({w.depth_at(sx, sz + dir * 4), w.depth_at(sx, sz + dir * 5), w.depth_at(sx, sz + dir * 6)});
    CHECK(in_trench > 0.05f, "no water ran into the trench: {} m", in_trench);
    const float river = w.depth_at(sx, sz + dir * 12);
    CHECK(river > 0.5f && river < 1.8f, "the river's depth {}", river);
    CHECK(wg->stats().bands > 100, "{} bands read back", wg->stats().bands);

    // The grains: all their volume accounted for, most settled into the ground.
    const uint32_t left = w.grains().count();
    const uint32_t spilled = demo.spilled;
    const double err = (t.total_material() - v0) + left * sim::grain::VOL - spilled * sim::grain::VOL;
    std::printf("  grains: %u spilled, %u still grains; volume unaccounted for %.2e m3\n", spilled, left, err);
    CHECK(spilled == sim::RiverbankDemo::GRAINS, "{} grains spilled", spilled);
    // No grain lost or made twice: every grain added is still in play or went into the ground or a body.
    const auto& ty = w.grains().tally();
    std::printf("  grain tally: %llu added, %llu baked, %llu into bodies, %u in play\n", static_cast<unsigned long long>(ty.added),
                static_cast<unsigned long long>(ty.baked), static_cast<unsigned long long>(ty.bedded), left);
    CHECK(ty.added == spilled, "{} grains added for {} spilled", ty.added, spilled);
    CHECK(ty.added == ty.baked + ty.bedded + left, "grains lost or duplicated");
    // The terrain's f32 layers drift by about 1.7e-4 m3 over this scene's slumping on their own (the same
    // scene without grains, tests/sim_world_tests.cpp; the browser's arrays are f32 too): the grains may add
    // little to that.
    CHECK(std::fabs(err) < 1e-3, "volume {}", err);
    CHECK(left < spilled / 10, "{} grains left", left);

    const auto& s = w.stats();
    std::printf("  %d frames in %.1f s (paced at 60 Hz): %llu steps, %llu water ticks, %llu bands, %llu collider tiles rebuilt;"
                " last step: grains %.2f ms, Rapier %.2f ms, slumping %.2f ms\n",
                frames, secs, static_cast<unsigned long long>(s.steps), static_cast<unsigned long long>(wg->stats().ticks),
                static_cast<unsigned long long>(wg->stats().bands), static_cast<unsigned long long>(s.tiles_rebuilt),
                s.grains_ms, s.rapier_ms, s.relax_ms);
    std::printf("  (WARP: correctness only; its timings say nothing about real hardware)\n");
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
