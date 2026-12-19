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
// trench; the river keeps its depth; the grains' volume is all accounted for and most have settled; the
// device and the grain solver are never lost.
#include "core/jobs.hpp"
#include "gpu/grains_gpu.hpp"
#include "gpu/world_gpu.hpp"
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
    uint32_t spilled = 0;
    uint32_t seed = 99;
    auto rnd = [&] {
        seed += 0x6d2b79f5u;
        uint32_t x = seed;
        x = (x ^ (x >> 15)) * (x | 1u);
        x ^= x + (x ^ (x >> 7)) * (x | 61u);
        return double(x ^ (x >> 14)) / 4294967296.0;
    };
    w.before_step = [&](sim::World& world) {
        const uint64_t s = world.stats().steps;
        const double len = 10;
        if (s < 240) {
            const double cz = sz + dir * (double(s) / 240) * len;
            const int ix = int(std::lround((sx + T::HALF) / T::CELL)), iz = int(std::lround((cz + T::HALF) / T::CELL));
            double vol = 0;
            for (int dz = -1; dz <= 1; ++dz)
                for (int dx = -1; dx <= 1; ++dx) vol += t.take(ix + dx, iz + dz, 0.03);
            if (vol > 0) t.deposit(sx + 2.5, cz, vol);
        }
        if (s >= 30 && s < 270 && s % 3 == 0) {
            const double cz = sz + dir * (double(s) / 270) * len;
            for (int k = 0; k < 5; ++k) {
                const double x = sx + 2.5 + (rnd() - 0.5) * 0.8, z = cz + (rnd() - 0.5) * 0.8;
                const double y = t.height_at(x, z) + 1.2 + k * 0.12;
                if (world.grains().spill(x, y, z, (rnd() - 0.5) * 0.6, -rnd() * 0.5, (rnd() - 0.5) * 0.6)) ++spilled;
            }
        }
    };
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
    const double err = (t.total_material() - v0) + left * sim::grain::VOL - spilled * sim::grain::VOL;
    std::printf("  grains: %u spilled, %u still grains; volume unaccounted for %.2e m3\n", spilled, left, err);
    CHECK(spilled == 400, "{} grains spilled", spilled);
    CHECK(std::fabs(err) < 1e-4, "volume {}", err);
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
