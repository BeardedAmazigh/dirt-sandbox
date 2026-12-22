#include "app/diag_world.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "profile.hpp"

namespace app {
namespace {
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

// The browser's grain parameters (src/grains: R 0.08, friction, limits), and a 128 x 0.25 m ground.
DirtSlabParams grain_params() {
    return {0.08, 0.19, -9.81, 0.85, 0.55, 0.9, 6, 2, 0.5, 0.998, 0.06, 0.7, 128, 129, 0.25, 16};
}
constexpr uint32_t kSub = 2, kIters = 4;
constexpr double kMargin = 0.03;
constexpr uint64_t kRoundSteps = 20 * 60;
}  // namespace

dirt::Result<DiagWorld> DiagWorld::create(uint32_t grains) {
    auto p = dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f);
    if (!p) return std::unexpected(p.error());
    auto s = dirt::Slab::create(grain_params());
    if (!s) return std::unexpected(s.error());
    DiagWorld w(std::move(*p), std::move(*s));
    w.grains_ = grains;

    // The FFI tests' heightfield: 0.3 sin(0.4 r) cos(0.3 c), column-major.
    const uint32_t n = kCells + 1;
    w.heights_.resize(size_t(n) * n);
    for (uint32_t c = 0; c < n; ++c)
        for (uint32_t r = 0; r < n; ++r) w.heights_[r + c * n] = 0.3f * std::sin(r * 0.4f) * std::cos(c * 0.3f);
    if (auto r = w.phys_.add_heightfield(kCells, kCells, w.heights_, {kExtent, 1, kExtent}, {0, 0, 0}, 0.9f); !r)
        return std::unexpected(r.error());

    // Flat ground for the grains.
    const auto prm = grain_params();
    if (auto r = w.slab_.resize(DIRT_SLAB_H, size_t(prm.t_v) * prm.t_v); !r) return std::unexpected(r.error());
    if (auto r = w.slab_.ensure(grains); !r) return std::unexpected(r.error());
    if (auto r = w.reset(); !r) return std::unexpected(r.error());
    return w;
}

dirt::Result<> DiagWorld::drop_bodies() {
    for (auto b : bodies_)
        if (auto r = phys_.remove_body(b); !r) return r;
    bodies_.clear();
    sizes_.clear();
    uint32_t seed = 2024 + round_;
    auto rnd = [&] { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.f; };
    for (uint32_t i = 0; i < kBodies; ++i) {
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {(rnd() - 0.5f) * 5, 1.5f + i * 0.35f, (rnd() - 0.5f) * 5}, {0, 0, 0, 1},
                       {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        auto b = phys_.add_body(d);
        if (!b) return std::unexpected(b.error());
        const bool box = i % 2;
        DirtColliderDesc c{box ? uint32_t(DIRT_SHAPE_CUBOID) : uint32_t(DIRT_SHAPE_BALL),
                           {box ? 0.3f : 0.2f, 0.2f, 0.25f}, {0, 0, 0}, {0, 0, 0, 1}, 1 + 0.1f * i, 0.6f, 0.1f, 0, 0, 0, 0, nullptr, 0, 0};
        if (auto r = phys_.add_collider(*b, c); !r) return std::unexpected(r.error());
        bodies_.push_back(*b);
        sizes_.push_back(box ? -0.3f : 0.2f);
    }
    poses_.assign(bodies_.size() * 7, 0.f);
    return {};
}

dirt::Result<> DiagWorld::drop_grains() {
    // A column of grains on a jittered lattice, at rest: it collapses into a heap.
    auto X = slab_.view(DIRT_SLAB_X);
    auto V = slab_.view(DIRT_SLAB_V);
    if (!X) return std::unexpected(X.error());
    if (!V) return std::unexpected(V.error());
    const float sp = 2.1f * kGrainR;
    const uint32_t side = 7;  // 7 x 7 grains per layer
    uint32_t seed = 77 + round_;
    auto jit = [&] { seed = seed * 1664525u + 1013904223u; return ((seed >> 8) / 16777216.f - 0.5f) * 0.02f; };
    for (uint32_t i = 0; i < grains_; ++i) {
        const uint32_t layer = i / (side * side), k = i % (side * side);
        float* x = &(*X)[size_t(i) * 4];
        x[0] = kGrainX + (float(k % side) - side / 2.f) * sp + jit();
        x[1] = kGrainR + layer * sp;
        x[2] = kGrainZ + (float(k / side) - side / 2.f) * sp + jit();
        x[3] = 0;
        std::fill_n(&(*V)[size_t(i) * 4], 4, 0.f);
    }
    return slab_.set_counts({grains_, 0, 0, 0, 0, 0, 0});
}

dirt::Result<> DiagWorld::reset() {
    if (auto r = drop_bodies(); !r) return r;
    if (auto r = drop_grains(); !r) return r;
    ++round_;
    return {};
}

dirt::Result<> DiagWorld::probe() {
    // 16 rays straight down onto the heightfield, in one batched call.
    std::array<float, 16 * 6> rays{};
    for (uint32_t k = 0; k < 16; ++k) {
        float* r = &rays[k * 6];
        r[0] = (float(k % 4) - 1.5f) * 1.5f;
        r[1] = 5;
        r[2] = (float(k / 4) - 1.5f) * 1.5f;
        r[4] = -1;
    }
    std::array<float, 16> toi{};
    if (auto r = phys_.cast_rays(rays, 10, toi); !r) return r;
    stats_.rays = 16;
    stats_.rays_hit = uint32_t(std::ranges::count_if(toi, [](float t) { return t >= 0; }));
    return {};
}

dirt::Result<> DiagWorld::step() {
    ZoneScopedN("Diagnostic world step");
    if (stats_.steps > 0 && stats_.steps % kRoundSteps == 0)
        if (auto r = reset(); !r) return r;
    auto t0 = Clock::now();
    {
        ZoneScopedN("Rapier step");
        if (auto r = phys_.step(); !r) return r;
    }
    stats_.rapier_ms = ms_since(t0);
    t0 = Clock::now();
    {
        ZoneScopedN("Grain substeps");
        for (uint32_t k = 0; k < kSub; ++k)
            if (auto r = slab_.substep(1.0 / 60 / kSub, k, kIters, kMargin); !r) return r;
    }
    stats_.grains_ms = ms_since(t0);
    if (stats_.steps % 60 == 0) {
        if (auto r = probe(); !r) return r;
        auto c = phys_.counts();
        if (!c) return std::unexpected(c.error());
        stats_.rapier = *c;
        auto g = slab_.ground_stats();
        if (!g) return std::unexpected(g.error());
        stats_.ground_misses = (*g)[0];
        auto X = slab_.view(DIRT_SLAB_X);
        if (!X) return std::unexpected(X.error());
        float top = 0;
        for (uint32_t i = 0; i < grains_; ++i) top = std::max(top, (*X)[size_t(i) * 4 + 1]);
        stats_.heap_top = top;
    }
    ++stats_.steps;
    return {};
}

dirt::Result<> DiagWorld::body_spheres(std::span<float> out4) {
    if (auto r = phys_.read_poses(bodies_, poses_); !r) return r;
    for (size_t i = 0; i < bodies_.size() && (i + 1) * 4 <= out4.size(); ++i) {
        std::copy_n(&poses_[i * 7], 3, &out4[i * 4]);
        out4[i * 4 + 3] = sizes_[i];
    }
    return {};
}

dirt::Result<std::span<const float>> DiagWorld::grains() {
    auto X = slab_.view(DIRT_SLAB_X);
    if (!X) return std::unexpected(X.error());
    return std::span<const float>(X->data(), size_t(grains_) * 4);
}

}  // namespace app
