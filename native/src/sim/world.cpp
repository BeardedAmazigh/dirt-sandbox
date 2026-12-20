#include "sim/world.hpp"

#include "profile.hpp"
#include "sim/thread_grains.hpp"
#include "water/water_init.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace sim {
namespace {
double ms_since(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

dirt::Result<std::unique_ptr<World>> World::create(terrain::Fields map, Options o) {
    ZoneScopedN("World create");
    auto phys = dirt::Physics::create({0, -9.81f, 0}, float(STEP));
    if (!phys) return std::unexpected(phys.error());
    std::unique_ptr<World> w(new World(std::move(map), std::move(*phys)));
    Terrain& t = w->terrain_;
    // The terrain's constructor builds every collider tile once.
    if (auto r = w->colliders_.rebuild(w->phys_, t); !r) return std::unexpected(r.error());
    // The water as it starts, and its depths for "under water".
    w->start_ = water::initial_water([&t](size_t i) { return t.height(i); });
    w->depth_ = w->start_.depth;
    t.submerged = [wp = w.get()](int ix, int iz) {
        return wp->depth_at(ix * Terrain::CELL - Terrain::HALF, iz * Terrain::CELL - Terrain::HALF) > SUBMERGED;
    };
    // The grains, on the backend asked for.
    GrainGround g{Terrain::N, Terrain::CELL, Terrain::HALF, [&t](size_t i) { return t.height(i); },
                  [&t] { return t.take_gpu_rect(); }};
    std::unique_ptr<GrainBackend> backend;
    if (o.backend) {
        auto b = o.backend(std::move(g));
        if (!b) return std::unexpected(b.error());
        backend = std::move(*b);
    } else {
        auto b = ThreadGrains::create(grain::params(), std::move(g), o.grain_slabs, o.jobs);
        if (!b) return std::unexpected(b.error());
        backend = std::move(*b);
    }
    w->grains_ = std::make_unique<GranularSim<Terrain>>(t, std::move(backend));
    return w;
}

dirt::Result<> World::step() {
    ZoneScopedN("World step");
    using clock = std::chrono::steady_clock;
    auto t0 = clock::now();
    if (before_step) before_step(*this);
    stats_.actors_ms = ms_since(t0);
    stats_.total_actors_ms += stats_.actors_ms;
    t0 = clock::now();
    {
        ZoneScopedN("Grains");
        grains_->step(STEP);
    }
    stats_.grains_ms = ms_since(t0);
    stats_.total_grains_ms += stats_.grains_ms;
    t0 = clock::now();
    if (before_physics) before_physics(*this);
    {
        ZoneScopedN("Rapier");
        if (auto r = phys_.step(); !r) return r;
    }
    if (after_physics) after_physics(*this);
    stats_.rapier_ms = ms_since(t0);
    stats_.total_rapier_ms += stats_.rapier_ms;
    t0 = clock::now();
    {
        ZoneScopedN("Relax");
        terrain_.relax(RELAX);
    }
    stats_.relax_ms = ms_since(t0);
    stats_.total_relax_ms += stats_.relax_ms;
    ++stats_.steps;
    if (after_step) after_step(*this);
    return {};
}

dirt::Result<World::Frame> World::frame(double dt) {
    ZoneScopedN("World frame");
    Frame f;
    dt = std::min(dt, 0.1);
    // The browser's accumulator: at most two steps; a late frame runs the game slow, not unstable.
    acc_ += dt;
    while (acc_ >= STEP && f.steps < MAX_STEPS) {
        if (auto r = step(); !r) return std::unexpected(r.error());
        acc_ -= STEP;
        ++f.steps;
    }
    if (f.steps == MAX_STEPS) acc_ = std::min(acc_, STEP);
    // Terrain.update: the changed surface for the water's beds, then the colliders.
    if (auto r = terrain_.take_surface_rect()) {
        const int N = Terrain::N;
        f.surface = std::array<int, 4>{std::max(0, (*r)[0] - 3), std::max(0, (*r)[1] - 3), std::min(N, (*r)[2] + 3),
                                       std::min(N, (*r)[3] + 3)};
    }
    const auto t0 = std::chrono::steady_clock::now();
    if (auto r = colliders_.update(phys_, terrain_, dt); !r) return std::unexpected(r.error());
    stats_.colliders_ms = ms_since(t0);
    stats_.total_colliders_ms += stats_.colliders_ms;
    stats_.tiles_rebuilt = colliders_.tiles_rebuilt();
    ++stats_.frames;
    return f;
}

void World::set_depth(uint32_t b0, uint32_t rows, const float* depth, size_t stride) {
    const size_t S = water::kCoarse;
    for (size_t k = 0; k < size_t(rows) * S && (b0 * S + k) < depth_.size(); ++k) depth_[b0 * S + k] = depth[k * stride];
}

float World::depth_at(double x, double z) const {
    const double WC = 2 * water::kCellD;
    const int a = int(std::floor((x + water::kHalf) / WC)), b = int(std::floor((z + water::kHalf) / WC));
    const int S = int(water::kCoarse);
    return a < 0 || b < 0 || a >= S || b >= S ? 0.f : depth_[size_t(b) * S + size_t(a)];
}

}  // namespace sim
