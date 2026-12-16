// The application's live diagnostic world (Phase 2; not gameplay). It runs the existing Rust systems
// through the C ABI every fixed step, so the window shows them working inside the native process:
//   - Rapier: 24 balls and boxes dropped on a 32 x 32 heightfield (the test scene of the FFI tests),
//     dropped again every 20 s (bodies removed and re-added through the ABI);
//   - dirt_core: the browser's grain solver, with a column of grains collapsing into a heap on flat
//     ground, with the browser's parameters (2 substeps x 4 iterations).
// No behaviour is added or changed: both are the existing libraries, called as the browser calls them.
#pragma once

#include "ffi/dirt.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace app {

class DiagWorld {
public:
    static constexpr uint32_t kCells = 32;        // heightfield cells per side
    static constexpr float kExtent = 8.f;         // metres
    static constexpr uint32_t kBodies = 24;
    static constexpr float kGrainX = 8.f, kGrainZ = 0.f;  // where the grain column stands
    static constexpr float kGrainR = 0.08f;

    static dirt::Result<DiagWorld> create(uint32_t grains);
    /// One fixed step of 1/60 s: Rapier, then the grain solver's substeps.
    dirt::Result<> step();
    /// Drops the bodies and the grain column again.
    dirt::Result<> reset();

    /// Heights handed to Rapier, column-major (kCells+1)^2.
    std::span<const float> heights() const { return heights_; }
    /// x, y, z, size (ball radius > 0, box half extent < 0) of each body, from Rapier's poses.
    dirt::Result<> body_spheres(std::span<float> out4);
    /// The grain solver's positions in place (x, y, z, age), no copy.
    dirt::Result<std::span<const float>> grains();
    uint32_t grain_count() const { return grains_; }

    struct Stats {
        dirt::PhysicsCounts rapier;
        uint64_t steps = 0;
        double rapier_ms = 0, grains_ms = 0;  // last step, CPU
        uint32_t ground_misses = 0;
        uint32_t rays_hit = 0, rays = 0;      // last probe of the heightfield by ray casts
        float heap_top = 0;                   // highest grain (m)
    };
    const Stats& stats() const { return stats_; }

private:
    DiagWorld(dirt::Physics p, dirt::Slab s) : phys_(std::move(p)), slab_(std::move(s)) {}
    dirt::Result<> drop_bodies();
    dirt::Result<> drop_grains();
    dirt::Result<> probe();

    dirt::Physics phys_;
    dirt::Slab slab_;
    std::vector<float> heights_;
    std::vector<DirtBody> bodies_;
    std::vector<float> sizes_;
    std::vector<float> poses_;
    uint32_t grains_ = 0;
    uint32_t round_ = 0;
    Stats stats_;
};

}  // namespace app
