// The game's simulation in one loop (Phase 4.4): the native terrain, Rapier with the terrain's
// colliders, the soil grains and ground slumping, stepped in the browser's own order (src/main.ts):
//
//   fixed step of 1/60 s (physicsStep), at most two a frame:
//     1. what drives the ground (the machines in the game; here `before_step`, scripted actors)
//     2. grains.step(1/60)            the grain game side and its solver backend
//     3. world.step()                 Rapier
//     4. terrain.relax(4)             ground slumping, the browser's own scheme
//   then per frame (the frame's half of Terrain.update):
//     5. the changed surface rectangle, widened by 3 vertices, handed out for the water's beds
//     6. the colliders of edited tiles rebuilt, at most every 0.1 s
//
// The water runs on the GPU (gpu::GpuWater), so it is not stepped here: whoever runs it takes the
// surface rectangle from frame(), and gives the depths it reads back to set_depth(). The ground reads
// "under water" from those depths, as the browser does (deeper than 8 cm: loose soil slumps as mud).
// Until any come back, the depths are the starting water's (water::initial_water).
//
// Portable (no window, no GPU): the CPU grain solver is the default backend; the app passes the GPU
// one. Nothing here adds behaviour: each part is the port already validated against the browser.
#pragma once

#include "core/jobs.hpp"
#include "ffi/dirt.hpp"
#include "sim/grain_backend.hpp"
#include "sim/granular.hpp"
#include "sim/terrain_colliders.hpp"
#include "terrain/terrain.hpp"
#include "water/water_common.hpp"

#include <algorithm>
#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace sim {

class World {
public:
    using Terrain = terrain::CompactTerrain;
    static constexpr double STEP = 1.0 / 60;  // PHYSICS_DT
    static constexpr int MAX_STEPS = 2;       // fixed steps a frame at most
    static constexpr int RELAX = 4;           // terrain.relax(4) every step
    static constexpr float SUBMERGED = 0.08f; // depth (m) at which the ground counts as under water

    /// Makes the grain solver once the ground it reads exists. Empty: the CPU solver (dirt_core).
    using BackendFactory = std::function<dirt::Result<std::unique_ptr<GrainBackend>>(GrainGround)>;
    struct Options {
        core::Jobs* jobs = nullptr;  // the grain solver's and the map build's threads (null: serial)
        uint32_t grain_slabs = 4;    // the CPU solver's slabs (the browser's thread count)
        BackendFactory backend;
    };

    /// Builds the world on a map (mapgen::build_map): the terrain, its colliders, the grains and the
    /// starting water's depths.
    static dirt::Result<std::unique_ptr<World>> create(terrain::Fields map, Options o);

    /// Called at the start of every fixed step, where the browser steps the machines.
    std::function<void(World&)> before_step;
    /// Called after the grains, right before the physics step (where the browser tells the forest the machines' motion).
    std::function<void(World&)> before_physics;
    /// Called right after the physics step, before the slumping (where the browser lets boulders surface).
    std::function<void(World&)> after_physics;
    /// Called at the end of every fixed step (after the slumping).
    std::function<void(World&)> after_step;

    /// One fixed step, in the browser's order (1 to 4 above).
    dirt::Result<> step();
    struct Frame {
        int steps = 0;                             // fixed steps run
        std::optional<std::array<int, 4>> surface; // vertex rectangle whose surface changed (x0, z0, x1, z1)
    };
    /// One frame of `dt` seconds (at most 0.1 s counts, as in the browser): the fixed steps due (the
    /// browser's accumulator), then 5 and 6.
    dirt::Result<Frame> frame(double dt);
    /// How far the time has got towards the next fixed step, 0..1 (to draw between two steps).
    double step_fraction() const { return std::clamp(acc_ / STEP, 0.0, 1.0); }

    /// Water depths read back from the water simulation: coarse rows [b0, b0 + rows), kCoarse cells each.
    void set_depth(uint32_t b0, uint32_t rows, const float* depth, size_t stride_floats = 1);
    /// Water depth at world (x, z) (WaterSim.depthAt), 0 off the map.
    float depth_at(double x, double z) const;
    /// Every read-back depth (kCoarse x kCoarse, 0.5 m cells, rows north to south): for the map view.
    const std::vector<float>& depths() const { return depth_; }

    Terrain& terrain() { return terrain_; }
    dirt::Physics& physics() { return phys_; }
    GranularSim<Terrain>& grains() { return *grains_; }
    TerrainColliders& colliders() { return colliders_; }
    /// A saved game's ground written into the terrain: the colliders take it now, and the water starts at the saved depths
    /// on it (before the water simulation is made: it begins from take_start_water).
    dirt::Result<> restore_ground(const std::vector<float>& depths);
    /// The starting water, for the water simulation to begin from (moved out once).
    water::Coarse take_start_water() { return std::move(start_); }

    struct Stats {
        uint64_t steps = 0, frames = 0;
        double grains_ms = 0, rapier_ms = 0, relax_ms = 0, actors_ms = 0, colliders_ms = 0;  // last step / frame
        uint64_t tiles_rebuilt = 0;
        // Sums over every step / frame so far (a frame's steps are the difference of two readings).
        double total_actors_ms = 0, total_grains_ms = 0, total_rapier_ms = 0, total_relax_ms = 0, total_colliders_ms = 0;
    };
    const Stats& stats() const { return stats_; }

private:
    World(terrain::Fields map, dirt::Physics p) : terrain_(terrain::CompactStore(std::move(map))), phys_(std::move(p)) {}

    Terrain terrain_;
    dirt::Physics phys_;
    TerrainColliders colliders_;
    std::unique_ptr<GranularSim<Terrain>> grains_;
    std::vector<float> depth_;  // coarse water depths (kCoarse^2)
    water::Coarse start_;
    double acc_ = 0;
    Stats stats_;
};

}  // namespace sim
