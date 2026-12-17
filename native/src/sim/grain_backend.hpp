// What the soil grains' game side (sim::GranularSim) needs of a solver that runs apart from it: the
// browser's GrainBackend (src/sim/grainLayout.ts), and that file's data layout.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace sim {

/// Per-bucket and per-bed record in the step data (floats): mk, mkPrev, inv, centre and radius, then shape or bed fields.
inline constexpr uint32_t REC = 68;
/// Edit ops: 12 floats each (type, i, j, 0 | x, y, z, 0 | vx, vy, vz, 0).
inline constexpr uint32_t OP = 12;
inline constexpr int OP_ADD = 1, OP_MOVE = 2, OP_SETV = 3, OP_SPILL = 4;
/// Most substeps in one step.
inline constexpr int MAX_SUB = 8;

/// Positions (xyz, w: age) and velocities (xyz, w: 0) of the first n grains, as of step seq.
struct Snapshot {
    int64_t seq = 0;
    uint32_t n = 0;
    std::vector<float> x, v;
};

/// One step for a solver, laid out as the offsets say (see GranularSim::gpu_step).
struct StepInput {
    uint32_t n = 0;
    double h = 0;
    uint32_t substeps = 0, n_b = 0, n_bed = 0, n_ops = 0;
    std::span<const float> data;
    uint32_t bk_off = 0, bed_off = 0, bed_h_off = 0, ops_off = 0;
};

/// Solver parameters (the browser's GpuParams).
struct GrainParams {
    uint32_t max;
    double r, cell_s, gy, mu_s, mu_k, mu_g, omega, v_max, v_fresh, dv_max, damp, plate, under_floor;
    uint32_t iters;
};

/// The ground as a solver reads it: vertex heights, and the vertices changed since the last call
/// (x0, z0, x1, z1; the browser's Terrain.takeGpuRect).
struct GrainGround {
    int n_cells;         // ground cells a side
    double cell, half;   // cell size, half the map (m)
    std::function<double(size_t)> height;
    std::function<std::optional<std::array<int, 4>>()> take_rect;
};

/// Steps queued on a solver before the game holds back (grainLayout.ts MAX_BEHIND).
inline constexpr int MAX_BEHIND = 4;

class GrainBackend {
public:
    virtual ~GrainBackend() = default;
    virtual uint32_t max() const = 0;
    /// Too far behind to take another step.
    virtual bool busy() const = 0;
    /// It stopped working: the game can no longer step the grains.
    virtual bool lost() const = 0;
    virtual void set_shapes(std::span<const float> data) = 0;
    /// The step's sequence number, or -1 if it was too busy (nothing was done).
    virtual int64_t step(const StepInput& in) = 0;
    virtual std::optional<Snapshot> take_snapshot() = 0;
};

}  // namespace sim
