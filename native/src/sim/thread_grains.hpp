// The soil grains' CPU solver: the browser's soil threads (src/sim/grainsWorker.ts and grainWorker.ts)
// with shared memory instead of messages. dirt_core's coordinator (through the FFI) applies the game's
// edits and cuts the grains into slabs; dirt_core's slab kernel solves each slab on the job pool; after
// every solver iteration each slab's ghosts are copied straight from the slabs that own them. The
// result is the same as the browser's threads, to the bit, for the same number of slabs.
//
// Synchronous: step() solves the step before it returns, and its grains are handed over at the next
// take_snapshot() (one step late, as the browser's threads deliver them when they keep up). The
// ground each slab reads is the browser's ground window (sim/ground_tiles.hpp): tiles round the grains
// and solids, and a coarse grid elsewhere.
#pragma once

#include "core/jobs.hpp"
#include "ffi/dirt.hpp"
#include "sim/grain_backend.hpp"
#include "sim/ground_tiles.hpp"

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace sim {

class ThreadGrains final : public GrainBackend {
public:
    struct Ground {
        int n_cells;         // ground cells a side
        double cell, half;   // cell size, half the map (m)
        std::function<double(size_t)> height;                         // vertex heights
        std::function<std::optional<std::array<int, 4>>()> take_rect;  // vertices changed since the last call
    };
    /// `slabs`: most slabs a step is cut into (the browser's thread count). `jobs` may be null (serial).
    static dirt::Result<std::unique_ptr<ThreadGrains>> create(const GrainParams& p, Ground ground, uint32_t slabs, core::Jobs* jobs);

    uint32_t max() const override { return prm_.max; }
    bool busy() const override { return false; }
    bool lost() const override { return !error_.empty(); }
    void set_shapes(std::span<const float> data) override;
    int64_t step(const StepInput& in) override;
    std::optional<Snapshot> take_snapshot() override;

    /// Why the solver stopped (empty while it works).
    const std::string& error() const { return error_; }
    /// Slabs the last step was cut into; ground reads that found no tile (should stay 0); tiles held.
    uint32_t slabs_used() const { return used_; }
    uint32_t ground_misses();
    uint32_t tiles_loaded() const { return uint32_t(tiles_.loaded()); }

private:
    ThreadGrains(const GrainParams& p, Ground g, uint32_t slabs, core::Jobs* jobs, dirt::Coordinator c);
    dirt::Result<> solve(const StepInput& in, int64_t seq);
    dirt::Result<> ground(const StepInput& in);

    GrainParams prm_;
    Ground g_;
    uint32_t k_;
    core::Jobs* jobs_;
    dirt::Coordinator coord_;
    std::vector<dirt::Slab> slabs_;
    TileTracker tiles_;
    std::vector<float> last_x_;
    uint32_t last_n_ = 0, used_ = 0;
    int64_t seq_ = 0;
    std::optional<Snapshot> snap_;
    std::string error_;
};

}  // namespace sim
