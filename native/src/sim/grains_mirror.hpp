// The GPU grain solver's passes (shaders/grains.hlsl, the browser's src/gpu/grainsGpu.ts) in C++ single
// precision, run serially: for checking the shader's logic against the browser on machines without
// Direct3D 12 (tests/gpu_grains_tests.cpp), and as a readable statement of what the GPU does.
//
// The one difference from a GPU: a grain's rank in its hash cell (an atomic counter there) is its order
// in the grain list here, so a run is repeatable. On a GPU that order, and with it the last bit of a
// grain's summed contacts, can change from run to run.
//
// Synchronous: step() solves the step before it returns; its grains come back at the next
// take_snapshot().
#pragma once

#include "sim/grain_backend.hpp"

#include <vector>

namespace sim {

class MirrorGrains final : public GrainBackend {
public:
    MirrorGrains(const GrainParams& p, GrainGround ground);

    uint32_t max() const override { return prm_.max; }
    bool busy() const override { return false; }
    bool lost() const override { return false; }
    void set_shapes(std::span<const float> data) override { f_.assign(data.begin(), data.end()); }
    int64_t step(const StepInput& in) override;
    std::optional<Snapshot> take_snapshot() override;

    /// Sets the first n grains' positions (w: age) and velocities, n x 4 floats each (a read-back).
    void load_state(std::span<const float> x, std::span<const float> v);
    /// Gives grains their ranks in a hash cell in reverse list order (for measuring how much that order
    /// alone changes the result).
    bool reverse_ranks = false;
    /// Non-zero: ranks in a cell given in a shuffled order, new each substep, from this seed. The GPU's atomic
    /// counters hand out ranks in whatever order threads arrive; this samples that spread on the CPU.
    uint64_t rank_seed = 0;
    /// Non-zero: every division and square root up to 1 ULP off, as Direct3D allows a graphics card, from this seed.
    /// The software renderer and the reference round to the nearest float; a card need not.
    uint64_t round_seed = 0;

    struct F4 { float x, y, z, w; };

private:
    uint64_t rank_state_ = 0;  // the shuffle's generator (seeded from rank_seed on first use)
    struct P;  // this step's parameters (the shader's constants)
    void edits(const P& c);
    void predict(const P& c, uint32_t i);
    void scan();
    void contacts(const P& c, uint32_t i);
    void boundary(const P& c, uint32_t i);
    void finish(const P& c, uint32_t i);
    float height_at(const P& c, float x, float z) const;

    GrainParams prm_;
    GrainGround g_;
    uint32_t v_;                 // ground vertices a side
    std::vector<float> h_;       // ground heights
    std::vector<F4> s_;          // positions | previous positions | velocities | scratch (4 x max)
    std::vector<uint32_t> i_;    // cells (4 per grain) | rank | sorted | cell starts
    std::vector<uint32_t> c_;    // grains per hash cell
    std::vector<float> f_, d_;   // shapes; this step's data
    int64_t seq_ = 0;
    std::optional<Snapshot> snap_;
};

}  // namespace sim
