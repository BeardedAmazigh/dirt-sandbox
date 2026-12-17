// The proposed ground slumping: the browser's rules (src/terrain.ts: start and stop angles for
// loose soil and mud, wall failure of compact soil, the 2 mm threshold), computed as fluxes
// (Jacobi) instead of in place (Gauss-Seidel):
//   pass 1: from the heights as they stand, what each vertex sends to each of its 8 neighbours,
//           scaled so it never sends more loose (or compact) soil than it has;
//   pass 2: every vertex takes its sends off and adds what its neighbours send it.
// No vertex sees another's result of the same iteration, so the result does not depend on scan
// order: no directional bias, the same answer on any number of threads, and the same scheme as the
// GPU version (shaders/slump.hlsl). Dirty tracking is the browser's: per 32-cell block, the
// rectangle of changed vertices, grown by one for the next iteration.
#pragma once

#include "core/jobs.hpp"
#include "terrain/ground.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace terrain {

// Rates found by sweeping 0.1 to 0.3 over the test scenes (docs/NATIVE_PHASE3.md): above 0.2 the
// simultaneous update overshoots and never settles; 0.15 gives the reference's heaps in every scene
// (0.2 flattens mud heaps); wall failure at 0.2 keeps the pit's shape (0.25 leaves walls 3-4 deg
// flatter, 0.3 widens the pit).
struct FluxParams {
    double loose_rate = 0.15;   // share of a pair's excess sent per iteration (the browser: 0.2, in place)
    double compact_rate = 0.2;  // the same for wall failure (browser: 0.4)
};

class FluxSlump {
public:
    FluxSlump(const Ground& g, FluxParams p = {}, core::Jobs* jobs = nullptr);
    ~FluxSlump();
    void mark(uint32_t ix, uint32_t iz);
    /// Up to `iterations` iterations; stops early once nothing moves. Returns iterations run.
    int relax(Ground& g, int iterations, Changes* changes = nullptr);
    size_t dirty_blocks() const { return list_.size(); }

private:
    struct Slot;
    using Rect = std::array<int32_t, 4>;
    void split(const std::vector<uint32_t>& from, const std::vector<Rect>& rects, int32_t grow, int32_t lo, int32_t hi,
               std::vector<uint32_t>& list, std::vector<Rect>& out) const;
    FluxParams p_;
    core::Jobs* jobs_;
    uint32_t n_, bs_;
    std::vector<Rect> dirty_;            // per block: changed vertices (x0 < 0: clean)
    std::vector<uint32_t> list_;         // blocks with a dirty rectangle
    std::vector<Rect> scan_, apply_;     // per block, this iteration: pass 1 and pass 2 rectangles
    std::vector<uint32_t> scan_list_, apply_list_;
    std::vector<int32_t> slot_of_;       // per block: its scratch in slots_, or -1
    std::vector<std::unique_ptr<Slot>> slots_;
    std::vector<uint8_t> moved_;         // per apply item
};

}  // namespace terrain
