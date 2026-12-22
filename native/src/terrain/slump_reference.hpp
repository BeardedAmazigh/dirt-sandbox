// The browser's ground slumping (Terrain.relax in src/terrain.ts), ported line for line: the
// reference the optimised versions are checked against. In-place Gauss-Seidel over dirty
// rectangles kept per 32-cell block, scanned row-major. Single-threaded by nature: each vertex reads
// what its neighbours already gave away this iteration.
//
// Bit-identical to the browser (tests/slump_tests.cpp): the arithmetic is the browser's, in doubles
// with float storage, in the same order.
#pragma once

#include "terrain/ground.hpp"

#include <cstdint>
#include <vector>

namespace terrain {

class ReferenceSlump {
public:
    explicit ReferenceSlump(const Ground& g);
    /// Marks a vertex changed by an edit: slumping looks there (and around) next time.
    void mark(uint32_t ix, uint32_t iz);
    /// `iterations` passes (the game runs 4 per physics step); stops early once nothing moves.
    void relax(Ground& g, int iterations, Changes* changes = nullptr);
    /// Blocks still dirty (relaxList.length in the browser): 0 once the ground has settled.
    size_t dirty_blocks() const { return list_.size(); }

private:
    void take_scan();
    void mark_dirty(uint32_t ix, uint32_t iz, Changes* changes);
    uint32_t n_, bs_;
    std::vector<int32_t> rect_, scan_;  // per block: x0, z0, x1, z1 (x0 < 0: clean)
    std::vector<uint32_t> list_, scan_list_;
};

}  // namespace terrain
