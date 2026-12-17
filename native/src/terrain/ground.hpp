// The ground the slumping works on: the browser's layered heightfield (src/terrain.ts), with the
// same per-vertex arrays, row-major, (n+1)^2 vertices of 0.25 m. Only what slumping reads or writes
// is here; the rest of the terrain comes with the terrain migration (Phase 4).
#pragma once

#include <cstdint>
#include <vector>

namespace terrain {

inline constexpr double kCell = 0.25;  // metres per cell (src/sim/grid.ts)
inline constexpr uint32_t kBlock = 32; // relaxation blocks, in cells (RB in src/terrain.ts)

struct Ground {
    uint32_t n = 0;  // cells per side (2048 in the game)
    uint32_t v = 0;  // vertices per side, n + 1
    std::vector<float> rock, soil, loose;  // layer thicknesses (rock: height of its top)
    std::vector<uint8_t> disturbed;        // 0 pristine ... 255 fully disturbed
    std::vector<float> fresh;              // freshly cut native soil
    /// Under water (set by the water simulation): loose soil there slumps as mud. Empty: all dry.
    std::vector<uint8_t> submerged;

    explicit Ground(uint32_t cells = 2048)
        : n(cells), v(cells + 1), rock(size_t(v) * v), soil(size_t(v) * v), loose(size_t(v) * v),
          disturbed(size_t(v) * v), fresh(size_t(v) * v) {}
    size_t index(uint32_t ix, uint32_t iz) const { return size_t(iz) * v + ix; }
    /// Surface height, summed in the browser's order (Terrain.height).
    double height(size_t i) const { return double(rock[i]) + double(soil[i]) + double(loose[i]); }
    uint32_t blocks() const { return n / kBlock; }  // per side
};

// The browser's angles, as the exact doubles JavaScript's Math.tan gives (hex), so no platform's own
// tan can differ in the last bit: tan 38, 34, 72, 14, 11 degrees.
inline constexpr double kTanLoose = 0x1.9004ab6d5cc91p-1;
inline constexpr double kTanLooseStop = 0x1.59592e296c626p-1;
inline constexpr double kTanCompact = 0x1.89f188bdcd7adp+1;
inline constexpr double kTanMud = 0x1.fe9fae1181f54p-3;
inline constexpr double kTanMudStop = 0x1.8e174375dceb6p-3;
inline constexpr double kThreshold = 0.002;  // metres: smaller excesses are left alone

// The 8 neighbours, in the browser's order: 4 sides, then 4 diagonals.
inline constexpr int kNX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
inline constexpr int kNZ[8] = {0, 0, 1, -1, 1, -1, 1, -1};
inline constexpr double kND[8] = {1, 1, 1, 1, 0x1.6a09e667f3bcdp+0, 0x1.6a09e667f3bcdp+0, 0x1.6a09e667f3bcdp+0,
                                  0x1.6a09e667f3bcdp+0};  // sqrt(2), as Math.SQRT2

/// Which relaxation blocks changed (for the mesh, collider and GPU copies to refresh), one flag per
/// block; and a version per block, bumped by every change (Terrain.blockVer).
struct Changes {
    std::vector<uint8_t> block;
    std::vector<uint32_t> version;
    explicit Changes(uint32_t blocks_per_side = 64)
        : block(size_t(blocks_per_side) * blocks_per_side), version(size_t(blocks_per_side) * blocks_per_side) {}
};

}  // namespace terrain
