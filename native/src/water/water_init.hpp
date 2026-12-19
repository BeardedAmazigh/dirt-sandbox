// The water as the game starts it: a port of the browser's WaterSim constructor (src/water.ts), on the
// 0.5 m coarse grid. The river's channel starts full at its design level with its current running
// (inflow cells held at the level on the west edge, outflow cells spilling on the east edge, a
// roughness per cell chosen so the river keeps its design speed); shore hollows below the river
// fill with it; the lake starts full and still, with springs in its middle holding its level.
//
// Bit-exact with the browser: doubles in JavaScript's order, Float32Array rounding where it stores
// (see tests/water_init_tests.cpp). The CPU-only bookkeeping (awake tiles, the under-river mask for
// drawing) is not here: the GPU water has no use for it.
#pragma once

#include "water/water_common.hpp"

#include <cstddef>
#include <functional>

namespace water {

/// The starting water over the terrain whose vertex heights (row-major, 2049 x 2049) `height` gives.
Coarse initial_water(const std::function<double(size_t)>& height);

}  // namespace water
