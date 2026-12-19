// A scripted stand-in for the machines (Phase 4.4 diagnostics; not gameplay, which comes with the
// machines in Phase 6): on the river bank of the world reference (tests/reference/make_world_reference.ts
// found it on the map), the world reference's scene, driven procedurally. It drives the ground through the same calls the machines make: Terrain.take,
// Terrain.deposit, GranularSim.spill.
//
//   steps 0-239    a 3 x 3-vertex trench head takes 3 cm a step, advancing 10 m towards the water; the
//                  earth it takes is heaped 2.5 m to the side (it slumps, as mud where it is under water)
//   steps 30-269   every third step, 5 grains poured onto the heap
//
// The trench floor ends up below the river's surface, so the river runs into it.
#pragma once

#include "sim/world.hpp"

#include <cmath>
#include <cstdint>

namespace sim {

struct RiverbankDemo {
    // The site: (x, z) on the bank, and the direction of the water along z.
    double x = -59.75, z = 95.25, dir = -1;
    static constexpr double LENGTH = 10;
    uint32_t spilled = 0;
    uint32_t seed = 99;
    bool pour = true;  // false: the trench and heap only

    double rnd() {
        seed += 0x6d2b79f5u;
        uint32_t t = seed;
        t = (t ^ (t >> 15)) * (t | 1u);
        t ^= t + (t ^ (t >> 7)) * (t | 61u);
        return double(t ^ (t >> 14)) / 4294967296.0;
    }
    /// Called at the start of world step `s` (World::before_step).
    void operator()(World& w, uint64_t s) {
        using T = World::Terrain;
        auto& t = w.terrain();
        if (s < 240) {
            const double cz = z + dir * (double(s) / 240) * LENGTH;
            const int ix = int(std::lround((x + T::HALF) / T::CELL)), iz = int(std::lround((cz + T::HALF) / T::CELL));
            double vol = 0;
            for (int dz = -1; dz <= 1; ++dz)
                for (int dx = -1; dx <= 1; ++dx) vol += t.take(ix + dx, iz + dz, 0.03);
            if (vol > 0) t.deposit(x + 2.5, cz, vol);
        }
        if (pour && s >= 30 && s < 270 && s % 3 == 0) {
            const double cz = z + dir * (double(s) / 270) * LENGTH;
            for (int k = 0; k < 5; ++k) {
                const double gx = x + 2.5 + (rnd() - 0.5) * 0.8, gz = cz + (rnd() - 0.5) * 0.8;
                const double gy = t.height_at(gx, gz) + 1.2 + k * 0.12;
                if (w.grains().spill(gx, gy, gz, (rnd() - 0.5) * 0.6, -rnd() * 0.5, (rnd() - 0.5) * 0.6)) ++spilled;
            }
        }
    }
    /// The scene finished pouring.
    static constexpr uint64_t STEPS = 270;
    static constexpr uint32_t GRAINS = 400;
};

}  // namespace sim
