// Stones in the native ground (src/stones.ts), ported step for step. Every machine that cuts native soil
// reports the volume it cut here and turns up a few small stones in proportion: more in the thin soil over the
// rock, few in deep soil. The count, the sizes and the random draws are the browser's; the stones themselves
// come out as loose boulders through `spawn_boulder` (Boulders.spawn), which the native world does not have
// yet: until it does, no stone is made (as in the reference, whose boulders are left out the same way).
#pragma once

#include "sim/granular.hpp"
#include "sim/world.hpp"
#include "terrain/js_math.hpp"

#include <cmath>
#include <functional>

namespace machines {

class Stones {
public:
    using Terrain = sim::World::Terrain;
    static constexpr double RATE_DEEP = 0.12, RATE_ROCKY = 0.45, ROCKY_DEPTH = 2.2, SIZE_MIN = 0.1, SIZE_RANGE = 0.24;
    /// Stones turned up so far.
    int count = 0;
    /// Boulders.spawn: a loose boulder of radius `size` at (x, y, z) moving with (vx, vy, vz); false: none made.
    std::function<bool(double x, double y, double z, double size, double vx, double vy, double vz)> spawn_boulder;

    explicit Stones(const Terrain& t) : terrain_(t) {}

    /// Native soil `vol` (m³) cut around (x, z): how many whole stones it turns up now.
    int due(double x, double z, double vol) {
        if (vol <= 0) return 0;
        const Terrain& T = terrain_;
        if (!Terrain::in_bounds(x, z, 1)) return 0;
        const double soil = T.topsoil(T.index(int(js::round(Terrain::to_grid(x))), int(js::round(Terrain::to_grid(z)))));
        const double rocky = std::fmin(1, std::fmax(0, 1 - soil / ROCKY_DEPTH));
        debt_ += vol * (RATE_DEEP + (RATE_ROCKY - RATE_DEEP) * rocky);
        const double n = std::floor(debt_);
        debt_ -= n;
        return int(n);
    }
    /// A stone's radius (m).
    double size() {
        const double a = r_();
        return SIZE_MIN + a * r_() * SIZE_RANGE;
    }
    /// A random number 0..1 (for callers placing stones).
    double rand() { return r_(); }
    /// A stone of radius `size` at (x, y, z) moving with (vx, vy, vz).
    bool spawn(double x, double y, double z, double size, double vx = 0, double vy = 0, double vz = 0) {
        if (!Terrain::in_bounds(x, z, 4)) return false;
        if (!spawn_boulder || !spawn_boulder(x, y, z, size, vx, vy, vz)) return false;
        ++count;
        return true;
    }

private:
    const Terrain& terrain_;
    double debt_ = 0;
    sim::grain::Rng r_{9157};
};

}  // namespace machines
