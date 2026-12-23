// Stones in the native ground (src/stones.ts), ported step for step. Every machine that cuts native soil
// reports the volume it cut here and turns up a few small stones in proportion: more in the thin soil over the
// rock, few in deep soil. The count, the sizes and the random draws are the browser's; the stones themselves
// come out as loose boulders through `spawn_boulder` (scenery::Boulders::spawn); where it is not set, no stone is
// made (as in the machine references, whose boulders are left out the same way). from_bucket is fromBucket, for
// GranularSim.on_native_cut.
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
    /// Share of the browser's stones turned up: 1 in the parity tests; the native game digs up 40% fewer (Driven).
    double rate = 1;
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
        debt_ += vol * (RATE_DEEP + (RATE_ROCKY - RATE_DEEP) * rocky) * rate;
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

    /// fromBucket: native soil `vol` cut by a bucket around (x, y, z) (the middle of the cut): its stones come up
    /// where the earth went, into the bucket or the spoil it shoves (GranularSim.on_native_cut).
    void from_bucket(double x, double y, double z, double vol, double spread) {
        const int n = due(x, z, vol);
        for (int k = 0; k < n; ++k) {
            const double s = size();
            const double px = x + (r_() * 2 - 1) * spread, pz = z + (r_() * 2 - 1) * spread;
            const double py = three::jmax(y, terrain_.height_at(px, pz)) + s * 0.8;
            const double vy = 0.4 + r_() * 0.4;
            spawn(px, py, pz, s, 0, vy, 0);
        }
    }

private:
    const Terrain& terrain_;
    double debt_ = 0;
    sim::grain::Rng r_{9157};
};

}  // namespace machines
