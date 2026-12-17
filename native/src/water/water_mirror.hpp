// The browser's GPU water (src/gpu/waterGpu.ts: virtual pipes on a 0.25 m grid, fragment shaders)
// re-done on the CPU in single precision, pass for pass and cell for cell. Not for the game: it is the
// test oracle that the native GPU version (shaders/water.hlsl) is checked against, and that is itself
// checked against the browser (tests/water_tests.cpp).
#pragma once

#include "terrain/ground.hpp"
#include "water/water_common.hpp"

#include <array>
#include <span>

namespace water {

class WaterMirror {
public:
    /// Beds from the ground (rock + soil + loose at the cell's four corners), water from `init`.
    WaterMirror(const terrain::Ground& g, const Coarse& init);
    /// The ground changed in the vertex rectangle: new beds there (as WaterGpu.onSurfaceChanged).
    void surface_changed(const terrain::Ground& g, int x0, int z0, int x1, int z1);
    /// One 30 Hz tick (two steps; the pushes act in the first), then the summary.
    void tick(std::span<const Push> pushes);
    /// The wet map for the terrain: the wettest of each coarse cell's four, as bytes.
    void update_wet();

    size_t fi(uint32_t a, uint32_t b) const { return size_t(b) * kFine + a; }
    float depth(size_t i) const { return depth_[cur_][i]; }
    float wet(size_t i) const { return wet_[cur_][i]; }
    const F4& flux(size_t i) const { return flux_[cur_][i]; }
    float bed(size_t i) const { return bed_[i]; }
    /// Coarse summary: mean depth, depth-weighted flow x and z, the biggest fall.
    const F4& summary(size_t coarse) const { return summary_[coarse]; }
    uint8_t wet_map(size_t coarse) const { return wet_map_[coarse]; }

private:
    void refresh_bed(const terrain::Ground& g, int a0, int b0, int a1, int b1);
    float lvl(int x, int z, int s) const { return bed_[size_t(z) * kFine + x] + depth_[s][size_t(z) * kFine + x]; }
    void flux_pass(int a, int b, std::span<const Push> pushes);
    void depth_pass(int a, int b);
    void summary_pass();
    float fall(int x, int z) const;
    void vel(int x, int z, float& vx, float& vz) const;

    std::vector<float> bed_, river_, out_level_, rough_;
    std::array<std::vector<float>, 2> wet_, depth_;
    std::array<std::vector<F4>, 2> flux_;
    std::vector<F4> summary_;
    std::vector<uint8_t> wet_map_;
    int cur_ = 0;
};

}  // namespace water
