// The GPU half of the game loop (Phase 4.4): what sim::World leaves to the GPU.
//
//   - The ground's heights (rock, soil, loose per vertex) mirrored on the GPU, for the water's beds to
//     read in place: uploaded whole once, then each frame only the rectangle whose surface changed
//     (World::frame hands it out; the browser hands the same rectangle to its water's onSurfaceChanged).
//   - The free water (gpu::GpuWater), started from the browser's starting water and ticked at 30 Hz from
//     the frame's dt as the browser ticks it (at most two ticks a frame); its band of read-back depths
//     goes into the world, where the ground reads "under water" from it.
//
// Every frame: FrameRing::begin, then record() with that list and slot, then FrameRing::end. Nothing
// here waits for the GPU after create().
#pragma once

#include "gpu/d3d12.hpp"
#include "gpu/water_gpu.hpp"
#include "sim/world.hpp"

#include <array>
#include <memory>
#include <optional>

namespace gpu {

class WorldGpu {
public:
    static constexpr double TICK = 1.0 / 30;  // the water's DT
    static constexpr int MAX_TICKS = 2;

    /// Mirrors the ground and starts the water from the world's starting water. Uploads, then waits.
    static Result<std::unique_ptr<WorldGpu>> create(Device& d, FrameRing& ring, sim::World& world);

    /// One frame on `cl` (the list FrameRing::begin just opened for `slot`): the band read back by this
    /// slot's previous frame goes into the world; the changed ground goes up; the water ticks due run.
    Result<> record(ID3D12GraphicsCommandList* cl, uint32_t slot, double dt, const std::optional<std::array<int, 4>>& surface);

    GpuWater& water() { return *water_; }
    GpuWater::Ground ground() { return {&layer_[0], &layer_[1], &layer_[2], kV}; }

    struct Stats {
        uint64_t ticks = 0, bands = 0, uploads = 0, uploaded_bytes = 0;
    };
    const Stats& stats() const { return stats_; }
    uint64_t bytes() const;

private:
    static constexpr uint32_t kV = 2049;
    WorldGpu(sim::World& w) : world_(w) {}
    Result<> upload_rect(Device& d, ID3D12GraphicsCommandList* cl, uint32_t slot, const std::array<int, 4>& r);

    sim::World& world_;
    Device* dev_ = nullptr;
    std::array<Resource, 3> layer_;  // rock, soil, loose
    std::array<Resource, FrameRing::kFrames> up_;
    std::array<void*, FrameRing::kFrames> up_map_{};
    std::array<uint64_t, FrameRing::kFrames> up_size_{};
    std::optional<GpuWater> water_;
    GpuWater::Band band_;
    double acc_ = 0;
    Stats stats_;
};

}  // namespace gpu
