// Free water on the GPU (shaders/water.hlsl): the browser's WaterGpu, pass for pass. Everything lives
// on the GPU: the beds are computed there from the ground's own buffers (no CPU bed grid), the
// starting water is spread there from the CPU water's 0.5 m hand-over, and nothing is read back per
// tick except the browser's band of the coarse summary (96 rows every other tick, collected a frame
// later without waiting) for the game's own questions (is this wheel in water?).
#pragma once

#include "gpu/d3d12.hpp"
#include "gpu/pipelines.hpp"
#include "gpu/slump_gpu.hpp"
#include "water/water_common.hpp"

#include <array>
#include <vector>

namespace gpu {

class GpuWater {
public:
    using Ground = GpuSlump::Ground;
    static constexpr uint32_t kBand = 96;  // coarse rows read back per band

    /// How the state (wet, depth) and the flows are held.
    enum class Layout {
        tiles,      // in place, and only the tiles that can change are worked (Phase 5.4; the same results)
        in_place,   // one buffer each, every cell every step: a cell reads its own previous value from the
                    // buffer it writes (Phase 5.3; the same results bit for bit, 96 MB less)
        ping_pong,  // two of each, every cell every step, as the browser's WebGL textures (Phase 3.2)
    };
    static constexpr uint32_t kTileCells = 16, kTilesSide = water::kFine / kTileCells, kTiles = kTilesSide * kTilesSide;
    /// Builds the beds from `ground` and the water from `init`. Uploads once, then waits.
    static Result<GpuWater> create(Device& d, FrameRing& ring, Ground ground, const water::Coarse& init,
                                   Layout layout = Layout::tiles);

    /// The ground changed in the vertex rectangle: its beds are rebuilt at the next tick.
    void surface_changed(int x0, int z0, int x1, int z1);
    /// Records the pending bed rebuild now (record_tick does it anyway; for timing it on its own).
    void record_bed_now(ID3D12GraphicsCommandList* cl);
    /// A machine part dragging the water at world (x, z) (as WaterGpu.push): acts in the next tick.
    void push(double x, double z, float vx, float vz, float strength);
    /// One 30 Hz tick: beds if changed, two steps, the summary, and every other tick a band of it copied
    /// for reading back. `slot` is the FrameRing slot the list belongs to.
    void record_tick(ID3D12GraphicsCommandList* cl, uint32_t slot);
    /// The wet map for the terrain (the browser refreshes it a few times a second).
    void record_wet(ID3D12GraphicsCommandList* cl);

    /// Summary rows of a band: coarse rows [b0, b0 + rows), CS float4 each.
    struct Band {
        uint32_t b0 = 0, rows = 0;
        std::vector<water::F4> data;
    };
    /// The band copied in `slot`'s previous frame, if any (call after FrameRing::begin waited for it).
    bool collect(uint32_t slot, Band& out);

    /// Whole-grid copies, waiting for the GPU: for tests only.
    struct Snapshot {
        std::vector<float> wet, depth;           // fine
        std::vector<water::F4> flux;        // fine
        std::vector<water::F4> summary;     // coarse
        std::vector<uint8_t> wet_map;            // coarse
    };
    Result<> download(Device& d, FrameRing& ring, Snapshot& s);

    Resource& state() { return state_[cur_]; }  // float2 per fine cell: wet, depth
    Resource& flux() { return flux_[cur_]; }    // float4 per fine cell
    Resource& bed() { return bed_; }            // float per fine cell
    uint64_t bytes() const { return bytes_; }
    Layout layout() const { return layout_; }
    /// Tiles worked by the newest tick read back (`collect` reads it with the band), -1 before any.
    /// Every tile in the other layouts.
    int64_t active_tiles() const { return active_tiles_; }

private:
    GpuWater() = default;
    void record_bed(ID3D12GraphicsCommandList* cl, uint32_t a0, uint32_t b0, uint32_t a1, uint32_t b1);
    void bind(ID3D12GraphicsCommandList* cl);

    Ground ground_{};
    Com<ID3D12RootSignature> root_;
    Pipeline init_, bed_pass_, flux_pass_, depth_pass_, summary_pass_, wet_pass_;
    Pipeline build_, args_, flux_tiles_, depth_tiles_, summary_tiles_;
    Com<ID3D12CommandSignature> dispatch_;
    std::array<Resource, 2> flags_;  // tiles flagged in the previous tick / this one (alternating)
    Resource list_;                  // dispatch groups, count, tiles
    std::array<Resource, FrameRing::kFrames> tiles_rb_;
    std::array<bool, FrameRing::kFrames> tiles_copied_{}, tiles_full_{};  // count copied / every tile worked
    uint32_t parity_ = 0;
    bool full_ = true;               // the first tick works every cell (and writes every summary)
    int64_t active_tiles_ = -1;
    std::array<Resource, 2> state_, flux_;
    Resource bed_, statics_, summary_, wet_map_;
    std::array<Resource, FrameRing::kFrames> push_buf_, band_buf_;
    std::array<void*, FrameRing::kFrames> push_map_{};
    std::array<int32_t, FrameRing::kFrames> band_b0_{};  // -1: nothing copied in that slot
    std::vector<water::Push> pushes_;
    std::array<int32_t, 4> bed_dirty_{0, 0, -1, -1};
    Layout layout_ = Layout::in_place;
    uint32_t cur_ = 0, band_ = 0;  // cur_: the buffer holding the newest state and flows (always 0 in place)
    bool read_skip_ = false;
    uint64_t bytes_ = 0;
};

}  // namespace gpu
