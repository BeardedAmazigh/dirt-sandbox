// Ground slumping on the GPU (shaders/slump.hlsl): the flux scheme of terrain::FluxSlump, run by
// the GPU over the blocks it finds active itself (indirect dispatch), so recording N iterations
// costs the CPU nothing per active block and needs no readback.
//
// Phase 3 holds its own copy of the slumping's ground arrays on the GPU. In the game the terrain will
// live on the GPU once (Phase 4), and these buffers will be that copy.
#pragma once

#include "gpu/d3d12.hpp"
#include "gpu/pipelines.hpp"
#include "terrain/ground.hpp"

#include <array>
#include <span>

namespace gpu {

class GpuSlump {
public:
    struct Desc {
        uint32_t n = 2048;          // cells per side
        uint32_t capacity = 256;    // most blocks worked per iteration (more wait their turn)
        float loose_rate = 0.15f;   // as terrain::FluxParams
        float compact_rate = 0.2f;
    };
    static Result<GpuSlump> create(Device& d, const Desc& desc);

    /// Copies the ground to the GPU and marks the changed blocks (one flag per 32-cell block). Waits.
    Result<> upload(Device& d, FrameRing& ring, const terrain::Ground& g, std::span<const uint8_t> changed_blocks);
    /// Records `iterations` iterations.
    void record(ID3D12GraphicsCommandList* cl, uint32_t iterations);
    /// Copies the ground back, and returns how many blocks changed in the last iteration (0 =
    /// settled). Waits: for tests and benchmarks only.
    Result<uint32_t> download(Device& d, FrameRing& ring, terrain::Ground& g);
    /// The ground's per-vertex heights on the GPU (rock, soil, loose), for other GPU passes (water beds)
    /// to read in place. Their state is tracked in the Resources; leave them as you found them.
    struct Ground { Resource* rock; Resource* soil; Resource* loose; uint32_t verts; };
    Ground ground() { return {&rock_, &soil_, &loose_, v_}; }
    /// Video memory held (bytes).
    uint64_t bytes() const { return bytes_; }

private:
    GpuSlump() = default;
    Desc desc_{};
    uint32_t v_ = 0, bs_ = 0, cur_ = 0;
    bool any_water_ = false;
    Com<ID3D12RootSignature> root_;
    Pipeline build_list_, write_args_, sends_, gather_, commit_;
    Com<ID3D12CommandSignature> dispatch_;
    Resource rock_, submerged_, soil_, loose_, disturbed_, fresh_, block_slot_, list_, scale_, args_, delta_;
    std::array<Resource, 2> changed_;
    uint64_t bytes_ = 0;
};

}  // namespace gpu
