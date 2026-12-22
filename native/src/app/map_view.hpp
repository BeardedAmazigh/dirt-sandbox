// The map view (docs/NATIVE_MISSION.md, M2): a minimap at the bottom right, centred on the machine you drive, and
// the whole map on P. North is up on both. The picture (map_image.hpp) is kept on the CPU, its changed blocks
// drawn again twice a second with the water read back from the simulation, and uploaded to a texture that
// Dear ImGui draws; markers (machines, later the mission's and the other players') go on top.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "app/map_image.hpp"
#include "gpu/d3d12.hpp"
#include "sim/world.hpp"

namespace app {

class MapView {
public:
    struct Marker {
        double x = 0, z = 0;         // world position (m)
        double fx = 0, fz = 0;       // heading (0, 0: none)
        uint32_t colour = 0xffffffff;  // ImU32
        std::string label;           // drawn on the full map
        bool self = false;           // the machine you drive: an arrow, drawn last
    };

    gpu::Result<> create(gpu::Device& d, gpu::DescriptorHeap& srv);
    /// The picture brought up to date (at most twice a second, or now with `force`).
    void update(double dt, const sim::World::Terrain& t, const std::vector<float>& depth, bool force = false);
    /// Uploads the picture on `cl` if it changed (frame `slot`'s upload buffer).
    void record(ID3D12GraphicsCommandList* cl, uint32_t slot);
    /// The minimap (bottom right) and, when open, the full map.
    void draw(const std::vector<Marker>& markers);

    bool full = false;     // the whole map is open (P)
    std::vector<std::pair<double, double>> path;  // a dotted line (the mission's suggested route), world x, z
    bool minimap = true;   // the corner map is shown
    double view_m = 160;   // the minimap's width in metres
    int blocks_drawn() const { return blocks_; }
    uint64_t uploads() const { return uploads_; }

private:
    mapview::Image img_;
    std::unique_ptr<terrain::colour::NoiseCache> cache_;
    gpu::Resource tex_;
    std::array<gpu::Resource, gpu::FrameRing::kFrames> up_;
    std::array<void*, gpu::FrameRing::kFrames> up_ptr_{};
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT fp_{};
    unsigned long long tex_id_ = 0;  // ImTextureID
    double clock_ = 1e9;
    bool dirty_ = false;
    int blocks_ = 0;
    uint64_t uploads_ = 0;
};

}  // namespace app
