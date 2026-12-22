#include "gpu/world_gpu.hpp"

#include "profile.hpp"

#include <algorithm>
#include <cstring>

namespace gpu {

Result<std::unique_ptr<WorldGpu>> WorldGpu::create(Device& d, FrameRing& ring, sim::World& world) {
    ZoneScopedN("WorldGpu create");
    std::unique_ptr<WorldGpu> w(new WorldGpu(world));
    w->dev_ = &d;
    auto& store = world.terrain().store();
    const float* src[3] = {store.rock(), store.soil(), store.loose()};
    const wchar_t* names[3] = {L"ground rock", L"ground soil", L"ground loose"};
    const uint64_t bytes = uint64_t(kV) * kV * 4;
    auto up = d.buffer(bytes * 3, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"ground upload");
    if (!up) return std::unexpected(up.error());
    void* p = nullptr;
    if (auto r = check(up->res->Map(0, nullptr, &p), "Map ground upload"); !r) return std::unexpected(r.error());
    for (int k = 0; k < 3; ++k) std::memcpy(static_cast<uint8_t*>(p) + bytes * uint64_t(k), src[k], bytes);
    up->res->Unmap(0, nullptr);
    auto cl_r = ring.begin(d);
    if (!cl_r) return std::unexpected(cl_r.error());
    for (int k = 0; k < 3; ++k) {
        auto b = d.buffer(bytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, names[k]);
        if (!b) return std::unexpected(b.error());
        w->layer_[size_t(k)] = std::move(*b);
        w->layer_[size_t(k)].state = D3D12_RESOURCE_STATE_COPY_DEST;
        (*cl_r)->CopyBufferRegion(w->layer_[size_t(k)].get(), 0, up->get(), bytes * uint64_t(k), bytes);
    }
    if (auto r = ring.end(d); !r) return std::unexpected(r.error());
    if (auto r = d.wait_idle(); !r) return std::unexpected(r.error());
    auto water = GpuWater::create(d, ring, w->ground(), world.take_start_water());
    if (!water) return std::unexpected(water.error());
    w->water_.emplace(std::move(*water));
    return w;
}

Result<> WorldGpu::upload_rect(Device& d, ID3D12GraphicsCommandList* cl, uint32_t slot, const std::array<int, 4>& r) {
    ZoneScopedN("Ground upload");
    const int x0 = std::clamp(r[0], 0, int(kV) - 1), x1 = std::clamp(r[2], 0, int(kV) - 1);
    const int z0 = std::clamp(r[1], 0, int(kV) - 1), z1 = std::clamp(r[3], 0, int(kV) - 1);
    if (x0 > x1 || z0 > z1) return {};
    const uint64_t w = uint64_t(x1 - x0 + 1), rows = uint64_t(z1 - z0 + 1), layer = w * rows * 4;
    // This slot's staging buffer (FrameRing::begin waited for its previous frame: free to reuse or replace).
    if (up_size_[slot] < layer * 3) {
        if (up_map_[slot]) up_[slot].res->Unmap(0, nullptr);
        up_map_[slot] = nullptr;
        const uint64_t size = std::max<uint64_t>(layer * 3, 1u << 20);
        auto b = d.buffer(size, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"ground rect upload");
        if (!b) return std::unexpected(b.error());
        up_[slot] = std::move(*b);
        D3D12_RANGE none{0, 0};
        if (auto c = check(up_[slot].res->Map(0, &none, &up_map_[slot]), "Map ground rect upload"); !c) return c;
        up_size_[slot] = size;
    }
    auto& store = world_.terrain().store();
    const float* src[3] = {store.rock(), store.soil(), store.loose()};
    auto* dst = static_cast<uint8_t*>(up_map_[slot]);
    for (int k = 0; k < 3; ++k) {
        for (uint64_t z = 0; z < rows; ++z)
            std::memcpy(dst + layer * uint64_t(k) + z * w * 4, src[k] + (uint64_t(z0) + z) * kV + uint64_t(x0), w * 4);
        Resource& L = layer_[size_t(k)];
        L.transition(cl, D3D12_RESOURCE_STATE_COPY_DEST);
        if (w == kV)  // whole rows: one copy
            cl->CopyBufferRegion(L.get(), uint64_t(z0) * kV * 4, up_[slot].get(), layer * uint64_t(k), layer);
        else
            for (uint64_t z = 0; z < rows; ++z)
                cl->CopyBufferRegion(L.get(), ((uint64_t(z0) + z) * kV + uint64_t(x0)) * 4, up_[slot].get(),
                                     layer * uint64_t(k) + z * w * 4, w * 4);
    }
    ++stats_.uploads;
    stats_.uploaded_bytes += layer * 3;
    return {};
}

Result<> WorldGpu::record(ID3D12GraphicsCommandList* cl, uint32_t slot, double dt, const std::optional<std::array<int, 4>>& surface) {
    ZoneScopedN("WorldGpu record");
    // The depths this slot's previous frame copied, into the world (the ground's "under water").
    if (water_->collect(slot, band_) && band_.rows) {
        world_.set_depth(band_.b0, band_.rows, &band_.data[0].x, 4);
        ++stats_.bands;
    }
    if (surface) {
        if (auto r = upload_rect(*dev_, cl, slot, *surface); !r) return r;
        water_->surface_changed((*surface)[0], (*surface)[1], (*surface)[2], (*surface)[3]);
    }
    // WaterSim.updateGpu: 30 Hz ticks, at most two a frame.
    acc_ = std::min(acc_ + std::min(dt, 0.1), TICK * MAX_TICKS);
    while (acc_ >= TICK) {
        water_->record_tick(cl, slot);
        acc_ -= TICK;
        ++stats_.ticks;
    }
    return {};
}

uint64_t WorldGpu::bytes() const {
    uint64_t b = uint64_t(kV) * kV * 4 * 3 + (water_ ? water_->bytes() : 0);
    for (auto s : up_size_) b += s;
    return b;
}

}  // namespace gpu
