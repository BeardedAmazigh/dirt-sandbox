#include "gpu/slump_gpu.hpp"

#include "profile.hpp"

#include <cstring>
#include <vector>

namespace gpu {
namespace {
constexpr uint32_t kSide = 33;

struct Constants {
    uint32_t n, v, bs, capacity;
    float loose_rate, compact_rate;
    uint32_t any_water, pad;
};

void uav_barrier(ID3D12GraphicsCommandList* cl) {
    D3D12_RESOURCE_BARRIER b{};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;  // all UAV writes before, visible to all after
    cl->ResourceBarrier(1, &b);
}

// Uploads bytes into a default-heap buffer through a staging buffer (kept alive in `keep`).
Result<> copy_in(Device& d, ID3D12GraphicsCommandList* cl, Resource& dst, const void* data, size_t bytes,
                 std::vector<Resource>& keep) {
    auto up = d.buffer(bytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
    if (!up) return std::unexpected(up.error());
    void* p = nullptr;
    if (auto r = check(up->res->Map(0, nullptr, &p), "Map staging"); !r) return r;
    std::memcpy(p, data, bytes);
    up->res->Unmap(0, nullptr);
    const auto was = dst.state;
    dst.transition(cl, D3D12_RESOURCE_STATE_COPY_DEST);
    cl->CopyBufferRegion(dst.get(), 0, up->get(), 0, bytes);
    dst.transition(cl, was == D3D12_RESOURCE_STATE_COMMON ? D3D12_RESOURCE_STATE_UNORDERED_ACCESS : was);
    keep.push_back(std::move(*up));
    return {};
}
}  // namespace

Result<GpuSlump> GpuSlump::create(Device& d, const Desc& desc) {
    GpuSlump s;
    s.desc_ = desc;
    s.v_ = desc.n + 1;
    s.bs_ = desc.n / terrain::kBlock;
    auto root = [&]() -> Result<Com<ID3D12RootSignature>> {
        Com<ID3D12RootSignature> r;
        auto b = shaders::slump_build_list_cs();
        if (auto c = check(d.raw()->CreateRootSignature(0, b.data, b.size, IID_PPV_ARGS(&r)), "slump root signature"); !c)
            return std::unexpected(c.error());
        return r;
    }();
    if (!root) return std::unexpected(root.error());
    s.root_ = *root;
    struct P { Pipeline* p; Bytecode b; const wchar_t* name; };
    for (auto [p, b, name] : {P{&s.build_list_, shaders::slump_build_list_cs(), L"slump build_list"},
                              P{&s.write_args_, shaders::slump_write_args_cs(), L"slump write_args"},
                              P{&s.sends_, shaders::slump_sends_cs(), L"slump sends"},
                              P{&s.gather_, shaders::slump_gather_cs(), L"slump gather"},
                              P{&s.commit_, shaders::slump_commit_cs(), L"slump commit"}}) {
        auto r = compute_pipeline(d.raw(), s.root_.Get(), b, name);
        if (!r) return std::unexpected(r.error());
        *p = std::move(*r);
    }
    D3D12_INDIRECT_ARGUMENT_DESC arg{};
    arg.Type = D3D12_INDIRECT_ARGUMENT_TYPE_DISPATCH;
    D3D12_COMMAND_SIGNATURE_DESC sd{};
    sd.ByteStride = sizeof(D3D12_DISPATCH_ARGUMENTS);
    sd.NumArgumentDescs = 1;
    sd.pArgumentDescs = &arg;
    if (auto c = check(d.raw()->CreateCommandSignature(&sd, nullptr, IID_PPV_ARGS(&s.dispatch_)), "CreateCommandSignature"); !c)
        return std::unexpected(c.error());

    const uint64_t verts = uint64_t(s.v_) * s.v_, blocks = uint64_t(s.bs_) * s.bs_;
    const auto uav = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;
    const auto ua = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    struct B { Resource* r; uint64_t bytes; D3D12_RESOURCE_STATES state; const wchar_t* name; };
    const B bufs[] = {
        {&s.rock_, verts * 4, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, L"slump rock"},
        {&s.submerged_, (verts + 3) / 4 * 4, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, L"slump submerged"},
        {&s.soil_, verts * 4, ua, L"slump soil"},
        {&s.loose_, verts * 4, ua, L"slump loose"},
        {&s.disturbed_, verts * 4, ua, L"slump disturbed"},
        {&s.fresh_, verts * 4, ua, L"slump fresh"},
        {&s.changed_[0], blocks * 4, ua, L"slump changed A"},
        {&s.changed_[1], blocks * 4, ua, L"slump changed B"},
        {&s.block_slot_, blocks * 4, ua, L"slump block slot"},
        {&s.list_, (1 + uint64_t(desc.capacity)) * 4, ua, L"slump list"},
        {&s.scale_, uint64_t(desc.capacity) * kSide * kSide * 8, ua, L"slump scale"},
        {&s.args_, 16, ua, L"slump args"},
        {&s.delta_, uint64_t(desc.capacity) * kSide * kSide * 16, ua, L"slump delta"},
    };
    for (const auto& b : bufs) {
        auto r = d.buffer(b.bytes, D3D12_HEAP_TYPE_DEFAULT, b.state, uav, b.name);
        if (!r) return std::unexpected(r.error());
        *b.r = std::move(*r);
        s.bytes_ += b.bytes;
    }
    return s;
}

Result<> GpuSlump::upload(Device& d, FrameRing& ring, const terrain::Ground& g, std::span<const uint8_t> changed_blocks) {
    if (g.n != desc_.n || changed_blocks.size() != size_t(bs_) * bs_)
        return std::unexpected(Error{E_INVALIDARG, "GpuSlump::upload: ground or block flags of the wrong size"});
    auto cl_r = ring.begin(d);
    if (!cl_r) return std::unexpected(cl_r.error());
    auto* cl = *cl_r;
    std::vector<Resource> keep;
    const size_t verts = size_t(v_) * v_, blocks = size_t(bs_) * bs_;
    std::vector<uint32_t> dist(verts), flags(blocks), zero_b(blocks, 0), list(1 + desc_.capacity, 0);
    for (size_t i = 0; i < verts; ++i) dist[i] = g.disturbed[i];
    for (size_t b = 0; b < blocks; ++b) flags[b] = changed_blocks[b] ? 1 : 0;
    std::vector<uint8_t> wet((verts + 3) / 4 * 4, 0);
    any_water_ = !g.submerged.empty();
    if (any_water_) std::memcpy(wet.data(), g.submerged.data(), verts);
    cur_ = 0;
    struct C { Resource* r; const void* p; size_t bytes; };
    for (auto [r, p, bytes] : {C{&rock_, g.rock.data(), verts * 4}, C{&submerged_, wet.data(), wet.size()},
                               C{&soil_, g.soil.data(), verts * 4}, C{&loose_, g.loose.data(), verts * 4},
                               C{&disturbed_, dist.data(), verts * 4}, C{&fresh_, g.fresh.data(), verts * 4},
                               C{&changed_[0], flags.data(), blocks * 4}, C{&changed_[1], zero_b.data(), blocks * 4},
                               C{&list_, list.data(), list.size() * 4}})
        if (auto c = copy_in(d, cl, *r, p, bytes, keep); !c) return c;
    if (auto r = ring.end(d); !r) return r;
    return d.wait_idle();
}

void GpuSlump::record(ID3D12GraphicsCommandList* cl, uint32_t iterations) {
    ZoneScopedN("Slump GPU record");
    Marker m(cl, L"Ground slumping");
    const Constants c{desc_.n, v_, bs_, desc_.capacity, desc_.loose_rate, desc_.compact_rate, any_water_ ? 1u : 0u, 0};
    cl->SetComputeRootSignature(root_.Get());
    cl->SetComputeRoot32BitConstants(0, 8, &c, 0);
    cl->SetComputeRootShaderResourceView(1, rock_.res->GetGPUVirtualAddress());
    cl->SetComputeRootShaderResourceView(2, submerged_.res->GetGPUVirtualAddress());
    const Resource* fixed[] = {&soil_, &loose_, &disturbed_, &fresh_};
    for (uint32_t k = 0; k < 4; ++k) cl->SetComputeRootUnorderedAccessView(3 + k, fixed[k]->res->GetGPUVirtualAddress());
    cl->SetComputeRootUnorderedAccessView(9, block_slot_.res->GetGPUVirtualAddress());
    cl->SetComputeRootUnorderedAccessView(10, list_.res->GetGPUVirtualAddress());
    cl->SetComputeRootUnorderedAccessView(11, scale_.res->GetGPUVirtualAddress());
    cl->SetComputeRootUnorderedAccessView(12, args_.res->GetGPUVirtualAddress());
    cl->SetComputeRootUnorderedAccessView(13, delta_.res->GetGPUVirtualAddress());
    const uint32_t blocks = bs_ * bs_;
    for (uint32_t it = 0; it < iterations; ++it) {
        cl->SetComputeRootUnorderedAccessView(7, changed_[cur_].res->GetGPUVirtualAddress());
        cl->SetComputeRootUnorderedAccessView(8, changed_[cur_ ^ 1].res->GetGPUVirtualAddress());
        cl->SetPipelineState(build_list_.pso.Get());
        cl->Dispatch((blocks + 63) / 64, 1, 1);
        uav_barrier(cl);
        cl->SetPipelineState(write_args_.pso.Get());
        cl->Dispatch(1, 1, 1);
        uav_barrier(cl);
        args_.transition(cl, D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT);
        for (const Pipeline* p : {&sends_, &gather_, &commit_}) {
            cl->SetPipelineState(p->pso.Get());
            cl->ExecuteIndirect(dispatch_.Get(), 1, args_.get(), 0, nullptr, 0);
            uav_barrier(cl);
        }
        args_.transition(cl, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        cur_ ^= 1;
    }
}

Result<uint32_t> GpuSlump::download(Device& d, FrameRing& ring, terrain::Ground& g) {
    const size_t verts = size_t(v_) * v_, blocks = size_t(bs_) * bs_;
    const size_t off_loose = verts * 4, off_dist = verts * 8, off_fresh = verts * 12, off_changed = verts * 16;
    auto rb = d.buffer(off_changed + blocks * 4, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
    if (!rb) return std::unexpected(rb.error());
    auto cl_r = ring.begin(d);
    if (!cl_r) return std::unexpected(cl_r.error());
    auto* cl = *cl_r;
    struct C { Resource* r; size_t off, bytes; };
    for (auto [r, off, bytes] : {C{&soil_, 0, verts * 4}, C{&loose_, off_loose, verts * 4}, C{&disturbed_, off_dist, verts * 4},
                                 C{&fresh_, off_fresh, verts * 4}, C{&changed_[cur_], off_changed, blocks * 4}}) {
        r->transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
        cl->CopyBufferRegion(rb->get(), off, r->get(), 0, bytes);
        r->transition(cl, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    }
    if (auto r = ring.end(d); !r) return std::unexpected(r.error());
    if (auto r = d.wait_idle(); !r) return std::unexpected(r.error());
    void* p = nullptr;
    if (auto r = check(rb->res->Map(0, nullptr, &p), "Map slump readback"); !r) return std::unexpected(r.error());
    const auto* bytes = static_cast<const uint8_t*>(p);
    std::memcpy(g.soil.data(), bytes, verts * 4);
    std::memcpy(g.loose.data(), bytes + off_loose, verts * 4);
    const auto* dist = reinterpret_cast<const uint32_t*>(bytes + off_dist);
    for (size_t i = 0; i < verts; ++i) g.disturbed[i] = uint8_t(dist[i]);
    std::memcpy(g.fresh.data(), bytes + off_fresh, verts * 4);
    const auto* ch = reinterpret_cast<const uint32_t*>(bytes + off_changed);
    uint32_t changed = 0;
    for (size_t b = 0; b < blocks; ++b) changed += ch[b] != 0;
    rb->res->Unmap(0, nullptr);
    return changed;
}

}  // namespace gpu
