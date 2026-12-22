#include "gpu/water_gpu.hpp"

#include "profile.hpp"

#include <algorithm>
#include <cstring>

namespace gpu {
namespace {
using water::kCoarse;
using water::kFine;
constexpr auto kSrv = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
constexpr auto kUav = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;

struct Constants {
    uint32_t n_push, a0, b0, a1, b1, verts, pad0, pad1;
};
// Root parameters: 0 constants, 1..11 SRV t0..t10, 12..19 UAV u0..u7.
enum : uint32_t { kConst = 0, kT0 = 1, kU0 = 12, kSrvs = 11, kUavs = 8 };
constexpr auto kListRead = D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT | D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE |
                           D3D12_RESOURCE_STATE_COPY_SOURCE;

void uav_barrier(ID3D12GraphicsCommandList* cl) {
    D3D12_RESOURCE_BARRIER b{};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
    b.UAV.pResource = nullptr;  // every UAV access before against every one after
    cl->ResourceBarrier(1, &b);
}

D3D12_GPU_VIRTUAL_ADDRESS va(const Resource& r) { return r.res->GetGPUVirtualAddress(); }
}  // namespace

Result<GpuWater> GpuWater::create(Device& d, FrameRing& ring, Ground ground, const water::Coarse& init, Layout layout) {
    GpuWater w;
    w.ground_ = ground;
    w.layout_ = layout;
    const bool pp = layout == Layout::ping_pong;
    w.full_ = true;
    {
        auto b = shaders::water_flux_cs();
        if (auto c = check(d.raw()->CreateRootSignature(0, b.data, b.size, IID_PPV_ARGS(&w.root_)), "water root signature"); !c)
            return std::unexpected(c.error());
    }
    struct P { Pipeline* p; Bytecode b; const wchar_t* name; };
    for (auto [p, b, name] : {P{&w.init_, shaders::water_init_cs(), L"water init"}, P{&w.bed_pass_, shaders::water_bed_cs(), L"water bed"},
                              P{&w.flux_pass_, pp ? shaders::water_flux_cs() : shaders::water_flux_inplace_cs(), L"water flux"},
                              P{&w.depth_pass_, pp ? shaders::water_depth_cs() : shaders::water_depth_inplace_cs(), L"water depth"},
                              P{&w.summary_pass_, shaders::water_summary_cs(), L"water summary"},
                              P{&w.wet_pass_, shaders::water_wet_cs(), L"water wet"},
                              P{&w.build_, shaders::water_build_cs(), L"water tiles build"},
                              P{&w.args_, shaders::water_args_cs(), L"water tiles args"},
                              P{&w.flux_tiles_, shaders::water_flux_tiles_cs(), L"water flux (tiles)"},
                              P{&w.depth_tiles_, shaders::water_depth_tiles_cs(), L"water depth (tiles)"},
                              P{&w.summary_tiles_, shaders::water_summary_tiles_cs(), L"water summary (tiles)"}}) {
        auto r = compute_pipeline(d.raw(), w.root_.Get(), b, name);
        if (!r) return std::unexpected(r.error());
        *p = std::move(*r);
    }
    const uint64_t fine = uint64_t(kFine) * kFine, coarse = uint64_t(kCoarse) * kCoarse;
    const auto uav = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;
    struct B { Resource* r; uint64_t bytes; D3D12_RESOURCE_STATES state; const wchar_t* name; };
    const B bufs[] = {
        {&w.state_[0], fine * 8, kUav, L"water state A"}, {&w.state_[1], fine * 8, kUav, L"water state B"},
        {&w.flux_[0], fine * 16, kUav, L"water flux A"},  {&w.flux_[1], fine * 16, kUav, L"water flux B"},
        {&w.bed_, fine * 4, kUav, L"water bed"},          {&w.statics_, fine * 12, kUav, L"water statics"},
        {&w.summary_, coarse * 16, kUav, L"water summary"}, {&w.wet_map_, coarse, kUav, L"water wet map"},
        {&w.flags_[0], kTiles * 4, kUav, L"water tile flags A"}, {&w.flags_[1], kTiles * 4, kUav, L"water tile flags B"},
        {&w.list_, (4 + kTiles) * 4, kUav, L"water tile list"},
    };
    for (const auto& b : bufs) {
        if (!pp && (b.r == &w.state_[1] || b.r == &w.flux_[1])) continue;  // in place: one of each
        auto r = d.buffer(b.bytes, D3D12_HEAP_TYPE_DEFAULT, b.state, uav, b.name);
        if (!r) return std::unexpected(r.error());
        *b.r = std::move(*r);
        w.bytes_ += b.bytes;
    }
    for (uint32_t s = 0; s < FrameRing::kFrames; ++s) {
        auto p = d.buffer(sizeof(water::Push) * water::kMaxPush, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                          D3D12_RESOURCE_FLAG_NONE, L"water pushes");
        if (!p) return std::unexpected(p.error());
        w.push_buf_[s] = std::move(*p);
        if (auto c = check(w.push_buf_[s].res->Map(0, nullptr, &w.push_map_[s]), "Map water pushes"); !c)
            return std::unexpected(c.error());
        auto rb = d.buffer(uint64_t(kCoarse) * kBand * 16, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST,
                           D3D12_RESOURCE_FLAG_NONE, L"water band readback");
        if (!rb) return std::unexpected(rb.error());
        w.band_buf_[s] = std::move(*rb);
        w.band_b0_[s] = -1;
        auto trb = d.buffer(256, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, L"water tiles readback");
        if (!trb) return std::unexpected(trb.error());
        w.tiles_rb_[s] = std::move(*trb);
    }
    {
        D3D12_INDIRECT_ARGUMENT_DESC arg{};
        arg.Type = D3D12_INDIRECT_ARGUMENT_TYPE_DISPATCH;
        D3D12_COMMAND_SIGNATURE_DESC sd{};
        sd.ByteStride = sizeof(D3D12_DISPATCH_ARGUMENTS);
        sd.NumArgumentDescs = 1;
        sd.pArgumentDescs = &arg;
        if (auto c = check(d.raw()->CreateCommandSignature(&sd, nullptr, IID_PPV_ARGS(&w.dispatch_)), "water command signature"); !c)
            return std::unexpected(c.error());
    }

    // The hand-over, interleaved per coarse cell, uploaded once.
    std::vector<float> cells(coarse * 9);
    for (size_t j = 0; j < coarse; ++j) {
        const float v[9] = {init.bed[j], init.depth[j], init.river[j], init.out_level[j], init.rough[j],
                            init.fxp[j], init.fxn[j], init.fzp[j], init.fzn[j]};
        std::memcpy(&cells[j * 9], v, sizeof v);
    }
    auto up = d.buffer(cells.size() * 4, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
    if (!up) return std::unexpected(up.error());
    void* p = nullptr;
    if (auto c = check(up->res->Map(0, nullptr, &p), "Map water hand-over"); !c) return std::unexpected(c.error());
    std::memcpy(p, cells.data(), cells.size() * 4);
    up->res->Unmap(0, nullptr);

    auto cl_r = ring.begin(d);
    if (!cl_r) return std::unexpected(cl_r.error());
    auto* cl = *cl_r;
    w.record_bed(cl, 0, 0, kFine - 1, kFine - 1);
    w.bind(cl);
    w.bed_.transition(cl, kSrv);
    cl->SetComputeRootShaderResourceView(kT0 + 2, va(w.bed_));
    cl->SetComputeRootShaderResourceView(kT0 + 8, up->res->GetGPUVirtualAddress());
    cl->SetComputeRootUnorderedAccessView(kU0 + 0, va(w.flux_[0]));
    cl->SetComputeRootUnorderedAccessView(kU0 + 1, va(w.state_[0]));
    cl->SetComputeRootUnorderedAccessView(kU0 + 5, va(w.statics_));
    cl->SetPipelineState(w.init_.pso.Get());
    cl->Dispatch(kFine / 8, kFine / 8, 1);
    w.statics_.transition(cl, kSrv);
    w.record_wet(cl);
    if (auto r = ring.end(d); !r) return std::unexpected(r.error());
    if (auto r = d.wait_idle(); !r) return std::unexpected(r.error());
    return w;
}

void GpuWater::bind(ID3D12GraphicsCommandList* cl) {
    cl->SetComputeRootSignature(root_.Get());
    // Every root descriptor points somewhere valid; each pass sets the ones it reads or writes.
    for (uint32_t k = 0; k < kSrvs; ++k) cl->SetComputeRootShaderResourceView(kT0 + k, va(bed_));
    for (uint32_t k = 0; k < kUavs; ++k) cl->SetComputeRootUnorderedAccessView(kU0 + k, va(summary_));
    // The depth passes flag tiles in every layout: they must write a flag buffer.
    cl->SetComputeRootUnorderedAccessView(kU0 + 6, va(flags_[parity_ ^ 1]));
}

void GpuWater::record_bed(ID3D12GraphicsCommandList* cl, uint32_t a0, uint32_t b0, uint32_t a1, uint32_t b1) {
    Marker m(cl, L"Water beds");
    bind(cl);
    // The ground is read in place; it goes back to the state it was found in.
    Resource* g[3] = {ground_.rock, ground_.soil, ground_.loose};
    D3D12_RESOURCE_STATES was[3];
    for (int k = 0; k < 3; ++k) {
        was[k] = g[k]->state;
        g[k]->transition(cl, kSrv);
        cl->SetComputeRootShaderResourceView(kT0 + 5 + uint32_t(k), va(*g[k]));
    }
    bed_.transition(cl, kUav);
    const Constants c{0, a0, b0, a1, b1, ground_.verts, 0, 0};
    cl->SetComputeRoot32BitConstants(kConst, 8, &c, 0);
    cl->SetComputeRootUnorderedAccessView(kU0 + 4, va(bed_));
    cl->SetPipelineState(bed_pass_.pso.Get());
    cl->Dispatch((a1 - a0 + 8) / 8, (b1 - b0 + 8) / 8, 1);
    bed_.transition(cl, kSrv);
    for (int k = 0; k < 3; ++k) g[k]->transition(cl, was[k]);
}

void GpuWater::surface_changed(int x0, int z0, int x1, int z1) {
    const int a0 = std::max(0, x0 - 1), a1 = std::min(int(kFine) - 1, x1);
    const int b0 = std::max(0, z0 - 1), b1 = std::min(int(kFine) - 1, z1);
    auto& d = bed_dirty_;
    if (d[2] < 0) d = {a0, b0, a1, b1};
    else d = {std::min(d[0], a0), std::min(d[1], b0), std::max(d[2], a1), std::max(d[3], b1)};
}

void GpuWater::record_bed_now(ID3D12GraphicsCommandList* cl) {
    if (bed_dirty_[2] < 0) return;
    record_bed(cl, uint32_t(bed_dirty_[0]), uint32_t(bed_dirty_[1]), uint32_t(bed_dirty_[2]), uint32_t(bed_dirty_[3]));
    bed_dirty_[2] = -1;
}

void GpuWater::push(double x, double z, float vx, float vz, float strength) {
    if (pushes_.size() >= water::kMaxPush) return;
    water::Push p{};
    if (!water::push_cell(x, z, p.a, p.b)) return;
    p.vx = vx;
    p.vz = vz;
    p.strength = strength;
    pushes_.push_back(p);
}

void GpuWater::record_tick(ID3D12GraphicsCommandList* cl, uint32_t slot) {
    ZoneScopedN("Water GPU record");
    Marker m(cl, L"Water tick");
    record_bed_now(cl);
    const uint32_t np = uint32_t(pushes_.size());
    if (np) std::memcpy(push_map_[slot], pushes_.data(), np * sizeof(water::Push));
    pushes_.clear();
    bind(cl);
    bed_.transition(cl, kSrv);
    statics_.transition(cl, kSrv);
    cl->SetComputeRootShaderResourceView(kT0 + 2, va(bed_));
    cl->SetComputeRootShaderResourceView(kT0 + 3, va(statics_));
    cl->SetComputeRootShaderResourceView(kT0 + 4, va(push_buf_[slot]));
    // Tiles: list those flagged last tick and their neighbours; clear this tick's flags.
    const bool tiled = layout_ == Layout::tiles && !full_;
    const uint32_t prev = parity_, next = parity_ ^ 1;
    flags_[prev].transition(cl, kSrv);
    flags_[next].transition(cl, kUav);
    cl->SetComputeRootShaderResourceView(kT0 + 10, va(flags_[prev]));
    cl->SetComputeRootUnorderedAccessView(kU0 + 6, va(flags_[next]));
    tiles_copied_[slot] = false;
    tiles_full_[slot] = !tiled;
    // Built in every layout (the depth passes flag tiles in all of them); only `tiles` uses the list.
    list_.transition(cl, kUav);
    cl->SetComputeRootUnorderedAccessView(kU0 + 7, va(list_));
    cl->SetPipelineState(build_.pso.Get());
    cl->Dispatch(kTiles / 64, 1, 1);
    uav_barrier(cl);
    cl->SetPipelineState(args_.pso.Get());
    cl->Dispatch(1, 1, 1);
    list_.transition(cl, kListRead);
    cl->SetComputeRootShaderResourceView(kT0 + 9, va(list_));
    if (tiled) {
        cl->CopyBufferRegion(tiles_rb_[slot].get(), 0, list_.get(), 0, 4);
        tiles_copied_[slot] = true;
    }
    uav_barrier(cl);  // the cleared flags before the depth passes flag tiles
    auto run = [&](const Pipeline& all, const Pipeline& tile, uint32_t groups) {
        if (tiled) {
            cl->SetPipelineState(tile.pso.Get());
            cl->ExecuteIndirect(dispatch_.Get(), 1, list_.get(), 0, nullptr, 0);
        } else {
            cl->SetPipelineState(all.pso.Get());
            cl->Dispatch(groups, groups, 1);
        }
    };
    for (int s = 0; s < 2; ++s) {
        // Ping-pong: state a, flux a -> flux b; state a, flux b -> state b. In place: a = b = 0, and the
        // transitions between the passes order each pass's writes before the next one's reads.
        const uint32_t a = cur_, b = layout_ == Layout::ping_pong ? cur_ ^ 1 : cur_;
        Constants c{s == 0 ? np : 0, 0, 0, 0, 0, 0, 0, 0};
        cl->SetComputeRoot32BitConstants(kConst, 8, &c, 0);
        // flux: state a, flux a -> flux b
        state_[a].transition(cl, kSrv);
        if (a != b) flux_[a].transition(cl, kSrv);
        flux_[b].transition(cl, kUav);
        cl->SetComputeRootShaderResourceView(kT0 + 0, va(state_[a]));
        if (a != b) cl->SetComputeRootShaderResourceView(kT0 + 1, va(flux_[a]));
        cl->SetComputeRootUnorderedAccessView(kU0 + 0, va(flux_[b]));
        run(flux_pass_, flux_tiles_, kFine / 8);
        // depth: state a, flux b -> state b
        flux_[b].transition(cl, kSrv);
        state_[b].transition(cl, kUav);
        cl->SetComputeRootShaderResourceView(kT0 + 1, va(flux_[b]));
        cl->SetComputeRootUnorderedAccessView(kU0 + 1, va(state_[b]));
        run(depth_pass_, depth_tiles_, kFine / 8);
        cur_ = b;
    }
    parity_ = next;
    // summary: from the newest state and flux
    state_[cur_].transition(cl, kSrv);
    summary_.transition(cl, kUav);
    cl->SetComputeRootShaderResourceView(kT0 + 0, va(state_[cur_]));
    cl->SetComputeRootShaderResourceView(kT0 + 1, va(flux_[cur_]));
    cl->SetComputeRootUnorderedAccessView(kU0 + 2, va(summary_));
    run(summary_pass_, summary_tiles_, kCoarse / 8);
    full_ = false;
    // A band every other tick: the whole map about every 0.7 s (as the browser).
    band_b0_[slot] = -1;
    if (!(read_skip_ = !read_skip_)) {
        const uint32_t b0 = band_, rows = std::min(kBand, kCoarse - b0);
        band_ = (band_ + kBand) % kCoarse;
        summary_.transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
        cl->CopyBufferRegion(band_buf_[slot].get(), 0, summary_.get(), uint64_t(b0) * kCoarse * 16, uint64_t(rows) * kCoarse * 16);
        band_b0_[slot] = int32_t(b0);
    }
    summary_.transition(cl, kUav);
}

void GpuWater::record_wet(ID3D12GraphicsCommandList* cl) {
    bind(cl);
    state_[cur_].transition(cl, kSrv);
    wet_map_.transition(cl, kUav);
    cl->SetComputeRootShaderResourceView(kT0 + 0, va(state_[cur_]));
    cl->SetComputeRootUnorderedAccessView(kU0 + 3, va(wet_map_));
    cl->SetPipelineState(wet_pass_.pso.Get());
    cl->Dispatch(kCoarse * kCoarse / 4 / 64, 1, 1);
}

bool GpuWater::collect(uint32_t slot, Band& out) {
    if (layout_ != Layout::tiles || tiles_full_[slot]) active_tiles_ = kTiles;
    tiles_full_[slot] = false;
    if (tiles_copied_[slot]) {
        const D3D12_RANGE r{0, 4};
        void* p = nullptr;
        if (SUCCEEDED(tiles_rb_[slot].res->Map(0, &r, &p))) {
            uint32_t n = 0;
            std::memcpy(&n, p, 4);
            active_tiles_ = n;
            const D3D12_RANGE none{0, 0};
            tiles_rb_[slot].res->Unmap(0, &none);
        }
        tiles_copied_[slot] = false;
    }
    if (band_b0_[slot] < 0) return false;
    const uint32_t b0 = uint32_t(band_b0_[slot]), rows = std::min(kBand, kCoarse - b0);
    const D3D12_RANGE range{0, size_t(rows) * kCoarse * 16};
    void* p = nullptr;
    if (FAILED(band_buf_[slot].res->Map(0, &range, &p))) return false;
    out.b0 = b0;
    out.rows = rows;
    out.data.resize(size_t(rows) * kCoarse);
    std::memcpy(out.data.data(), p, range.End);
    const D3D12_RANGE none{0, 0};
    band_buf_[slot].res->Unmap(0, &none);
    band_b0_[slot] = -1;
    return true;
}

Result<> GpuWater::download(Device& d, FrameRing& ring, Snapshot& s) {
    const uint64_t fine = uint64_t(kFine) * kFine, coarse = uint64_t(kCoarse) * kCoarse;
    const uint64_t o_flux = fine * 8, o_sum = o_flux + fine * 16, o_wet = o_sum + coarse * 16, total = o_wet + coarse;
    auto rb = d.buffer(total, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
    if (!rb) return std::unexpected(rb.error());
    auto cl_r = ring.begin(d);
    if (!cl_r) return std::unexpected(cl_r.error());
    auto* cl = *cl_r;
    struct C { Resource* r; uint64_t off, bytes; };
    for (auto [r, off, bytes] : {C{&state_[cur_], 0, fine * 8}, C{&flux_[cur_], o_flux, fine * 16}, C{&summary_, o_sum, coarse * 16},
                                 C{&wet_map_, o_wet, coarse}}) {
        const auto was = r->state;
        r->transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
        cl->CopyBufferRegion(rb->get(), off, r->get(), 0, bytes);
        r->transition(cl, was);
    }
    if (auto r = ring.end(d); !r) return r;
    if (auto r = d.wait_idle(); !r) return r;
    void* p = nullptr;
    if (auto r = check(rb->res->Map(0, nullptr, &p), "Map water snapshot"); !r) return r;
    const auto* bytes = static_cast<const uint8_t*>(p);
    s.wet.resize(fine);
    s.depth.resize(fine);
    const auto* st = reinterpret_cast<const float*>(bytes);
    for (uint64_t i = 0; i < fine; ++i) {
        s.wet[i] = st[i * 2];
        s.depth[i] = st[i * 2 + 1];
    }
    s.flux.resize(fine);
    std::memcpy(s.flux.data(), bytes + o_flux, fine * 16);
    s.summary.resize(coarse);
    std::memcpy(s.summary.data(), bytes + o_sum, coarse * 16);
    s.wet_map.resize(coarse);
    std::memcpy(s.wet_map.data(), bytes + o_wet, coarse);
    rb->res->Unmap(0, nullptr);
    return {};
}

}  // namespace gpu
