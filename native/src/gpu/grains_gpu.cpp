#include "gpu/grains_gpu.hpp"

#include "profile.hpp"

#include <algorithm>
#include <cstring>

namespace gpu {
namespace {
constexpr auto kSrv = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
constexpr auto kUav = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
constexpr auto kDst = D3D12_RESOURCE_STATE_COPY_DEST;
constexpr auto kSrc = D3D12_RESOURCE_STATE_COPY_SOURCE;

// The shader's constants (shaders/grains.hlsl, cbuffer Params): the browser's 112-byte uniform.
struct Params {
    uint32_t n, sub, nB, nBed;
    float h, R, cellS, gy;
    float muS, muK, muG, omega;
    float vMax, vFresh, dvMax;
    uint32_t nOps;
    float tN;
    uint32_t tV;
    float tCell, tHalf;
    uint32_t bkOff, bedOff, bedHOff, opsOff;
    float damp, plate, under_floor;
    uint32_t max;
};
static_assert(sizeof(Params) == 112);
// Root parameters: 0 constants, 1..3 UAV u0..u2 (S, I, C), 4..6 SRV t0..t2 (F, D, H).
enum : uint32_t { kConst = 0, kS = 1, kI = 2, kC = 3, kF = 4, kD = 5, kH = 6 };

D3D12_GPU_VIRTUAL_ADDRESS va(const Resource& r) { return r.res->GetGPUVirtualAddress(); }
void uav_barrier(ID3D12GraphicsCommandList* cl) {
    D3D12_RESOURCE_BARRIER b{};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
    b.UAV.pResource = nullptr;  // every UAV: each pass reads what the one before wrote
    cl->ResourceBarrier(1, &b);
}
uint64_t align(uint64_t x, uint64_t a) { return (x + a - 1) / a * a; }
}  // namespace

Result<std::unique_ptr<GpuGrains>> GpuGrains::create(Device& d, const sim::GrainParams& p, sim::GrainGround ground) {
    std::unique_ptr<GpuGrains> g(new GpuGrains());
    g->d_ = &d;
    g->prm_ = p;
    g->g_ = std::move(ground);
    g->v_ = uint32_t(g->g_.n_cells + 1);
    {
        auto b = shaders::grains_contacts_cs();
        if (auto c = check(d.raw()->CreateRootSignature(0, b.data, b.size, IID_PPV_ARGS(&g->root_)), "grains root signature"); !c)
            return std::unexpected(c.error());
    }
    struct P { Pipeline* p; Bytecode b; const wchar_t* name; };
    for (auto [pp, b, name] : {P{&g->edits_, shaders::grains_edits_cs(), L"grains edits"}, P{&g->clear_, shaders::grains_clear_counts_cs(), L"grains clear"},
                               P{&g->predict_, shaders::grains_predict_cs(), L"grains predict"}, P{&g->scan_, shaders::grains_scan_cs(), L"grains scan"},
                               P{&g->scatter_, shaders::grains_scatter_cs(), L"grains scatter"}, P{&g->contacts_, shaders::grains_contacts_cs(), L"grains contacts"},
                               P{&g->boundary_, shaders::grains_boundary_cs(), L"grains boundary"}, P{&g->finish_, shaders::grains_finish_cs(), L"grains finish"}}) {
        auto r = compute_pipeline(d.raw(), g->root_.Get(), b, name);
        if (!r) return std::unexpected(r.error());
        *pp = std::move(*r);
    }
    const uint64_t MAX = p.max, V = g->v_;
    const auto uav = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;
    struct B { Resource* r; uint64_t bytes; D3D12_RESOURCE_STATES state; D3D12_RESOURCE_FLAGS flags; const wchar_t* name; };
    const B bufs[] = {
        {&g->s_, MAX * 4 * 16, kUav, uav, L"grains state"},
        {&g->i_, (6 * MAX + kHash) * 4, kUav, uav, L"grains cells"},
        {&g->c_, uint64_t(kHash) * 4, kUav, uav, L"grains counts"},
        {&g->f_, 16, kDst, D3D12_RESOURCE_FLAG_NONE, L"grains shapes"},
        {&g->dbuf_, uint64_t(1) << 18, kDst, D3D12_RESOURCE_FLAG_NONE, L"grains step data"},
        {&g->h_, V * V * 4, kDst, D3D12_RESOURCE_FLAG_NONE, L"grains ground"},
    };
    for (const auto& b : bufs) {
        auto r = d.buffer(b.bytes, D3D12_HEAP_TYPE_DEFAULT, b.state, b.flags, b.name);
        if (!r) return std::unexpected(r.error());
        *b.r = std::move(*r);
        g->bytes_ += b.bytes;
    }
    g->d_cap_ = (uint64_t(1) << 18) / 4;
    for (auto& s : g->slots_) {
        if (auto c = check(d.raw()->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&s.alloc)), "grains allocator"); !c)
            return std::unexpected(c.error());
        auto rb = d.buffer(MAX * 2 * 16, D3D12_HEAP_TYPE_READBACK, kDst, D3D12_RESOURCE_FLAG_NONE, L"grains read-back");
        if (!rb) return std::unexpected(rb.error());
        s.readback = std::move(*rb);
        void* m = nullptr;
        if (auto c = check(s.readback.res->Map(0, nullptr, &m), "Map grains read-back"); !c) return std::unexpected(c.error());
        s.rb_map = static_cast<const float*>(m);
        g->bytes_ += MAX * 2 * 16;
        if (auto r = g->grow_upload(s, uint64_t(1) << 18); !r) return std::unexpected(r.error());
    }
    if (auto c = check(d.raw()->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, g->slots_[0].alloc.Get(), nullptr, IID_PPV_ARGS(&g->list_)),
                       "grains command list");
        !c)
        return std::unexpected(c.error());
    g->list_->SetName(L"grains");
    // The whole ground, once (as the browser's constructor). Any rectangle the terrain holds is left for
    // the first step, which sends the same values again.
    {
        std::vector<float> h(size_t(V) * V);
        for (size_t i = 0; i < h.size(); ++i) h[i] = float(g->g_.height(i));
        auto up = d.buffer(h.size() * 4, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
        if (!up) return std::unexpected(up.error());
        void* m = nullptr;
        if (auto c = check(up->res->Map(0, nullptr, &m), "Map grains ground"); !c) return std::unexpected(c.error());
        std::memcpy(m, h.data(), h.size() * 4);
        up->res->Unmap(0, nullptr);
        auto* cl = g->list_.Get();
        cl->CopyBufferRegion(g->h_.get(), 0, up->get(), 0, h.size() * 4);
        g->h_.transition(cl, kSrv);
        g->f_.transition(cl, kSrv);
        g->dbuf_.transition(cl, kSrv);
        if (auto c = check(cl->Close(), "Close grains list"); !c) return std::unexpected(c.error());
        d.submit(cl);
        g->last_fence_ = d.signal();
        if (auto r = d.wait(g->last_fence_, 60000); !r) return std::unexpected(r.error());
    }
    return g;
}

GpuGrains::~GpuGrains() {
    if (d_ && last_fence_) (void)d_->wait(last_fence_, 10000);
    for (auto& s : slots_) {
        if (s.readback.res && s.rb_map) s.readback.res->Unmap(0, nullptr);
        if (s.upload.res && s.up_map) s.upload.res->Unmap(0, nullptr);
    }
}

Result<> GpuGrains::grow_upload(Slot& s, uint64_t bytes) {
    if (bytes <= s.up_cap) return {};
    const uint64_t cap = std::max(bytes, s.up_cap * 2);
    if (s.upload.res && s.up_map) s.upload.res->Unmap(0, nullptr);
    s.up_map = nullptr;
    // The slot is idle (its step was collected), so its old buffer is no longer read.
    auto r = d_->buffer(cap, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"grains upload");
    if (!r) return std::unexpected(r.error());
    bytes_ += cap - s.up_cap;
    s.upload = std::move(*r);
    s.up_cap = cap;
    return check(s.upload.res->Map(0, nullptr, &s.up_map), "Map grains upload");
}

// Every step that could read it was submitted before the last fence.
void GpuGrains::retire(Resource&& r) { retired_.emplace_back(std::move(r), last_fence_); }

bool GpuGrains::busy() const {
    const uint64_t done = d_->completed();
    int behind = 0;
    for (const auto& s : slots_) behind += s.pending && s.fence > done;
    return behind >= sim::MAX_BEHIND;
}

bool GpuGrains::lost() const { return !error_.empty() || d_->removed_reason() != S_OK; }

void GpuGrains::set_shapes(std::span<const float> data) {
    shapes_.assign(data.begin(), data.end());
    shapes_pending_ = true;
}

void GpuGrains::load_state(std::span<const float> x, std::span<const float> v) {
    state_x_.assign(x.begin(), x.end());
    state_v_.assign(v.begin(), v.end());
    for (size_t i = 3; i < state_v_.size(); i += 4) state_v_[i] = 0.f;
}

void GpuGrains::poll() {
    const uint64_t done = d_->completed();
    // Oldest first, so the newest finished step's read-back is the one kept.
    std::array<Slot*, kSlots> order;
    for (uint32_t k = 0; k < kSlots; ++k) order[k] = &slots_[k];
    std::sort(order.begin(), order.end(), [](const Slot* a, const Slot* b) { return a->seq < b->seq; });
    for (Slot* s : order) {
        if (!s->pending || s->fence > done) continue;
        s->pending = false;
        if (!s->read || s->seq <= newest_) continue;
        newest_ = s->seq;
        sim::Snapshot sn;
        sn.seq = s->seq;
        sn.n = s->n;
        sn.x.assign(s->rb_map, s->rb_map + size_t(s->n) * 4);
        sn.v.assign(s->rb_map + size_t(prm_.max) * 4, s->rb_map + size_t(prm_.max) * 4 + size_t(s->n) * 4);
        snap_ = std::move(sn);
    }
    std::erase_if(retired_, [done](const auto& r) { return r.second <= done; });
}

std::optional<sim::Snapshot> GpuGrains::take_snapshot() {
    poll();
    auto s = std::move(snap_);
    snap_.reset();
    return s;
}

Result<> GpuGrains::idle(uint32_t timeout_ms) {
    if (last_fence_)
        if (auto r = d_->wait(last_fence_, timeout_ms); !r) return r;
    poll();
    return {};
}

int64_t GpuGrains::step(const sim::StepInput& in) {
    ZoneScopedN("Grains GPU step");
    poll();
    if (lost() || busy()) { ++dropped_; return -1; }
    Slot* slot = nullptr;
    for (auto& s : slots_)
        if (!s.pending) { slot = &s; break; }
    if (!slot) { ++dropped_; return -1; }  // cannot happen: MAX_BEHIND < kSlots
    if (auto r = record(*slot, in); !r) {
        error_ = describe(r.error());
        return -1;
    }
    const int64_t seq = ++seq_;
    slot->seq = seq;
    slot->n = in.n;
    slot->pending = true;
    slot->read = in.n > 0;
    slot->fence = last_fence_;
    if (in.n == 0) {
        newest_ = seq;
        snap_ = sim::Snapshot{seq, 0, {}, {}};
    }
    return seq;
}

Result<> GpuGrains::record(Slot& s, const sim::StepInput& in) {
    const uint64_t MAX = prm_.max;
    const uint32_t V = v_;
    // What goes up: shapes, a state to load, this step's data, the ground's changed cells.
    auto rect = g_.take_rect();
    int x0 = 0, z0 = 0, x1 = -1, z1 = -1;
    if (rect) {
        z0 = std::max(0, (*rect)[1]); z1 = std::min(int(V) - 1, (*rect)[3]);
        x0 = std::max(0, (*rect)[0]); x1 = std::min(int(V) - 1, (*rect)[2]);
    }
    const uint64_t ground_bytes = (x1 >= x0 && z1 >= z0) ? uint64_t(x1 - x0 + 1) * uint64_t(z1 - z0 + 1) * 4 : 0;
    const uint64_t shape_bytes = shapes_pending_ ? std::max<uint64_t>(16, shapes_.size() * 4) : 0;
    const uint64_t n_state = std::min(state_x_.size(), state_v_.size()) / 4;
    const uint64_t state_bytes = n_state * 16 * 3;
    const uint64_t data_bytes = in.data.size() * 4;
    uint64_t at = 0;
    const uint64_t o_shapes = at; at = align(at + shape_bytes, 256);
    const uint64_t o_state = at; at = align(at + state_bytes, 256);
    const uint64_t o_data = at; at = align(at + data_bytes, 256);
    const uint64_t o_ground = at; at += ground_bytes;
    if (auto r = grow_upload(s, at); !r) return r;
    auto* up = static_cast<uint8_t*>(s.up_map);
    if (shape_bytes) {
        std::memset(up + o_shapes, 0, shape_bytes);
        std::memcpy(up + o_shapes, shapes_.data(), shapes_.size() * 4);
    }
    if (n_state) {
        std::memcpy(up + o_state, state_x_.data(), n_state * 16);
        std::memcpy(up + o_state + n_state * 16, state_x_.data(), n_state * 16);
        std::memcpy(up + o_state + n_state * 32, state_v_.data(), n_state * 16);
    }
    if (data_bytes) std::memcpy(up + o_data, in.data.data(), data_bytes);
    if (ground_bytes) {
        auto* h = reinterpret_cast<float*>(up + o_ground);
        size_t k = 0;
        for (int z = z0; z <= z1; ++z)
            for (int x = x0; x <= x1; ++x) h[k++] = float(g_.height(size_t(z) * V + size_t(x)));
    }

    if (auto c = check(s.alloc->Reset(), "Reset grains allocator"); !c) return c;
    auto* cl = list_.Get();
    if (auto c = check(cl->Reset(s.alloc.Get(), nullptr), "Reset grains list"); !c) return c;
    // Buffers that must grow are replaced; the old ones live until the GPU is past them.
    if (shape_bytes) {
        retire(std::move(f_));
        auto r = d_->buffer(shape_bytes, D3D12_HEAP_TYPE_DEFAULT, kDst, D3D12_RESOURCE_FLAG_NONE, L"grains shapes");
        if (!r) return std::unexpected(r.error());
        f_ = std::move(*r);
        cl->CopyBufferRegion(f_.get(), 0, s.upload.get(), o_shapes, shape_bytes);
        f_.transition(cl, kSrv);
        shapes_pending_ = false;
    }
    if (in.data.size() > d_cap_) {
        retire(std::move(dbuf_));
        d_cap_ = std::max<uint64_t>(in.data.size(), d_cap_ * 2);
        auto r = d_->buffer(d_cap_ * 4, D3D12_HEAP_TYPE_DEFAULT, kDst, D3D12_RESOURCE_FLAG_NONE, L"grains step data");
        if (!r) return std::unexpected(r.error());
        dbuf_ = std::move(*r);
    }
    if (data_bytes) {
        dbuf_.transition(cl, kDst);
        cl->CopyBufferRegion(dbuf_.get(), 0, s.upload.get(), o_data, data_bytes);
    }
    dbuf_.transition(cl, kSrv);
    if (ground_bytes) {
        h_.transition(cl, kDst);
        const uint64_t row = uint64_t(x1 - x0 + 1) * 4;
        if (x0 == 0 && x1 == int(V) - 1) {
            cl->CopyBufferRegion(h_.get(), uint64_t(z0) * V * 4, s.upload.get(), o_ground, ground_bytes);
        } else {
            for (int z = z0; z <= z1; ++z)
                cl->CopyBufferRegion(h_.get(), (uint64_t(z) * V + uint64_t(x0)) * 4, s.upload.get(), o_ground + uint64_t(z - z0) * row, row);
        }
        h_.transition(cl, kSrv);
    }
    if (n_state) {
        s_.transition(cl, kDst);
        cl->CopyBufferRegion(s_.get(), 0, s.upload.get(), o_state, n_state * 16);
        cl->CopyBufferRegion(s_.get(), MAX * 16, s.upload.get(), o_state + n_state * 16, n_state * 16);
        cl->CopyBufferRegion(s_.get(), MAX * 32, s.upload.get(), o_state + n_state * 32, n_state * 16);
        state_x_.clear();
        state_v_.clear();
    }
    s_.transition(cl, kUav);

    // The browser's passes and dispatches.
    Params c{};
    c.n = in.n; c.nB = in.n_b; c.nBed = in.n_bed; c.h = float(in.h);
    c.R = float(prm_.r); c.cellS = float(prm_.cell_s); c.gy = float(prm_.gy);
    c.muS = float(prm_.mu_s); c.muK = float(prm_.mu_k); c.muG = float(prm_.mu_g); c.omega = float(prm_.omega);
    c.vMax = float(prm_.v_max); c.vFresh = float(prm_.v_fresh); c.dvMax = float(prm_.dv_max); c.nOps = in.n_ops;
    c.tN = float(g_.n_cells); c.tV = V; c.tCell = float(g_.cell); c.tHalf = float(g_.half);
    c.bkOff = in.bk_off; c.bedOff = in.bed_off; c.bedHOff = in.bed_h_off; c.opsOff = in.ops_off;
    c.damp = float(prm_.damp); c.plate = float(prm_.plate); c.under_floor = float(prm_.under_floor); c.max = prm_.max;
    cl->SetComputeRootSignature(root_.Get());
    cl->SetComputeRootUnorderedAccessView(kS, va(s_));
    cl->SetComputeRootUnorderedAccessView(kI, va(i_));
    cl->SetComputeRootUnorderedAccessView(kC, va(c_));
    cl->SetComputeRootShaderResourceView(kF, va(f_));
    cl->SetComputeRootShaderResourceView(kD, va(dbuf_));
    cl->SetComputeRootShaderResourceView(kH, va(h_));
    const uint32_t subs = std::min<uint32_t>(sim::MAX_SUB, in.substeps);
    const uint32_t groups = (in.n + 63) / 64;
    auto run = [&](const Pipeline& p, uint32_t x) {
        cl->SetPipelineState(p.pso.Get());
        cl->Dispatch(x, 1, 1);
        uav_barrier(cl);
    };
    c.sub = 0;
    cl->SetComputeRoot32BitConstants(kConst, sizeof(Params) / 4, &c, 0);
    if (in.n_ops > 0) run(edits_, 1);
    if (in.n > 0) {
        Marker mark(cl, L"Grains solve");
        for (uint32_t sub = 0; sub < subs; ++sub) {
            c.sub = sub;
            cl->SetComputeRoot32BitConstants(kConst, sizeof(Params) / 4, &c, 0);
            run(clear_, kHash / 256);
            run(predict_, groups);
            run(scan_, 1);
            run(scatter_, groups);
            for (uint32_t it = 0; it < prm_.iters; ++it) {
                run(contacts_, groups);
                run(boundary_, groups);
            }
            run(finish_, groups);
        }
    }
    if (in.n > 0) {
        // Positions and velocities of the first n grains, for the read-back.
        s_.transition(cl, kSrc);
        cl->CopyBufferRegion(s.readback.get(), 0, s_.get(), 0, uint64_t(in.n) * 16);
        cl->CopyBufferRegion(s.readback.get(), MAX * 16, s_.get(), 2 * MAX * 16, uint64_t(in.n) * 16);
        s_.transition(cl, kUav);
    }
    if (auto e = check(cl->Close(), "Close grains list"); !e) return e;
    d_->submit(cl);
    last_fence_ = d_->signal();
    return {};
}

}  // namespace gpu
