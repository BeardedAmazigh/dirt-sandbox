#include "app/renderer.hpp"

#include "profile.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>

namespace app {
namespace {
using terrain::colour::hex;
constexpr uint32_t kFrames = gpu::FrameRing::kFrames;
constexpr int kChunks = Renderer::Terrain::N / render::kChunkCells;  // 32 a side
constexpr uint32_t kConstBytes = 512;                                 // FrameConstants, in 256-byte CBV blocks
constexpr uint32_t kListBytes = kChunks * kChunks * 4;
// Per frame in flight: the main constants, the shadow pass's (the same with the sun's matrix as view_proj),
// the main chunk list, the shadow chunk list.
constexpr uint32_t kLightAt = kConstBytes, kListAt = 2 * kConstBytes, kShadowListAt = kListAt + kListBytes;
constexpr uint32_t kSlotBytes = kShadowListAt + kListBytes;
static_assert(kSlotBytes % 256 == 0);

// scene.hlsl's cbuffer Frame.
struct F3 {
    float x, y, z;
};
struct FrameConstants {
    float view_proj[16];
    F3 eye;            float time;
    F3 cam_right;      float tan_half;
    F3 cam_up;         float aspect;
    F3 cam_forward;    float cell;
    F3 sun_dir;        float half_extent;
    F3 sky_top;        float fog_near;
    F3 sky_horizon;    float fog_far;
    F3 fog_colour;     float hemi_intensity;
    F3 hemi_sky;       float sun_intensity;
    F3 hemi_ground;    uint32_t verts;
    F3 sun_colour;     float grain_r;
    uint32_t chunks, n_grains;
    float contour_on, contour_step;
    float light_view_proj[16];
    float shadow_on, shadow_texel, pad2[2];
};
static_assert(sizeof(FrameConstants) == 336 && sizeof(FrameConstants) <= kConstBytes);

// scenery.ts: the sun's shadow camera, 45 m either side of the camera's target, from 1 to 220 m.
constexpr double kShadowHalf = 45, kShadowNear = 1, kShadowFar = 220;
F3 f3(const render::Vec3& v) { return {float(v.x), float(v.y), float(v.z)}; }
F3 f3(const terrain::Rgb& c) { return {float(c.r), float(c.g), float(c.b)}; }

struct DrawConstants {
    uint32_t first, step, cells, kind;
};

// Root parameters of scene.hlsl: CBV b0, 4 constants b1, SRVs t0..t6, t8, t9, a table for t7.
enum : uint32_t { kCbv = 0, kDraw = 1, kRock = 2, kSoil, kLoose, kColours, kWater, kList, kGrains, kFlux, kBed, kShadowMap };
}  // namespace

gpu::Result<std::unique_ptr<Renderer>> Renderer::create(gpu::Device& d, gpu::FrameRing& ring, gpu::DescriptorHeap& srv,
                                                        sim::World& world, core::Jobs* jobs, uint32_t w, uint32_t h) {
    ZoneScopedN("Renderer create");
    std::unique_ptr<Renderer> r(new Renderer(world, jobs));
    r->dev_ = &d;
    r->srv_ = &srv;
    auto* dv = d.raw();

    // ---- The whole map's colours, on every thread, then up in one copy.
    r->colours_cpu_ = std::make_unique<terrain::GroundColours<Terrain>>();
    {
        const auto t0 = std::chrono::steady_clock::now();
        r->colours_cpu_->build_all(world.terrain(), jobs);
        r->stats_.startup_colour_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }
    const uint64_t cbytes = terrain::GroundColours<Terrain>::bytes();
    {
        auto up = d.buffer(cbytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"ground colours upload");
        if (!up) return std::unexpected(up.error());
        void* p = nullptr;
        if (auto c = gpu::check(up->res->Map(0, nullptr, &p), "Map ground colours upload"); !c) return std::unexpected(c.error());
        std::memcpy(p, r->colours_cpu_->data(), cbytes);
        up->res->Unmap(0, nullptr);
        auto b = d.buffer(cbytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, L"ground colours");
        if (!b) return std::unexpected(b.error());
        r->colours_ = std::move(*b);
        auto cl = ring.begin(d);
        if (!cl) return std::unexpected(cl.error());
        (*cl)->CopyBufferRegion(r->colours_.get(), 0, up->get(), 0, cbytes);
        r->colours_.transition(*cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        if (auto e = ring.end(d); !e) return std::unexpected(e.error());
        if (auto e = d.wait_idle(); !e) return std::unexpected(e.error());
    }
    r->chunk_y_.resize(size_t(kChunks) * kChunks);
    r->chunk_bounds(0, 0, Terrain::N, Terrain::N);

    // ---- Index buffers, one per level of detail (the browser's chunkIndex), in an upload heap: small, read often.
    for (size_t lod = 0; lod < 4; ++lod) {
        const auto idx = render::chunk_index(render::kChunkCells / render::kLodSteps[lod]);
        auto b = d.buffer(idx.size() * 2, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"chunk indices");
        if (!b) return std::unexpected(b.error());
        void* p = nullptr;
        if (auto c = gpu::check(b->res->Map(0, nullptr, &p), "Map chunk indices"); !c) return std::unexpected(c.error());
        std::memcpy(p, idx.data(), idx.size() * 2);
        b->res->Unmap(0, nullptr);
        r->index_[lod] = std::move(*b);
        r->index_count_[lod] = uint32_t(idx.size());
    }
    {
        auto b = d.buffer(uint64_t(kFrames) * kSlotBytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                          D3D12_RESOURCE_FLAG_NONE, L"scene frame constants and chunk lists");
        if (!b) return std::unexpected(b.error());
        r->frame_buf_ = std::move(*b);
        void* p = nullptr;
        D3D12_RANGE none{0, 0};
        if (auto c = gpu::check(r->frame_buf_.res->Map(0, &none, &p), "Map scene frame buffer"); !c) return std::unexpected(c.error());
        r->frame_map_ = static_cast<uint8_t*>(p);
    }

    // ---- Pipelines: one root signature (read from the sky's vertex shader) for every scene pass.
    {
        gpu::GraphicsDesc g;
        g.vs = gpu::shaders::scene_sky_vs();
        g.ps = gpu::shaders::scene_sky_ps();
        g.targets = 2;
        g.formats[0] = kHdr;
        g.formats[1] = kWhat;
        g.depth_format = kDepth;
        auto sky = gpu::graphics_pipeline(dv, g, L"sky");
        if (!sky) return std::unexpected(sky.error());
        r->sky_ = std::move(*sky);
        g.root = r->sky_.root.Get();
        g.depth_test = g.depth_write = true;
        g.vs = gpu::shaders::scene_ground_vs();
        g.ps = gpu::shaders::scene_ground_ps();
        auto ground = gpu::graphics_pipeline(dv, g, L"ground");
        if (!ground) return std::unexpected(ground.error());
        r->ground_ = std::move(*ground);
        g.vs = gpu::shaders::scene_grains_vs();
        g.ps = gpu::shaders::scene_grains_ps();
        auto grains = gpu::graphics_pipeline(dv, g, L"grains");
        if (!grains) return std::unexpected(grains.error());
        r->grains_ = std::move(*grains);
        g.vs = gpu::shaders::scene_water_vs();
        g.ps = gpu::shaders::scene_water_ps();
        g.depth_write = false;
        g.alpha_blend = true;
        auto water = gpu::graphics_pipeline(dv, g, L"water");
        if (!water) return std::unexpected(water.error());
        r->water_ = std::move(*water);
        // Into the shadow map: depth only, nearer wins (not reversed), no pixel shader.
        gpu::GraphicsDesc s;
        s.root = g.root;
        s.targets = 0;
        s.depth_format = kDepth;
        s.depth_test = s.depth_write = true;
        s.depth_func = D3D12_COMPARISON_FUNC_LESS;
        s.vs = gpu::shaders::scene_ground_vs();
        auto gs = gpu::graphics_pipeline(dv, s, L"ground shadow");
        if (!gs) return std::unexpected(gs.error());
        r->ground_shadow_ = std::move(*gs);
        s.vs = gpu::shaders::scene_grains_vs();
        auto ss = gpu::graphics_pipeline(dv, s, L"grains shadow");
        if (!ss) return std::unexpected(ss.error());
        r->grains_shadow_ = std::move(*ss);
        auto comp = gpu::compute_pipeline(dv, gpu::shaders::composite_cs(), L"composite");
        if (!comp) return std::unexpected(comp.error());
        r->composite_ = std::move(*comp);
    }

    // ---- Targets and their descriptors.
    auto rtv = gpu::DescriptorHeap::create(dv, D3D12_DESCRIPTOR_HEAP_TYPE_RTV, 2, false);
    auto dsv = gpu::DescriptorHeap::create(dv, D3D12_DESCRIPTOR_HEAP_TYPE_DSV, 2, false);
    if (!rtv) return std::unexpected(rtv.error());
    if (!dsv) return std::unexpected(dsv.error());
    r->rtv_.emplace(std::move(*rtv));
    r->dsv_.emplace(std::move(*dsv));
    auto a = r->rtv_->alloc(), b2 = r->rtv_->alloc(), c = r->dsv_->alloc(), c2 = r->dsv_->alloc();
    auto s0 = srv.alloc(), s1 = srv.alloc(), s2 = srv.alloc();
    if (!a || !b2 || !c || !c2 || !s0 || !s1 || !s2) return std::unexpected(gpu::Error{E_OUTOFMEMORY, "scene descriptors"});
    r->hdr_srv_ = *s0;
    r->what_srv_ = *s1;
    r->shadow_srv_ = *s2;

    // ---- The shadow map: written as depth, read as a float texture.
    {
        auto sm = d.texture2d(kShadowSize, kShadowSize, DXGI_FORMAT_R32_TYPELESS, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,
                              D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, L"sun shadow map");
        if (!sm) return std::unexpected(sm.error());
        r->shadow_ = std::move(*sm);
        D3D12_DEPTH_STENCIL_VIEW_DESC dd{};
        dd.Format = DXGI_FORMAT_D32_FLOAT;
        dd.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2D;
        dv->CreateDepthStencilView(r->shadow_.get(), &dd, r->dsv_->at(1).cpu);
        D3D12_SHADER_RESOURCE_VIEW_DESC sd{};
        sd.Format = DXGI_FORMAT_R32_FLOAT;
        sd.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        sd.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        sd.Texture2D.MipLevels = 1;
        dv->CreateShaderResourceView(r->shadow_.get(), &sd, r->shadow_srv_.cpu);
    }
    if (auto e = r->create_targets(w, h); !e) return std::unexpected(e.error());
    return r;
}

Renderer::~Renderer() {
    for (uint32_t s = 0; s < kFrames; ++s)
        if (up_map_[s]) up_[s].res->Unmap(0, nullptr);
    if (frame_map_) frame_buf_.res->Unmap(0, nullptr);
    if (srv_ && hdr_srv_.index != UINT32_MAX) srv_->free(hdr_srv_.index);
    if (srv_ && what_srv_.index != UINT32_MAX) srv_->free(what_srv_.index);
    if (srv_ && shadow_srv_.index != UINT32_MAX) srv_->free(shadow_srv_.index);
}

gpu::Result<> Renderer::create_targets(uint32_t w, uint32_t h) {
    auto& d = *dev_;
    auto* dv = d.raw();
    w_ = std::max(w, 1u);
    h_ = std::max(h, 1u);
    auto hdr = d.texture2d(w_, h_, kHdr, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, D3D12_RESOURCE_STATE_RENDER_TARGET, L"scene colour (linear)");
    auto what = d.texture2d(w_, h_, kWhat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, D3D12_RESOURCE_STATE_RENDER_TARGET, L"scene contents");
    auto depth = d.texture2d(w_, h_, kDepth, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL | D3D12_RESOURCE_FLAG_DENY_SHADER_RESOURCE,
                             D3D12_RESOURCE_STATE_DEPTH_WRITE, L"scene depth");
    if (!hdr) return std::unexpected(hdr.error());
    if (!what) return std::unexpected(what.error());
    if (!depth) return std::unexpected(depth.error());
    hdr_ = std::move(*hdr);
    what_ = std::move(*what);
    depth_ = std::move(*depth);
    dv->CreateRenderTargetView(hdr_.get(), nullptr, rtv_->at(0).cpu);
    dv->CreateRenderTargetView(what_.get(), nullptr, rtv_->at(1).cpu);
    D3D12_DEPTH_STENCIL_VIEW_DESC dsd{};
    dsd.Format = kDepth;
    dsd.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2D;
    dv->CreateDepthStencilView(depth_.get(), &dsd, dsv_->at(0).cpu);
    auto srv_of = [&](gpu::Resource& t, DXGI_FORMAT f, const gpu::DescriptorHeap::Slot& s) {
        D3D12_SHADER_RESOURCE_VIEW_DESC sd{};
        sd.Format = f;
        sd.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        sd.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        sd.Texture2D.MipLevels = 1;
        dv->CreateShaderResourceView(t.get(), &sd, s.cpu);
    };
    srv_of(hdr_, kHdr, hdr_srv_);
    srv_of(what_, kWhat, what_srv_);
    return {};
}

gpu::Result<> Renderer::resize(uint32_t w, uint32_t h) { return create_targets(w, h); }

void Renderer::chunk_bounds(int x0, int z0, int x1, int z1) {
    const auto& t = world_.terrain();
    const int c0x = std::max(0, x0 / render::kChunkCells), c1x = std::min(kChunks - 1, x1 / render::kChunkCells);
    const int c0z = std::max(0, z0 / render::kChunkCells), c1z = std::min(kChunks - 1, z1 / render::kChunkCells);
    for (int cz = c0z; cz <= c1z; ++cz)
        for (int cx = c0x; cx <= c1x; ++cx) {
            float lo = 1e30f, hi = -1e30f;
            for (int iz = cz * render::kChunkCells; iz <= (cz + 1) * render::kChunkCells; ++iz)
                for (int ix = cx * render::kChunkCells; ix <= (cx + 1) * render::kChunkCells; ++ix) {
                    const float y = float(t.height(size_t(iz) * Terrain::V + size_t(ix)));
                    lo = std::min(lo, y);
                    hi = std::max(hi, y);
                }
            chunk_y_[size_t(cz) * kChunks + size_t(cx)] = {lo, hi};
        }
}

gpu::Result<> Renderer::upload_colours(ID3D12GraphicsCommandList* cl, uint32_t slot, int x0, int z0, int x1, int z1) {
    constexpr int V = Terrain::V;
    const uint64_t w = uint64_t(x1 - x0 + 1), rows = uint64_t(z1 - z0 + 1), bytes = w * rows * 8;
    if (up_size_[slot] < bytes) {
        // This slot's previous frame is done (FrameRing::begin waited): free to replace.
        if (up_map_[slot]) up_[slot].res->Unmap(0, nullptr);
        up_map_[slot] = nullptr;
        const uint64_t size = std::max<uint64_t>(bytes, 1u << 20);
        auto b = dev_->buffer(size, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"ground colours rect upload");
        if (!b) return std::unexpected(b.error());
        up_[slot] = std::move(*b);
        D3D12_RANGE none{0, 0};
        if (auto c = gpu::check(up_[slot].res->Map(0, &none, &up_map_[slot]), "Map ground colours rect upload"); !c) return c;
        up_size_[slot] = size;
    }
    auto* dst = static_cast<uint8_t*>(up_map_[slot]);
    const auto* src = colours_cpu_->data();
    colours_.transition(cl, D3D12_RESOURCE_STATE_COPY_DEST);
    if (w == uint64_t(V)) {
        std::memcpy(dst, src + uint64_t(z0) * V, bytes);
        cl->CopyBufferRegion(colours_.get(), uint64_t(z0) * V * 8, up_[slot].get(), 0, bytes);
    } else {
        for (uint64_t z = 0; z < rows; ++z) {
            const uint64_t at = (uint64_t(z0) + z) * V + uint64_t(x0);
            std::memcpy(dst + z * w * 8, src + at, w * 8);
            cl->CopyBufferRegion(colours_.get(), at * 8, up_[slot].get(), z * w * 8, w * 8);
        }
    }
    stats_.uploaded_bytes += bytes;
    return {};
}

gpu::Result<> Renderer::record(ID3D12GraphicsCommandList* cl, uint32_t slot, gpu::GpuTimer& timer, gpu::WorldGpu& wg,
                               const std::optional<std::array<int, 4>>& changed, const View& v, gpu::Resource& out,
                               D3D12_GPU_DESCRIPTOR_HANDLE out_uav) {
    ZoneScopedN("Renderer record");
    using T = Terrain;
    // ---- Colours: a vertex's colour reads the ground up to 6 vertices away (its occlusion), and one more for
    // the slope; the changed rectangle (already 3 wider than the edit) is widened by 7.
    stats_.colour_ms = 0;
    if (changed) {
        const auto t0 = std::chrono::steady_clock::now();
        const int x0 = std::max((*changed)[0] - 7, 0), z0 = std::max((*changed)[1] - 7, 0);
        const int x1 = std::min((*changed)[2] + 7, T::V - 1), z1 = std::min((*changed)[3] + 7, T::V - 1);
        if (x0 <= x1 && z0 <= z1) {
            colours_cpu_->build(world_.terrain(), x0, z0, x1, z1, jobs_);
            stats_.recoloured += uint64_t(x1 - x0 + 1) * uint64_t(z1 - z0 + 1);
            if (auto r = upload_colours(cl, slot, x0, z0, x1, z1); !r) return r;
            chunk_bounds(x0, z0, x1, z1);
        }
        stats_.colour_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }

    // ---- This frame's constants and chunk list.
    uint8_t* region = frame_map_ + size_t(slot) * kSlotBytes;
    const auto& c = v.camera;
    const auto m = c.view_proj();
    const render::Vec3 sun_offset{-55, 48, 38};  // SUN_OFFSET (main.ts): the sun follows the camera's target
    const auto lm = render::light_view_proj(v.lod_centre + sun_offset, v.lod_centre, kShadowHalf, kShadowNear, kShadowFar);
    {
        const auto sun = render::normalize(sun_offset);  // and the sky's sunDir
        FrameConstants k{};
        std::memcpy(k.view_proj, m.m.data(), sizeof k.view_proj);
        k.eye = f3(c.eye);
        k.time = float(v.time);
        k.cam_right = f3(c.right);
        k.tan_half = float(c.tan_half());
        k.cam_up = f3(c.up);
        k.aspect = float(c.aspect);
        k.cam_forward = f3(c.forward);
        k.cell = float(T::CELL);
        k.sun_dir = f3(sun);
        k.half_extent = float(T::HALF);
        k.sky_top = f3(hex(0x336bbd));
        k.sky_horizon = f3(hex(0xcfdee8));
        k.fog_colour = f3(hex(0xc9d9e3));
        k.fog_near = 80;
        k.fog_far = 950;
        k.hemi_sky = f3(hex(0xb9d3f2));
        k.hemi_ground = f3(hex(0x6a6744));
        k.hemi_intensity = 1.0f;
        k.sun_colour = f3(hex(0xffe7c2));
        k.sun_intensity = 3.5f;
        k.verts = uint32_t(T::V);
        k.grain_r = v.grain_r;
        k.chunks = uint32_t(kChunks);
        k.n_grains = v.n_grains;
        k.contour_on = v.contours ? 1.f : 0.f;
        k.contour_step = 1.f;  // the browser's default spacing (1 m)
        std::memcpy(k.light_view_proj, lm.m.data(), sizeof k.light_view_proj);
        k.shadow_on = v.shadows ? 1.f : 0.f;
        k.shadow_texel = 1.f / float(kShadowSize);
        std::memcpy(region, &k, sizeof k);
        std::memcpy(k.view_proj, lm.m.data(), sizeof k.view_proj);  // the shadow pass draws from the sun
        std::memcpy(region + kLightAt, &k, sizeof k);
    }
    std::array<uint32_t, 4> first{}, shadow_first{}, shadow_count{};
    {
        std::array<std::vector<uint32_t>, 4> by_lod, shadow_lod;
        const render::Frustum fr(m), lfr(lm);
        const double span = render::kChunkCells * T::CELL;
        stats_.culled = 0;
        for (int cz = 0; cz < kChunks; ++cz)
            for (int cx = 0; cx < kChunks; ++cx) {
                const auto& y = chunk_y_[size_t(cz) * kChunks + size_t(cx)];
                // Skirts hang up to 7.8 m below; water stands a few metres above at most.
                const render::Vec3 lo{-T::HALF + cx * span, double(y[0]) - 8, -T::HALF + cz * span};
                const render::Vec3 hi{lo.x + span, double(y[1]) + 4, lo.z + span};
                // Casters at the main view's level of detail, so the ground shades itself as it is drawn.
                const auto lod = size_t(render::chunk_lod(cx, cz, v.lod_centre.x, v.lod_centre.z, T::CELL, T::HALF));
                if (v.shadows && lfr.overlaps(lo, hi)) shadow_lod[lod].push_back(uint32_t(cz * kChunks + cx));
                if (!fr.overlaps(lo, hi)) {
                    ++stats_.culled;
                    continue;
                }
                by_lod[lod].push_back(uint32_t(cz * kChunks + cx));
            }
        auto* slist = reinterpret_cast<uint32_t*>(region + kShadowListAt);
        uint32_t sat = 0;
        for (size_t lod = 0; lod < 4; ++lod) {
            shadow_first[lod] = sat;
            shadow_count[lod] = uint32_t(shadow_lod[lod].size());
            std::memcpy(slist + sat, shadow_lod[lod].data(), shadow_lod[lod].size() * 4);
            sat += shadow_count[lod];
        }
        stats_.shadow_chunks = sat;
        auto* list = reinterpret_cast<uint32_t*>(region + kListAt);
        uint32_t at = 0;
        stats_.triangles = 0;
        for (size_t lod = 0; lod < 4; ++lod) {
            first[lod] = at;
            std::memcpy(list + at, by_lod[lod].data(), by_lod[lod].size() * 4);
            at += uint32_t(by_lod[lod].size());
            stats_.chunks[lod] = uint32_t(by_lod[lod].size());
            stats_.triangles += uint64_t(by_lod[lod].size()) * (index_count_[lod] / 3);
        }
    }
    const D3D12_GPU_VIRTUAL_ADDRESS base = frame_buf_.res->GetGPUVirtualAddress() + uint64_t(slot) * kSlotBytes;

    // ---- The scene.
    gpu::Marker mk(cl, L"Scene");
    timer.begin(cl, slot, "scene");
    auto gr = wg.ground();
    gpu::Resource* reads[6] = {gr.rock, gr.soil, gr.loose, &wg.water().state(), &wg.water().flux(), &wg.water().bed()};
    D3D12_RESOURCE_STATES was[6];
    for (int k = 0; k < 6; ++k) {
        was[k] = reads[k]->state;
        reads[k]->transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    }
    colours_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    cl->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    cl->SetGraphicsRootSignature(sky_.root.Get());
    cl->SetGraphicsRootShaderResourceView(kRock, gr.rock->res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kSoil, gr.soil->res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kLoose, gr.loose->res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kColours, colours_.res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kWater, wg.water().state().res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kFlux, wg.water().flux().res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kBed, wg.water().bed().res->GetGPUVirtualAddress());
    // With no grains, any valid address will do: the grain pass draws nothing.
    cl->SetGraphicsRootShaderResourceView(kGrains, v.grains ? v.grains : base);
    auto chunks = [&](const gpu::Pipeline& p, uint32_t kind, const std::array<uint32_t, 4>& at, const std::array<uint32_t, 4>& n) {
        cl->SetPipelineState(p.pso.Get());
        for (size_t lod = 0; lod < 4; ++lod) {
            if (!n[lod]) continue;
            const uint32_t step = uint32_t(render::kLodSteps[lod]);
            const DrawConstants dc{at[lod], step, uint32_t(render::kChunkCells) / step, kind};
            cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
            D3D12_INDEX_BUFFER_VIEW ib{index_[lod].res->GetGPUVirtualAddress(), index_count_[lod] * 2, DXGI_FORMAT_R16_UINT};
            cl->IASetIndexBuffer(&ib);
            cl->DrawIndexedInstanced(index_count_[lod], n[lod], 0, 0, 0);
        }
    };

    // ---- The sun's shadow map: the ground's chunks and the grains, as depth seen from the sun.
    {
        gpu::Marker ms(cl, L"Shadow map");
        shadow_.transition(cl, D3D12_RESOURCE_STATE_DEPTH_WRITE);
        const auto sdsv = dsv_->at(1).cpu;
        cl->OMSetRenderTargets(0, nullptr, FALSE, &sdsv);
        cl->ClearDepthStencilView(sdsv, D3D12_CLEAR_FLAG_DEPTH, 1.f, 0, 0, nullptr);
        if (v.shadows) {
            D3D12_VIEWPORT svp{0, 0, float(kShadowSize), float(kShadowSize), 0, 1};
            D3D12_RECT ssc{0, 0, LONG(kShadowSize), LONG(kShadowSize)};
            cl->RSSetViewports(1, &svp);
            cl->RSSetScissorRects(1, &ssc);
            cl->SetGraphicsRootConstantBufferView(kCbv, base + kLightAt);
            cl->SetGraphicsRootShaderResourceView(kList, base + kShadowListAt);
            chunks(ground_shadow_, 1, shadow_first, shadow_count);
            if (v.n_grains) {
                cl->SetPipelineState(grains_shadow_.pso.Get());
                cl->DrawInstanced(24, v.n_grains, 0, 0);
            }
        }
        shadow_.transition(cl, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    }

    hdr_.transition(cl, D3D12_RESOURCE_STATE_RENDER_TARGET);
    what_.transition(cl, D3D12_RESOURCE_STATE_RENDER_TARGET);
    const D3D12_CPU_DESCRIPTOR_HANDLE rtvs[2] = {rtv_->at(0).cpu, rtv_->at(1).cpu};
    const auto dsv = dsv_->at(0).cpu;
    cl->OMSetRenderTargets(2, rtvs, FALSE, &dsv);
    cl->ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, 0.f, 0, 0, nullptr);  // reversed: 0 is far
    D3D12_VIEWPORT vp{0, 0, float(w_), float(h_), 0, 1};
    D3D12_RECT sc{0, 0, LONG(w_), LONG(h_)};
    cl->RSSetViewports(1, &vp);
    cl->RSSetScissorRects(1, &sc);
    cl->SetGraphicsRootConstantBufferView(kCbv, base);
    cl->SetGraphicsRootShaderResourceView(kList, base + kListAt);
    cl->SetGraphicsRootDescriptorTable(kShadowMap, shadow_srv_.gpu);
    DrawConstants none{0, 1, 1, 0};
    cl->SetGraphicsRoot32BitConstants(kDraw, 4, &none, 0);

    cl->SetPipelineState(sky_.pso.Get());
    cl->DrawInstanced(3, 1, 0, 0);

    chunks(ground_, 1, first, stats_.chunks);
    if (v.n_grains) {
        cl->SetPipelineState(grains_.pso.Get());
        cl->DrawInstanced(24, v.n_grains, 0, 0);
    }
    chunks(water_, 2, first, stats_.chunks);
    for (int k = 0; k < 6; ++k) reads[k]->transition(cl, was[k]);
    timer.end(cl, slot);

    // ---- The composite, into the app's frame texture.
    {
        gpu::Marker mc(cl, L"Composite");
        timer.begin(cl, slot, "composite");
        hdr_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        what_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        out.transition(cl, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        const uint32_t k[4] = {w_, h_, 0, 0};
        cl->SetComputeRootSignature(composite_.root.Get());
        cl->SetComputeRoot32BitConstants(0, 4, k, 0);
        cl->SetComputeRootDescriptorTable(1, hdr_srv_.gpu);
        cl->SetComputeRootDescriptorTable(2, what_srv_.gpu);
        cl->SetComputeRootDescriptorTable(3, out_uav);
        cl->SetPipelineState(composite_.pso.Get());
        cl->Dispatch((w_ + 7) / 8, (h_ + 7) / 8, 1);
        timer.end(cl, slot);
    }
    return {};
}

uint64_t Renderer::bytes() const {
    auto alloc = [&](const gpu::Resource& r) -> uint64_t {
        if (!r.res) return 0;
        const auto desc = r.res->GetDesc();
        return dev_->raw()->GetResourceAllocationInfo(0, 1, &desc).SizeInBytes;
    };
    uint64_t b = alloc(colours_) + alloc(hdr_) + alloc(what_) + alloc(depth_) + alloc(shadow_) + alloc(frame_buf_);
    for (const auto& i : index_) b += alloc(i);
    for (auto s : up_size_) b += s;
    return b;
}

}  // namespace app
