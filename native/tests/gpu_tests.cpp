// Direct3D 12 tests, without a window: device creation, the build's shaders and pipelines, a compute
// dispatch checked against the CPU, GPU timestamps, and the diagnostic passes drawing what they are
// given. CI runs them on WARP (the software adapter); `--hardware` uses the first hardware adapter.
#include "gpu/d3d12.hpp"
#include "gpu/pipelines.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace {
int failures = 0, checks = 0;
#define CHECK(c, ...)                                                                                     \
    do {                                                                                                  \
        ++checks;                                                                                         \
        if (!(c)) {                                                                                       \
            ++failures;                                                                                   \
            std::printf("  FAIL %s:%d: %s %s\n", __FILE__, __LINE__, #c, std::format("" __VA_ARGS__).c_str()); \
        }                                                                                                 \
    } while (0)
template <class T>
T must(gpu::Result<T> r, const char* what) {
    if (!r) {
        std::printf("  FATAL %s: %s\n", what, gpu::describe(r.error()).c_str());
        std::exit(2);
    }
    if constexpr (!std::is_void_v<T>) return std::move(*r);
}
#define MUST(e) must(e, #e)

uint32_t lowbias32(uint32_t x) {  // as fill_test.hlsl
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}

/// Records with `rec`, submits, waits.
template <class F>
void run(gpu::Device& d, gpu::FrameRing& ring, F&& rec) {
    auto* cl = MUST(ring.begin(d));
    rec(cl);
    MUST(ring.end(d));
    MUST(d.wait_idle());
}

void test_device(gpu::Device& d) {
    const auto& i = d.info();
    const auto m = d.memory();
    std::printf("  adapter: %s (vendor %04x, %s), feature level %d_%d, shader model %d.%d, binding tier %d, waves %u-%u\n",
                i.name.c_str(), i.vendor_id, i.software ? "software" : "hardware", (i.feature_level >> 12) & 0x1F,
                (i.feature_level >> 8) & 0xF, i.shader_model >> 4, i.shader_model & 0xF, int(i.binding_tier),
                i.wave_lanes_min, i.wave_lanes_max);
    std::printf("  memory: local %.0f of %.0f MB, shared %.0f of %.0f MB; timestamps %llu Hz\n", m.local_usage / 1048576.0,
                m.local_budget / 1048576.0, m.shared_usage / 1048576.0, m.shared_budget / 1048576.0,
                static_cast<unsigned long long>(d.timestamp_frequency()));
    CHECK(i.shader_model >= D3D_SHADER_MODEL_6_0, "the shaders are compiled for SM 6.0");
    CHECK(m.local_budget > 0 || m.shared_budget > 0);
    CHECK(d.timestamp_frequency() > 0);
}

void test_pipelines(gpu::Device& d) {
    namespace s = gpu::shaders;
    CHECK(gpu::compute_pipeline(d.raw(), s::diagnostic_cs(), L"diag").has_value());
    CHECK(gpu::compute_pipeline(d.raw(), s::diagnostic_grains_cs(), L"grains").has_value());
    CHECK(gpu::compute_pipeline(d.raw(), s::fill_test_cs(), L"fill").has_value());
    CHECK(gpu::fullscreen_pipeline(d.raw(), s::blit_vs(), s::blit_ps(), gpu::Swapchain::kFormat, L"blit").has_value());
}

void test_descriptors(gpu::Device& d) {
    auto h = MUST(gpu::DescriptorHeap::create(d.raw(), D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV, 4, true));
    auto a = MUST(h.alloc()), b = MUST(h.alloc());
    CHECK(a.index == 0 && b.index == 1 && b.cpu.ptr > a.cpu.ptr && b.gpu.ptr > a.gpu.ptr);
    h.free(a.index);
    CHECK(MUST(h.alloc()).index == 0, "freed slots are reused");
    MUST(h.alloc());
    MUST(h.alloc());
    CHECK(!h.alloc().has_value(), "a full heap refuses");
}

void test_compute(gpu::Device& d, gpu::FrameRing& ring) {
    constexpr uint32_t n = 1u << 20, seed = 0x2024;
    auto p = MUST(gpu::compute_pipeline(d.raw(), gpu::shaders::fill_test_cs(), L"fill"));
    auto buf = MUST(d.buffer(n * 4, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
                             D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS, L"fill"));
    auto rb = MUST(d.buffer(n * 4, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, L"rb"));
    auto timer = MUST(gpu::GpuTimer::create(d));
    const uint32_t slot = ring.slot();
    run(d, ring, [&](ID3D12GraphicsCommandList* cl) {
        gpu::Marker m(cl, L"fill test");
        timer.begin(cl, slot, "fill");
        cl->SetComputeRootSignature(p.root.Get());
        const uint32_t c[2] = {n, seed};
        cl->SetComputeRoot32BitConstants(0, 2, c, 0);
        cl->SetComputeRootUnorderedAccessView(1, buf.res->GetGPUVirtualAddress());
        cl->SetPipelineState(p.pso.Get());
        cl->Dispatch(n / 256, 1, 1);
        timer.end(cl, slot);
        buf.transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
        cl->CopyResource(rb.get(), buf.get());
        timer.resolve(cl, slot);
    });
    timer.collect(slot);
    void* mapped = nullptr;
    D3D12_RANGE all{0, n * 4};
    MUST(gpu::check(rb.res->Map(0, &all, &mapped), "Map"));
    const auto* got = static_cast<const uint32_t*>(mapped);
    uint32_t wrong = 0, first = UINT32_MAX;
    for (uint32_t i = 0; i < n; ++i)
        if (got[i] != lowbias32(i ^ seed) && !wrong++) first = i;
    rb.res->Unmap(0, nullptr);
    const double ms = timer.last().empty() ? -1 : timer.last()[0].ms;
    std::printf("  compute: %u values written by the GPU, %u differ from the CPU%s; dispatch %.3f ms (GPU timestamps)\n", n,
                wrong, wrong ? std::format(" (first at {})", first).c_str() : "", ms);
    CHECK(wrong == 0);
    CHECK(timer.last().size() == 1 && ms > 0, "a timestamped span: {} ms", ms);
}

void test_diagnostic_passes(gpu::Device& d, gpu::FrameRing& ring) {
    // A 64 x 64 view of an empty world but for one grain at the centre: the grain's pixels change,
    // the corners (outside the terrain tile) stay background.
    constexpr uint32_t W = 64, H = 64;
    auto diag = MUST(gpu::compute_pipeline(d.raw(), gpu::shaders::diagnostic_cs(), L"diag"));
    auto grains = MUST(gpu::compute_pipeline(d.raw(), gpu::shaders::diagnostic_grains_cs(), L"grains"));
    auto heap = MUST(gpu::DescriptorHeap::create(d.raw(), D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV, 1, true));
    auto uav = MUST(heap.alloc());
    auto tex = MUST(d.texture2d(W, H, DXGI_FORMAT_R8G8B8A8_UNORM, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
                                D3D12_RESOURCE_STATE_UNORDERED_ACCESS, L"diag"));
    D3D12_UNORDERED_ACCESS_VIEW_DESC u{};
    u.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    u.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
    d.raw()->CreateUnorderedAccessView(tex.get(), nullptr, &u, uav.cpu);
    const uint32_t cells = 4;
    std::vector<float> heights((cells + 1) * (cells + 1), 0.f);
    const float grain[4] = {7.f, 0.5f, 0.f, 0.f};  // world (7, 0.5, 0): right of the 4 m terrain tile
    auto up = MUST(d.buffer(256 + heights.size() * 4, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ));
    void* p = nullptr;
    MUST(gpu::check(up.res->Map(0, nullptr, &p), "Map"));
    std::memcpy(p, grain, sizeof grain);
    std::memcpy(static_cast<char*>(p) + 256, heights.data(), heights.size() * 4);
    up.res->Unmap(0, nullptr);
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT fp{};
    UINT64 total = 0;
    auto desc = tex.res->GetDesc();
    d.raw()->GetCopyableFootprints(&desc, 0, 1, 0, &fp, nullptr, nullptr, &total);
    auto rb = MUST(d.buffer(total, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST));
    // centre (7, 0) and 0.125 m per pixel: the view spans x 3..11 m, z -4..4 m; the 4 m tile is x -2..2.
    struct {
        uint32_t w, h, n_bodies, cells;
        float extent, mpp, cx, cz;
        uint32_t n_grains;
        float grain_r, pad[2];
    } c{W, H, 0, cells, 4.f, 0.125f, 7.f, 0.f, 1, 0.3f, {0, 0}};
    run(d, ring, [&](ID3D12GraphicsCommandList* cl) {
        ID3D12DescriptorHeap* hs[] = {heap.raw()};
        cl->SetDescriptorHeaps(1, hs);
        cl->SetComputeRootSignature(diag.root.Get());
        cl->SetComputeRoot32BitConstants(0, 12, &c, 0);
        cl->SetComputeRootShaderResourceView(1, up.res->GetGPUVirtualAddress() + 256);
        cl->SetComputeRootShaderResourceView(2, up.res->GetGPUVirtualAddress());  // no bodies read
        cl->SetComputeRootShaderResourceView(3, up.res->GetGPUVirtualAddress());
        cl->SetComputeRootDescriptorTable(4, uav.gpu);
        cl->SetPipelineState(diag.pso.Get());
        cl->Dispatch(W / 8, H / 8, 1);
        D3D12_RESOURCE_BARRIER b{};
        b.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
        b.UAV.pResource = tex.get();
        cl->ResourceBarrier(1, &b);
        cl->SetPipelineState(grains.pso.Get());
        cl->Dispatch(1, 1, 1);
        tex.transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
        D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
        dst.pResource = rb.get();
        dst.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
        dst.PlacedFootprint = fp;
        src.pResource = tex.get();
        src.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
        cl->CopyTextureRegion(&dst, 0, 0, 0, &src, nullptr);
    });
    MUST(gpu::check(rb.res->Map(0, nullptr, &p), "Map"));
    auto px = [&](uint32_t x, uint32_t y) { return static_cast<const uint8_t*>(p) + y * fp.Footprint.RowPitch + x * 4; };
    const uint8_t* centre = px(32, 32);
    const uint8_t* corner = px(63, 0);
    uint32_t grain_px = 0;
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) grain_px += px(x, y)[0] > 60;
    std::printf("  diagnostic passes: centre (%u, %u, %u), corner (%u, %u, %u), %u grain pixels\n", centre[0], centre[1],
                centre[2], corner[0], corner[1], corner[2], grain_px);
    CHECK(corner[0] == 15 && corner[1] == 18 && corner[2] == 20 && corner[3] == 255, "background");
    CHECK(centre[0] > 60 && centre[0] > centre[2], "grain colour at the centre");
    // A disc of radius 0.3 m / 0.125 m = 2.4 px: 13 to 25 pixels.
    CHECK(grain_px >= 13 && grain_px <= 25, "{}", grain_px);
    rb.res->Unmap(0, nullptr);
}
}  // namespace

int main(int argc, char** argv) {
    bool warp = true, debug = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--hardware") warp = false;
        else if (a == "--warp") warp = true;
        else if (a == "--debug") debug = true;
    }
    auto dev = gpu::Device::create({warp, debug});
    if (!dev) {
        std::printf("FATAL device: %s\n", gpu::describe(dev.error()).c_str());
        return 2;
    }
    auto ring = MUST(gpu::FrameRing::create(dev->raw()));
    const std::pair<const char*, std::function<void()>> tests[] = {
        {"device", [&] { test_device(*dev); }},
        {"pipelines", [&] { test_pipelines(*dev); }},
        {"descriptors", [&] { test_descriptors(*dev); }},
        {"compute", [&] { test_compute(*dev, ring); }},
        {"diagnostic passes", [&] { test_diagnostic_passes(*dev, ring); }},
    };
    for (auto& [name, f] : tests) {
        const int before = failures;
        std::printf("[%s]\n", name);
        f();
        std::printf("  %s\n", failures == before ? "ok" : "FAILED");
    }
    const HRESULT removed = dev->removed_reason();
    CHECK(removed == S_OK, "device removed: 0x{:08X}", static_cast<unsigned>(removed));
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
