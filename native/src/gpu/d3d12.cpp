#include "gpu/d3d12.hpp"
#include "gpu/requirements.hpp"

#include <algorithm>
#include <cstdio>
#include <format>
#include <utility>

#include "profile.hpp"

namespace gpu {

std::string narrow(std::wstring_view w) {
    std::string s;
    s.reserve(w.size());
    for (wchar_t c : w) s.push_back(c < 128 ? static_cast<char>(c) : '?');
    return s;
}

std::string describe(const Error& e) {
    char hr[16];
    std::snprintf(hr, sizeof hr, "0x%08lX", static_cast<unsigned long>(e.hr));
    return e.what + " (HRESULT " + hr + ")";
}

void Resource::transition(ID3D12GraphicsCommandList* cl, D3D12_RESOURCE_STATES to) {
    if (state == to) return;
    D3D12_RESOURCE_BARRIER b{};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    b.Transition.pResource = res.Get();
    b.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    b.Transition.StateBefore = state;
    b.Transition.StateAfter = to;
    cl->ResourceBarrier(1, &b);
    state = to;
}

// ---------------------------------------------------------------------------------------- Device

namespace {
/// What an adapter is and can do, from its description and a device made on it.
AdapterInfo describe_adapter(IDXGIFactory6* factory, IDXGIAdapter3* adapter, ID3D12Device* device) {
    AdapterInfo in;
    DXGI_ADAPTER_DESC1 desc{};
    adapter->GetDesc1(&desc);
    in.name = narrow(desc.Description);
    in.vendor_id = desc.VendorId;
    in.device_id = desc.DeviceId;
    in.dedicated_vram = desc.DedicatedVideoMemory;
    in.shared_memory = desc.SharedSystemMemory;
    in.software = (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) != 0;
    DXGI_QUERY_VIDEO_MEMORY_INFO mi{};
    if (SUCCEEDED(adapter->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &mi))) in.budget = mi.Budget;
    if (!device) return in;
    // 12_2 and SM 6.6 by value: older SDK headers (and MinGW's) do not name them.
    const D3D_FEATURE_LEVEL levels[] = {static_cast<D3D_FEATURE_LEVEL>(0xc200), D3D_FEATURE_LEVEL_12_1, D3D_FEATURE_LEVEL_12_0};
    D3D12_FEATURE_DATA_FEATURE_LEVELS fl{static_cast<UINT>(std::size(levels)), levels, D3D_FEATURE_LEVEL_12_0};
    if (SUCCEEDED(device->CheckFeatureSupport(D3D12_FEATURE_FEATURE_LEVELS, &fl, sizeof fl))) in.feature_level = fl.MaxSupportedFeatureLevel;
    D3D12_FEATURE_DATA_SHADER_MODEL sm{static_cast<D3D_SHADER_MODEL>(0x66)};
    while (FAILED(device->CheckFeatureSupport(D3D12_FEATURE_SHADER_MODEL, &sm, sizeof sm)) && sm.HighestShaderModel > D3D_SHADER_MODEL_5_1)
        sm.HighestShaderModel = static_cast<D3D_SHADER_MODEL>(sm.HighestShaderModel - 1);
    in.shader_model = sm.HighestShaderModel;
    D3D12_FEATURE_DATA_D3D12_OPTIONS o{};
    if (SUCCEEDED(device->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS, &o, sizeof o))) in.binding_tier = o.ResourceBindingTier;
    D3D12_FEATURE_DATA_D3D12_OPTIONS1 o1{};
    if (SUCCEEDED(device->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS1, &o1, sizeof o1))) {
        in.wave_ops = o1.WaveOps;
        in.wave_lanes_min = o1.WaveLaneCountMin;
        in.wave_lanes_max = o1.WaveLaneCountMax;
    }
    D3D12_FEATURE_DATA_ARCHITECTURE arch{};
    if (SUCCEEDED(device->CheckFeatureSupport(D3D12_FEATURE_ARCHITECTURE, &arch, sizeof arch))) in.uma = arch.UMA;
    BOOL tearing = FALSE;
    if (factory && SUCCEEDED(factory->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING, &tearing, sizeof tearing))) in.tearing = tearing;
    return in;
}

}  // namespace

req::Caps caps_of(const AdapterInfo& in, bool device) {
    req::Caps c;
    c.name = in.name;
    c.vendor_id = in.vendor_id;
    c.software = in.software;
    c.uma = in.uma;
    c.device = device;
    c.feature_level = uint32_t(in.feature_level);
    c.shader_model = uint32_t(in.shader_model);
    c.dedicated_vram = in.dedicated_vram;
    c.budget = in.budget;
    return c;
}
std::vector<AdapterEntry> list_adapters() {
    std::vector<AdapterEntry> out;
    Com<IDXGIFactory6> f;
    if (FAILED(CreateDXGIFactory2(0, IID_PPV_ARGS(&f)))) return out;
    for (UINT i = 0;; ++i) {
        Com<IDXGIAdapter3> a;
        if (f->EnumAdapterByGpuPreference(i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, IID_PPV_ARGS(&a)) == DXGI_ERROR_NOT_FOUND) break;
        Com<ID3D12Device> d;
        const bool ok = SUCCEEDED(D3D12CreateDevice(a.Get(), D3D_FEATURE_LEVEL_12_0, IID_PPV_ARGS(&d)));
        out.push_back({describe_adapter(f.Get(), a.Get(), ok ? d.Get() : nullptr), ok});
    }
    return out;
}

Result<Device> Device::create(const DeviceDesc& d) {
    ZoneScoped;
    Device dev;
    UINT factory_flags = 0;
    if (d.debug) {
        Com<ID3D12Debug> debug;
        if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&debug)))) {
            debug->EnableDebugLayer();
            factory_flags |= DXGI_CREATE_FACTORY_DEBUG;
        }
    }
    if (auto r = check(CreateDXGIFactory2(factory_flags, IID_PPV_ARGS(&dev.factory_)), "CreateDXGIFactory2"); !r)
        return std::unexpected(r.error());

    // The adapter: WARP when asked; --adapter N; else the first high-performance hardware adapter that meets the
    // game's needs (gpu/requirements.hpp). When none does, the error says why for each.
    if (d.warp) {
        if (auto r = check(dev.factory_->EnumWarpAdapter(IID_PPV_ARGS(&dev.adapter_)), "EnumWarpAdapter"); !r)
            return std::unexpected(r.error());
        if (auto r = check(D3D12CreateDevice(dev.adapter_.Get(), D3D_FEATURE_LEVEL_12_0, IID_PPV_ARGS(&dev.device_)),
                           "D3D12CreateDevice (WARP)");
            !r)
            return std::unexpected(r.error());
    } else {
        std::string why;
        for (UINT i = 0;; ++i) {
            Com<IDXGIAdapter3> a;
            if (dev.factory_->EnumAdapterByGpuPreference(i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, IID_PPV_ARGS(&a)) ==
                DXGI_ERROR_NOT_FOUND)
                break;
            if (d.adapter >= 0 && int(i) != d.adapter) continue;
            DXGI_ADAPTER_DESC1 desc{};
            a->GetDesc1(&desc);
            if (d.adapter < 0 && (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE)) continue;
            Com<ID3D12Device> made;
            const bool ok = SUCCEEDED(D3D12CreateDevice(a.Get(), D3D_FEATURE_LEVEL_12_0, IID_PPV_ARGS(&made)));
            const auto verdict = req::check(caps_of(describe_adapter(dev.factory_.Get(), a.Get(), ok ? made.Get() : nullptr), ok));
            if (ok && verdict.ok()) {
                dev.adapter_ = a;
                dev.device_ = made;
                break;
            }
            for (const auto& b : verdict.blocking) why += (why.empty() ? "" : "\n\n") + b;
        }
        if (!dev.device_) {
            if (d.adapter >= 0 && why.empty())
                why = "There is no graphics adapter number " + std::to_string(d.adapter) + " (dirt_native --gpu-info lists them).";
            if (why.empty()) why = "No graphics card that runs Direct3D 12 was found. " + req::driver_hint(0);
            return std::unexpected(Error{DXGI_ERROR_UNSUPPORTED, why + "\n\n(dirt_native --warp runs on the software renderer, slowly.)"});
        }
    }

    if (d.debug) {
        Com<ID3D12InfoQueue> q;
        if (SUCCEEDED(dev.device_.As(&q))) {
            q->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_CORRUPTION, TRUE);
            q->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_ERROR, TRUE);
        }
    }

    // What the adapter is and can do (shown in the overlay and in reports).
    dev.info_ = describe_adapter(dev.factory_.Get(), dev.adapter_.Get(), dev.device_.Get());

    D3D12_COMMAND_QUEUE_DESC qd{};
    qd.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    if (auto r = check(dev.device_->CreateCommandQueue(&qd, IID_PPV_ARGS(&dev.queue_)), "CreateCommandQueue"); !r)
        return std::unexpected(r.error());
    dev.queue_->SetName(L"direct queue");
    if (auto r = check(dev.device_->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&dev.fence_)), "CreateFence"); !r)
        return std::unexpected(r.error());
    if (auto r = check(dev.queue_->GetTimestampFrequency(&dev.ts_freq_), "GetTimestampFrequency"); !r)
        return std::unexpected(r.error());
    return dev;
}

Device::Device(Device&& o) noexcept
    : factory_(std::move(o.factory_)), adapter_(std::move(o.adapter_)), device_(std::move(o.device_)),
      queue_(std::move(o.queue_)), fence_(std::move(o.fence_)), lock_(std::move(o.lock_)),
      next_(o.next_), ts_freq_(o.ts_freq_), info_(std::move(o.info_)) {}

Device::~Device() {
    if (queue_ && fence_) (void)wait_idle();
}

MemoryInfo Device::memory() const {
    MemoryInfo m;
    DXGI_QUERY_VIDEO_MEMORY_INFO i{};
    if (SUCCEEDED(adapter_->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &i))) {
        m.local_budget = i.Budget;
        m.local_usage = i.CurrentUsage;
    }
    if (SUCCEEDED(adapter_->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL, &i))) {
        m.shared_budget = i.Budget;
        m.shared_usage = i.CurrentUsage;
    }
    return m;
}

uint64_t Device::signal() {
    std::lock_guard g(*lock_);
    queue_->Signal(fence_.Get(), ++next_);
    return next_;
}

Result<> Device::wait(uint64_t value, uint32_t timeout_ms) {
    if (fence_->GetCompletedValue() >= value) return {};
    ZoneScopedN("GPU wait");
    if (info_.software && timeout_ms <= 10000) timeout_ms *= 6;  // drawn by the processor, which others may keep busy
    // An event of this wait's own: another thread may be waiting for another value.
    HANDLE event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (!event) return std::unexpected(Error{HRESULT_FROM_WIN32(GetLastError()), "CreateEvent"});
    if (auto r = check(fence_->SetEventOnCompletion(value, event), "SetEventOnCompletion"); !r) {
        CloseHandle(event);
        return r;
    }
    // A removed device never signals: time out and report why instead of hanging. The event is then left open, as
    // the fence may still set it.
    if (WaitForSingleObject(event, timeout_ms) != WAIT_OBJECT_0)
        return std::unexpected(
            Error{device_->GetDeviceRemovedReason(), std::format("GPU did not finish within {} ms", timeout_ms)});
    CloseHandle(event);
    return {};
}

void Device::submit(ID3D12CommandList* cl) { queue_->ExecuteCommandLists(1, &cl); }

Result<Resource> Device::buffer(uint64_t bytes, D3D12_HEAP_TYPE heap, D3D12_RESOURCE_STATES state,
                                D3D12_RESOURCE_FLAGS flags, std::wstring_view name) {
    D3D12_HEAP_PROPERTIES hp{};
    hp.Type = heap;
    D3D12_RESOURCE_DESC rd{};
    rd.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    rd.Width = std::max<uint64_t>(bytes, 1);
    rd.Height = 1;
    rd.DepthOrArraySize = 1;
    rd.MipLevels = 1;
    rd.SampleDesc.Count = 1;
    rd.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    rd.Flags = flags;
    Resource r;
    r.state = state;
    if (auto c = check(device_->CreateCommittedResource(&hp, D3D12_HEAP_FLAG_NONE, &rd, state, nullptr, IID_PPV_ARGS(&r.res)),
                       "CreateCommittedResource (buffer)");
        !c)
        return std::unexpected(c.error());
    if (!name.empty()) r.res->SetName(std::wstring(name).c_str());
    return r;
}

Result<Resource> Device::texture2d(uint32_t w, uint32_t h, DXGI_FORMAT f, D3D12_RESOURCE_FLAGS flags,
                                   D3D12_RESOURCE_STATES state, std::wstring_view name) {
    D3D12_HEAP_PROPERTIES hp{};
    hp.Type = D3D12_HEAP_TYPE_DEFAULT;
    D3D12_RESOURCE_DESC rd{};
    rd.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    rd.Width = w;
    rd.Height = h;
    rd.DepthOrArraySize = 1;
    rd.MipLevels = 1;
    rd.Format = f;
    rd.SampleDesc.Count = 1;
    rd.Flags = flags;
    Resource r;
    r.state = state;
    if (auto c = check(device_->CreateCommittedResource(&hp, D3D12_HEAP_FLAG_NONE, &rd, state, nullptr, IID_PPV_ARGS(&r.res)),
                       "CreateCommittedResource (texture)");
        !c)
        return std::unexpected(c.error());
    if (!name.empty()) r.res->SetName(std::wstring(name).c_str());
    return r;
}

// -------------------------------------------------------------------------------- DescriptorHeap

Result<DescriptorHeap> DescriptorHeap::create(ID3D12Device* d, D3D12_DESCRIPTOR_HEAP_TYPE type, uint32_t capacity,
                                              bool shader_visible) {
    DescriptorHeap h;
    D3D12_DESCRIPTOR_HEAP_DESC hd{};
    hd.Type = type;
    hd.NumDescriptors = capacity;
    hd.Flags = shader_visible ? D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE : D3D12_DESCRIPTOR_HEAP_FLAG_NONE;
    if (auto r = check(d->CreateDescriptorHeap(&hd, IID_PPV_ARGS(&h.heap_)), "CreateDescriptorHeap"); !r)
        return std::unexpected(r.error());
    h.cpu0_ = h.heap_->GetCPUDescriptorHandleForHeapStart();
    if (shader_visible) h.gpu0_ = h.heap_->GetGPUDescriptorHandleForHeapStart();
    h.stride_ = d->GetDescriptorHandleIncrementSize(type);
    h.capacity_ = capacity;
    h.visible_ = shader_visible;
    h.free_.reserve(capacity);
    for (uint32_t i = capacity; i-- > 0;) h.free_.push_back(i);  // hand out low indices first
    return h;
}

Result<DescriptorHeap::Slot> DescriptorHeap::alloc() {
    std::lock_guard g(*lock_);
    if (free_.empty()) return std::unexpected(Error{E_OUTOFMEMORY, "descriptor heap is full"});
    uint32_t i = free_.back();
    free_.pop_back();
    return at(i);
}

void DescriptorHeap::free(uint32_t index) {
    std::lock_guard g(*lock_);
    if (index < capacity_) free_.push_back(index);
}

DescriptorHeap::Slot DescriptorHeap::at(uint32_t index) const {
    Slot s;
    s.index = index;
    s.cpu.ptr = cpu0_.ptr + static_cast<SIZE_T>(index) * stride_;
    if (visible_) s.gpu.ptr = gpu0_.ptr + static_cast<UINT64>(index) * stride_;
    return s;
}

// ------------------------------------------------------------------------------------- FrameRing

Result<FrameRing> FrameRing::create(ID3D12Device* d) {
    FrameRing f;
    for (auto& a : f.alloc_)
        if (auto r = check(d->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&a)),
                           "CreateCommandAllocator");
            !r)
            return std::unexpected(r.error());
    if (auto r = check(d->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, f.alloc_[0].Get(), nullptr,
                                            IID_PPV_ARGS(&f.list_)),
                       "CreateCommandList");
        !r)
        return std::unexpected(r.error());
    f.list_->Close();
    return f;
}

Result<ID3D12GraphicsCommandList*> FrameRing::begin(Device& dev) {
    if (auto r = dev.wait(fence_[slot_]); !r) return std::unexpected(r.error());
    if (auto r = check(alloc_[slot_]->Reset(), "CommandAllocator::Reset"); !r) return std::unexpected(r.error());
    if (auto r = check(list_->Reset(alloc_[slot_].Get(), nullptr), "CommandList::Reset"); !r)
        return std::unexpected(r.error());
    return list_.Get();
}

Result<> FrameRing::end(Device& dev) {
    if (auto r = check(list_->Close(), "CommandList::Close"); !r) return r;
    dev.submit(list_.Get());
    fence_[slot_] = dev.signal();
    slot_ = (slot_ + 1) % kFrames;
    return {};
}

// ------------------------------------------------------------------------------------- Swapchain

Result<Swapchain> Swapchain::create(Device& dev, HWND hwnd, uint32_t w, uint32_t h) {
    Swapchain s;
    s.w_ = w;
    s.h_ = h;
    s.tearing_ = dev.info().tearing;
    DXGI_SWAP_CHAIN_DESC1 sd{};
    sd.Width = w;
    sd.Height = h;
    sd.Format = kFormat;
    sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.BufferCount = kBuffers;
    sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    sd.Flags = s.tearing_ ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0;
    Com<IDXGISwapChain1> sc1;
    if (auto r = check(dev.factory()->CreateSwapChainForHwnd(dev.queue(), hwnd, &sd, nullptr, nullptr, &sc1),
                       "CreateSwapChainForHwnd");
        !r)
        return std::unexpected(r.error());
    dev.factory()->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER);  // SDL handles fullscreen
    if (auto r = check(sc1.As(&s.chain_), "IDXGISwapChain3"); !r) return std::unexpected(r.error());
    auto heap = DescriptorHeap::create(dev.raw(), D3D12_DESCRIPTOR_HEAP_TYPE_RTV, kBuffers, false);
    if (!heap) return std::unexpected(heap.error());
    s.rtv_ = std::move(*heap);
    if (auto r = s.acquire(dev.raw()); !r) return std::unexpected(r.error());
    return s;
}

Result<> Swapchain::acquire(ID3D12Device* d) {
    for (uint32_t i = 0; i < kBuffers; ++i) {
        if (auto r = check(chain_->GetBuffer(i, IID_PPV_ARGS(&buffers_[i].res)), "GetBuffer"); !r) return r;
        buffers_[i].state = D3D12_RESOURCE_STATE_PRESENT;
        d->CreateRenderTargetView(buffers_[i].get(), nullptr, rtv_.at(i).cpu);
        wchar_t name[32];
        std::swprintf(name, 32, L"back buffer %u", i);
        buffers_[i].res->SetName(name);
    }
    return {};
}

Result<> Swapchain::resize(Device& dev, uint32_t w, uint32_t h) {
    if (w == 0 || h == 0 || (w == w_ && h == h_)) return {};
    if (auto r = dev.wait_idle(); !r) return r;
    for (auto& b : buffers_) b.res.Reset();
    if (auto r = check(chain_->ResizeBuffers(kBuffers, w, h, kFormat, tearing_ ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0),
                       "ResizeBuffers");
        !r)
        return r;
    w_ = w;
    h_ = h;
    return acquire(dev.raw());
}

Result<> Swapchain::present(bool vsync) {
    ZoneScopedN("Present");
    UINT flags = (!vsync && tearing_) ? DXGI_PRESENT_ALLOW_TEARING : 0;
    return check(chain_->Present(vsync ? 1 : 0, flags), "Present");
}

// -------------------------------------------------------------------------------------- GpuTimer

Result<GpuTimer> GpuTimer::create(Device& dev) {
    GpuTimer t;
    t.freq_ = std::max<uint64_t>(dev.timestamp_frequency(), 1);
    t.open_.fill(-1);
    D3D12_QUERY_HEAP_DESC qd{};
    qd.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP;
    qd.Count = FrameRing::kFrames * kSpans * 2;
    if (auto r = check(dev.raw()->CreateQueryHeap(&qd, IID_PPV_ARGS(&t.heap_)), "CreateQueryHeap"); !r)
        return std::unexpected(r.error());
    auto rb = dev.buffer(qd.Count * sizeof(uint64_t), D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST,
                         D3D12_RESOURCE_FLAG_NONE, L"timestamps readback");
    if (!rb) return std::unexpected(rb.error());
    t.readback_ = std::move(*rb);
    return t;
}

void GpuTimer::begin(ID3D12GraphicsCommandList* cl, uint32_t slot, const char* name) {
    if (count_[slot] >= kSpans || open_[slot] >= 0) return;  // full, or a span is open (spans do not nest)
    uint32_t i = count_[slot]++;
    names_[slot][i] = name;
    open_[slot] = static_cast<int>(i);
    cl->EndQuery(heap_.Get(), D3D12_QUERY_TYPE_TIMESTAMP, (slot * kSpans + i) * 2);
}

void GpuTimer::end(ID3D12GraphicsCommandList* cl, uint32_t slot) {
    if (open_[slot] < 0) return;
    cl->EndQuery(heap_.Get(), D3D12_QUERY_TYPE_TIMESTAMP, (slot * kSpans + open_[slot]) * 2 + 1);
    open_[slot] = -1;
}

void GpuTimer::resolve(ID3D12GraphicsCommandList* cl, uint32_t slot) {
    if (count_[slot] == 0) return;
    cl->ResolveQueryData(heap_.Get(), D3D12_QUERY_TYPE_TIMESTAMP, slot * kSpans * 2, count_[slot] * 2,
                         readback_.get(), slot * kSpans * 2 * sizeof(uint64_t));
}

void GpuTimer::collect(uint32_t slot) {
    last_.clear();
    uint32_t n = count_[slot];
    if (n > 0) {
        D3D12_RANGE range{slot * kSpans * 2 * sizeof(uint64_t), (slot * kSpans + n) * 2 * sizeof(uint64_t)};
        void* p = nullptr;
        if (SUCCEEDED(readback_.res->Map(0, &range, &p))) {
            const uint64_t* ts = static_cast<const uint64_t*>(p) + slot * kSpans * 2;
            for (uint32_t i = 0; i < n; ++i) {
                double ms = ts[2 * i + 1] >= ts[2 * i] ? double(ts[2 * i + 1] - ts[2 * i]) * 1000.0 / double(freq_) : 0.0;
                last_.push_back({names_[slot][i], ms});
            }
            D3D12_RANGE none{0, 0};
            readback_.res->Unmap(0, &none);
        }
    }
    count_[slot] = 0;
    open_[slot] = -1;
}

double GpuTimer::total_ms() const {
    double t = 0;
    for (auto& s : last_) t += s.ms;
    return t;
}

// ---------------------------------------------------------------------------------------- Marker

// PIX reads events recorded with metadata 0 as UTF-16 strings, as RenderDoc does; this avoids a
// dependency on WinPixEventRuntime for plain named regions.
Marker::Marker(ID3D12GraphicsCommandList* cl, const wchar_t* name) : cl_(cl) {
    cl_->BeginEvent(0, name, static_cast<UINT>((wcslen(name) + 1) * sizeof(wchar_t)));
}
Marker::~Marker() { cl_->EndEvent(); }

}  // namespace gpu
