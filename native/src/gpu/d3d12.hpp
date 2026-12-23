// The Direct3D 12 layer: a thin set of classes over the API, not an abstraction that hides it.
// Later phases (GPU slumping, GPU water) need explicit control of barriers, queues, timestamps and
// PIX markers, so these classes keep the D3D12 objects reachable (`raw()`, public members).
//
// Ownership: every object is held by Microsoft::WRL::ComPtr. Errors: functions that can fail return
// gpu::Result (std::expected) carrying the HRESULT and what was being done; nothing throws.
// Threads: each FrameRing belongs to one thread. The Device may be used from several at once (while the game
// loads, the loader makes resources and submits uploads on a ring of its own as the render thread draws the
// loading screen): its fence values are handed out under a lock, and each wait has its own event. So may a
// DescriptorHeap be, for alloc() and free().
#pragma once

#include "gpu/requirements.hpp"

#include <d3d12.h>
#include <d3d12sdklayers.h>
#include <dxgi1_6.h>
#include <wrl/client.h>

#include <array>
#include <cstdint>
#include <expected>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace gpu {

template <class T>
using Com = Microsoft::WRL::ComPtr<T>;

struct Error {
    HRESULT hr = E_FAIL;
    std::string what;
};
template <class T = void>
using Result = std::expected<T, Error>;
std::string describe(const Error& e);

/// Fails with `what` when `hr` is a failure.
inline Result<> check(HRESULT hr, std::string_view what) {
    if (SUCCEEDED(hr)) return {};
    return std::unexpected(Error{hr, std::string(what)});
}

struct DeviceDesc {
    bool warp = false;   // the software rasteriser (CI, machines without a D3D12 GPU)
    bool debug = false;  // the debug layer, and break on errors under a debugger
    int adapter = -1;    // --adapter N: that adapter of list_adapters(); -1: the first high-performance one that qualifies
};

struct AdapterInfo {
    std::string name;
    uint32_t vendor_id = 0, device_id = 0;
    uint64_t dedicated_vram = 0, shared_memory = 0;
    bool software = false;
    D3D_FEATURE_LEVEL feature_level = D3D_FEATURE_LEVEL_12_0;
    D3D_SHADER_MODEL shader_model = D3D_SHADER_MODEL_6_0;
    D3D12_RESOURCE_BINDING_TIER binding_tier = D3D12_RESOURCE_BINDING_TIER_1;
    bool wave_ops = false;
    uint32_t wave_lanes_min = 0, wave_lanes_max = 0;
    bool tearing = false;  // DXGI can present with tearing (variable refresh, uncapped)
    bool uma = false;      // memory shared with the processor (integrated graphics)
    uint64_t budget = 0;   // video memory the system lets the game use, at start
};

/// An adapter as the system lists it (high-performance first: the order --adapter N counts in), with what it can
/// do, for --gpu-info and the choice of adapter. The feature fields are filled in only when a 12_0 device could be
/// made on it (`device`).
struct AdapterEntry {
    AdapterInfo info;
    bool device = false;
};
std::vector<AdapterEntry> list_adapters();
/// The adapter in the terms of gpu/requirements.hpp, to check it.
req::Caps caps_of(const AdapterInfo& in, bool device);

struct MemoryInfo {
    uint64_t local_budget = 0, local_usage = 0;  // video memory (dedicated on discrete GPUs)
    uint64_t shared_budget = 0, shared_usage = 0;
};

/// A resource with the state the CPU-side code last moved it to (legacy barriers).
struct Resource {
    Com<ID3D12Resource> res;
    D3D12_RESOURCE_STATES state = D3D12_RESOURCE_STATE_COMMON;
    ID3D12Resource* get() const { return res.Get(); }
    /// Records a transition if the state changes.
    void transition(ID3D12GraphicsCommandList* cl, D3D12_RESOURCE_STATES to);
};

/// The device, its direct queue and a fence on it.
class Device {
public:
    static Result<Device> create(const DeviceDesc& d);

    ID3D12Device* raw() const { return device_.Get(); }
    ID3D12CommandQueue* queue() const { return queue_.Get(); }
    IDXGIFactory6* factory() const { return factory_.Get(); }
    const AdapterInfo& info() const { return info_; }
    MemoryInfo memory() const;
    /// Ticks per second of the direct queue's timestamps.
    uint64_t timestamp_frequency() const { return ts_freq_; }

    /// Signals the fence on the queue and returns the value; `wait` blocks the CPU until it passes.
    uint64_t signal();
    /// Waits for the fence to reach `value`; fails after `timeout_ms` (a long single submission, such as a
    /// benchmark on the software GPU, may need more than the default).
    Result<> wait(uint64_t value, uint32_t timeout_ms = 10000);
    Result<> wait_idle(uint32_t timeout_ms = 10000) { return wait(signal(), timeout_ms); }
    uint64_t completed() const { return fence_->GetCompletedValue(); }
    /// Executes one command list (closed by the caller).
    void submit(ID3D12CommandList* cl);
    /// The reason a removed device was removed (S_OK while it is fine).
    HRESULT removed_reason() const { return device_->GetDeviceRemovedReason(); }

    Result<Resource> buffer(uint64_t bytes, D3D12_HEAP_TYPE heap, D3D12_RESOURCE_STATES state,
                            D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE, std::wstring_view name = {});
    Result<Resource> texture2d(uint32_t w, uint32_t h, DXGI_FORMAT f, D3D12_RESOURCE_FLAGS flags,
                               D3D12_RESOURCE_STATES state, std::wstring_view name = {});

    Device(Device&& o) noexcept;
    Device& operator=(Device&& o) = delete;
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;
    ~Device();

private:
    Device() = default;
    Com<IDXGIFactory6> factory_;
    Com<IDXGIAdapter3> adapter_;
    Com<ID3D12Device> device_;
    Com<ID3D12CommandQueue> queue_;
    Com<ID3D12Fence> fence_;
    std::unique_ptr<std::mutex> lock_ = std::make_unique<std::mutex>();  // next_ and the signals, in order
    uint64_t next_ = 0;
    uint64_t ts_freq_ = 0;
    AdapterInfo info_;
};

/// A descriptor heap with a free list. Shader-visible for CBV/SRV/UAV, CPU-only for RTVs.
class DescriptorHeap {
public:
    static Result<DescriptorHeap> create(ID3D12Device* d, D3D12_DESCRIPTOR_HEAP_TYPE type, uint32_t capacity,
                                         bool shader_visible);
    struct Slot {
        uint32_t index = UINT32_MAX;
        D3D12_CPU_DESCRIPTOR_HANDLE cpu{};
        D3D12_GPU_DESCRIPTOR_HANDLE gpu{};
    };
    Result<Slot> alloc();
    void free(uint32_t index);
    Slot at(uint32_t index) const;
    ID3D12DescriptorHeap* raw() const { return heap_.Get(); }
    uint32_t used() const {
        std::lock_guard g(*lock_);
        return capacity_ - static_cast<uint32_t>(free_.size());
    }

private:
    Com<ID3D12DescriptorHeap> heap_;
    D3D12_CPU_DESCRIPTOR_HANDLE cpu0_{};
    D3D12_GPU_DESCRIPTOR_HANDLE gpu0_{};
    uint32_t stride_ = 0, capacity_ = 0;
    bool visible_ = false;
    std::vector<uint32_t> free_;
    std::unique_ptr<std::mutex> lock_ = std::make_unique<std::mutex>();
};

/// Command allocators for frames in flight, and one command list recorded per frame.
class FrameRing {
public:
    static constexpr uint32_t kFrames = 2;
    static Result<FrameRing> create(ID3D12Device* d);
    /// Waits until the GPU is done with this slot's previous frame, then resets and opens the list.
    Result<ID3D12GraphicsCommandList*> begin(Device& dev);
    /// Closes and submits the list, and remembers the fence value of this slot.
    Result<> end(Device& dev);
    uint32_t slot() const { return slot_; }
    ID3D12GraphicsCommandList* list() const { return list_.Get(); }

private:
    std::array<Com<ID3D12CommandAllocator>, kFrames> alloc_;
    std::array<uint64_t, kFrames> fence_{};
    Com<ID3D12GraphicsCommandList> list_;
    uint32_t slot_ = 0;
};

/// A flip-model swap chain for a window, with an RTV per back buffer.
class Swapchain {
public:
    static constexpr uint32_t kBuffers = 3;
    static constexpr DXGI_FORMAT kFormat = DXGI_FORMAT_R8G8B8A8_UNORM;
    static Result<Swapchain> create(Device& dev, HWND hwnd, uint32_t w, uint32_t h);
    /// Waits for the GPU, then resizes the buffers (call on window resize).
    Result<> resize(Device& dev, uint32_t w, uint32_t h);
    /// vsync = false presents immediately (with tearing when the system allows it).
    Result<> present(bool vsync);
    uint32_t index() const { return chain_->GetCurrentBackBufferIndex(); }
    Resource& back() { return buffers_[index()]; }
    D3D12_CPU_DESCRIPTOR_HANDLE rtv() const { return rtv_.at(index()).cpu; }
    uint32_t width() const { return w_; }
    uint32_t height() const { return h_; }

private:
    Result<> acquire(ID3D12Device* d);
    Com<IDXGISwapChain3> chain_;
    std::array<Resource, kBuffers> buffers_;
    DescriptorHeap rtv_;
    uint32_t w_ = 0, h_ = 0;
    bool tearing_ = false;
};

/// GPU timestamps of named spans in a frame. Results arrive kFrames frames later (no stall).
class GpuTimer {
public:
    static constexpr uint32_t kSpans = 16;
    static Result<GpuTimer> create(Device& dev);
    /// Starts a span (name must be a string literal or outlive the timer).
    void begin(ID3D12GraphicsCommandList* cl, uint32_t slot, const char* name);
    void end(ID3D12GraphicsCommandList* cl, uint32_t slot);
    /// Resolves this slot's queries into its readback buffer (record last in the frame).
    void resolve(ID3D12GraphicsCommandList* cl, uint32_t slot);
    /// Reads the slot's previous results (call after FrameRing::begin waited for that slot).
    void collect(uint32_t slot);
    struct Span {
        const char* name;
        double ms;
    };
    std::span<const Span> last() const { return last_; }
    double total_ms() const;

private:
    Com<ID3D12QueryHeap> heap_;
    Resource readback_;
    uint64_t freq_ = 1;
    std::array<std::array<const char*, kSpans>, FrameRing::kFrames> names_{};
    std::array<uint32_t, FrameRing::kFrames> count_{};
    std::array<int, FrameRing::kFrames> open_{};
    std::vector<Span> last_;
};

/// A PIX / RenderDoc event around commands: `Marker m(cl, L"Diagnostic view");`
class Marker {
public:
    Marker(ID3D12GraphicsCommandList* cl, const wchar_t* name);
    ~Marker();
    Marker(const Marker&) = delete;
    Marker& operator=(const Marker&) = delete;

private:
    ID3D12GraphicsCommandList* cl_;
};

std::string narrow(std::wstring_view w);

}  // namespace gpu
