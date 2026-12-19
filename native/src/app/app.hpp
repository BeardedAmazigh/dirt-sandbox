// The native application: an SDL3 window, Direct3D 12, the game's simulation in one loop (Phase 4.4:
// sim::World with its GPU half, driven by a scripted stand-in for the machines), a compute-shader view
// of it, and a Dear ImGui overlay. --diag runs the Phase 2 diagnostic scene instead.
#pragma once

#include "app/diag_world.hpp"
#include "app/options.hpp"
#include "core/jobs.hpp"
#include "gpu/grains_gpu.hpp"
#include "gpu/world_gpu.hpp"
#include "sim/riverbank_demo.hpp"
#include "gpu/d3d12.hpp"
#include "gpu/pipelines.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

struct SDL_Window;

namespace app {

class App {
public:
    /// Creates the window, the device and everything else; the error is a sentence for the user.
    static std::expected<std::unique_ptr<App>, std::string> create(const Options& o);
    /// Runs until the window closes (or the smoke frames are done); returns the process exit code.
    int run();
    ~App();

private:
    App() = default;
    std::expected<void, std::string> init(const Options& o);
    gpu::Result<> create_scene_texture(uint32_t w, uint32_t h);
    std::expected<void, std::string> init_world();
    gpu::Result<> frame(double dt);
    gpu::Result<> diag_view(ID3D12GraphicsCommandList* cl, uint32_t slot);
    gpu::Result<> world_view(ID3D12GraphicsCommandList* cl, uint32_t slot, const std::optional<std::array<int, 4>>& surface, double dt);
    void overlay();
    void world_overlay();
    void smoke_checks();
    gpu::Result<> capture_check();
    void write_report(int exit_code);

    Options opt_;
    SDL_Window* window_ = nullptr;
    bool imgui_ = false;

    std::optional<gpu::Device> dev_;
    std::optional<gpu::FrameRing> ring_;
    std::optional<gpu::Swapchain> swap_;
    std::optional<gpu::DescriptorHeap> srv_;  // shader-visible: scene UAV, scene SRV, ImGui's textures
    std::optional<gpu::GpuTimer> timer_;
    gpu::Pipeline diag_, grains_, blit_;
    gpu::Resource scene_;
    gpu::DescriptorHeap::Slot scene_uav_, scene_srv_;
    // Upload heap, persistently mapped, one region per frame in flight: the CPU writes, the GPU reads.
    gpu::Resource heights_, bodies_, grains_buf_;
    float* bodies_map_ = nullptr;
    float* grains_map_ = nullptr;

    std::optional<DiagWorld> world_;  // --diag only

    // The game's world (Phase 4.4).
    std::unique_ptr<core::Jobs> jobs_;
    std::unique_ptr<sim::World> sim_;
    std::unique_ptr<gpu::WorldGpu> wgpu_;
    gpu::GpuGrains* gpu_grains_ = nullptr;  // owned by the world's grains, when on the GPU
    sim::RiverbankDemo demo_;
    gpu::Pipeline view_, view_grains_;
    gpu::Resource view_grains_buf_;  // upload: the grains' positions, a region per frame in flight
    float* view_grains_map_ = nullptr;
    uint32_t view_count_ = 0;        // grains drawn this frame
    double sim_ms_ = 0;              // smoothed
    std::string versions_;

    // Timing and state.
    double accumulator_ = 0;
    uint64_t frames_ = 0, steps_ = 0;
    double frame_ms_ = 0, cpu_frame_ms_ = 0, world_ms_ = 0;  // smoothed
    double gpu_ms_ = 0;
    bool show_overlay_ = true, quit_ = false;
    std::vector<std::string> failures_;  // smoke checks that failed
    struct Capture {
        bool done = false;
        uint32_t grain_pixels = 0, terrain_pixels = 0, background_pixels = 0, water_pixels = 0;
    } capture_;
};

}  // namespace app
