// The native application (Phase 2 foundation): an SDL3 window, Direct3D 12, the diagnostic world
// running the existing Rust libraries, a compute-shader view of it, and a Dear ImGui overlay.
#pragma once

#include "app/diag_world.hpp"
#include "app/options.hpp"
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
    gpu::Result<> frame(double dt);
    void overlay();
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

    std::optional<DiagWorld> world_;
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
        uint32_t grain_pixels = 0, terrain_pixels = 0, background_pixels = 0;
    } capture_;
};

}  // namespace app
