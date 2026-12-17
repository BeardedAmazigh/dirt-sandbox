// The soil grains' solver on the GPU (shaders/grains.hlsl): the browser's GpuGrains
// (src/gpu/grainsGpu.ts), as a sim::GrainBackend for the game side (sim::GranularSim).
//
// As in the browser:
//   - each step sends the game's edits to the grain list, the buckets' and beds' records per substep,
//     the beds' heaps and the ground that changed (only the changed cells: the browser re-sends whole
//     rows of the rectangle, which hold the same values elsewhere);
//   - the GPU runs the whole solver; positions and velocities come back asynchronously, a step or two
//     late, and the game side replays its edits since the step the copy shows;
//   - at most MAX_BEHIND steps are queued; past that step() returns -1 and the game's next step
//     carries the time.
// Differences:
//   - each step records and submits its own command list on the device's queue (the browser submits
//     its own command buffer too). Step 4.4 decides whether the frame's list carries it instead;
//   - a read-back is collected when take_snapshot() finds its step finished (the browser's mapAsync
//     resolving), never waiting;
//   - the browser needs a free staging buffer to read a step back and skips the read-back otherwise;
//     here each of the six slots has its own, and a slot is only reused once its step is collected,
//     so every step is read back.
#pragma once

#include "gpu/d3d12.hpp"
#include "gpu/pipelines.hpp"
#include "sim/grain_backend.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace gpu {

class GpuGrains final : public sim::GrainBackend {
public:
    static constexpr uint32_t kSlots = 6;  // the browser's STAGING
    static constexpr uint32_t kHash = 1u << 16;

    /// Uploads the whole ground once (and waits for it).
    static Result<std::unique_ptr<GpuGrains>> create(Device& d, const sim::GrainParams& p, sim::GrainGround ground);
    ~GpuGrains() override;

    uint32_t max() const override { return prm_.max; }
    bool busy() const override;
    bool lost() const override;
    void set_shapes(std::span<const float> data) override;
    int64_t step(const sim::StepInput& in) override;
    std::optional<sim::Snapshot> take_snapshot() override;

    /// Waits until every step sent has finished and its read-back is collected (tests, switching solvers).
    Result<> idle(uint32_t timeout_ms = 60000);
    /// Sets the first n grains' positions (w: age) and velocities (n x 4 floats each), before the next
    /// step's edits (tests: start from another solver's state).
    void load_state(std::span<const float> x, std::span<const float> v);

    /// Steps refused because the GPU was too far behind.
    uint64_t dropped() const { return dropped_; }
    /// Why the solver stopped (empty while it works).
    const std::string& error() const { return error_; }
    uint64_t bytes() const { return bytes_; }

private:
    struct Slot {
        Com<ID3D12CommandAllocator> alloc;
        Resource upload, readback;
        void* up_map = nullptr;
        const float* rb_map = nullptr;
        uint64_t up_cap = 0, fence = 0;
        int64_t seq = 0;
        uint32_t n = 0;
        bool pending = false, read = false;
    };
    GpuGrains() = default;
    void poll();
    Result<> grow_upload(Slot& s, uint64_t bytes);
    Result<> record(Slot& s, const sim::StepInput& in);
    void retire(Resource&& r);

    Device* d_ = nullptr;
    sim::GrainParams prm_{};
    sim::GrainGround g_;
    uint32_t v_ = 0;
    Com<ID3D12RootSignature> root_;
    Pipeline edits_, clear_, predict_, scan_, scatter_, contacts_, boundary_, finish_;
    Resource s_, i_, c_, f_, dbuf_, h_;
    uint64_t d_cap_ = 0;
    Com<ID3D12GraphicsCommandList> list_;
    std::array<Slot, kSlots> slots_;
    std::vector<std::pair<Resource, uint64_t>> retired_;  // freed once the GPU is past the fence
    std::vector<float> shapes_;                            // waiting for the next step
    bool shapes_pending_ = false;
    std::vector<float> state_x_, state_v_;                 // load_state, waiting for the next step
    int64_t seq_ = 0, newest_ = 0;
    uint64_t last_fence_ = 0, dropped_ = 0, bytes_ = 0;
    std::optional<sim::Snapshot> snap_;
    std::string error_;
};

}  // namespace gpu
