// How busy the GPU is with this process, from Windows' "GPU Engine" performance counters (what Task
// Manager shows): each engine type's utilisation summed over this process's instances, and the
// busiest type taken. Not every system has the counters (WARP, some drivers, older Windows): then
// `available()` is false and the report says so.
#pragma once

#include <memory>
#include <optional>

namespace app {

class GpuUsage {
public:
    GpuUsage();
    ~GpuUsage();
    GpuUsage(const GpuUsage&) = delete;
    GpuUsage& operator=(const GpuUsage&) = delete;

    bool available() const;
    /// Percent since the previous call (the counters are rates: the first call gives nothing).
    /// Call at most a few times a second.
    std::optional<double> sample();

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace app
