// Run measurements (docs/NATIVE_ENGINE_AUDIT.md, section 11.2): summaries of per-frame samples, and
// what the process itself uses (CPU time, RAM). Portable: Windows uses GetProcessTimes and
// GetProcessMemoryInfo, other systems getrusage and /proc. Nothing here touches the simulation.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace core {

/// Samples of one quantity (a frame time, a pass time) over a run.
class Series {
public:
    void add(double v) { v_.push_back(v); }
    void clear() { v_.clear(); }
    size_t count() const { return v_.size(); }
    std::span<const double> values() const { return v_; }

    struct Summary {
        size_t count = 0;
        double mean = 0, min = 0, p50 = 0, p99 = 0, max = 0;
        /// Mean of the slowest 1 % of samples (at least one): "1 % low" when the samples are frame times.
        double worst_1pct = 0;
    };
    /// Percentiles by nearest rank on a sorted copy. Empty: all zeros.
    Summary summary() const;

private:
    std::vector<double> v_;
};

/// Frames per second from frame times in milliseconds (0 for a non-positive time).
inline double fps_of(double ms) { return ms > 0 ? 1000.0 / ms : 0.0; }

/// What the process has used so far.
struct ProcessUsage {
    double wall_s = 0;               // since the sampler started
    double user_s = 0, kernel_s = 0; // CPU time of all the process's threads, since the sampler started
    uint32_t cores = 1;              // logical processors
    uint64_t working_set = 0;        // resident memory now (bytes)
    uint64_t peak_working_set = 0;   // the most resident memory so far (bytes; whole process life)
    /// CPU time over wall time, as a share of the whole machine (100 = every core busy).
    double cpu_percent() const { return wall_s > 0 ? 100.0 * (user_s + kernel_s) / (wall_s * cores) : 0.0; }
};

class ProcessSampler {
public:
    ProcessSampler();  // starts the clock
    /// Restarts the clock and the CPU times from now (after loading, after a warm-up).
    void restart();
    ProcessUsage sample() const;

private:
    double wall0_ = 0, user0_ = 0, kernel0_ = 0;
};

/// "name": {"count": .., "mean": .., ...} for a JSON report.
std::string json_summary(const std::string& name, const Series::Summary& s, int decimals = 4);

}  // namespace core
