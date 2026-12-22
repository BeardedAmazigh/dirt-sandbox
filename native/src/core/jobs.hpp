// A fixed pool of worker threads for data-parallel loops: `jobs.parallel_for(n, f)` runs f(0..n-1)
// over the pool and the calling thread, and returns when all are done. Items are claimed one at a
// time from an atomic counter, so uneven items balance. Not reentrant: one loop at a time.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace core {

class Jobs {
public:
    /// threads = total threads working a loop, the caller included (1: no workers, runs inline).
    explicit Jobs(uint32_t threads = std::max(1u, std::thread::hardware_concurrency()));
    ~Jobs();
    Jobs(const Jobs&) = delete;
    Jobs& operator=(const Jobs&) = delete;

    uint32_t threads() const { return uint32_t(workers_.size()) + 1; }
    void parallel_for(uint32_t n, const std::function<void(uint32_t)>& f);

private:
    void work();
    void drain();
    std::vector<std::jthread> workers_;
    std::mutex m_;
    std::condition_variable start_, done_;
    const std::function<void(uint32_t)>* f_ = nullptr;
    uint32_t n_ = 0;
    std::atomic<uint32_t> next_{0};
    size_t finished_ = 0;
    uint64_t generation_ = 0;
    bool stop_ = false;
};

}  // namespace core
