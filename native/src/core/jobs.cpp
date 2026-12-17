#include "core/jobs.hpp"

namespace core {

Jobs::Jobs(uint32_t threads) {
    for (uint32_t t = 1; t < std::max(1u, threads); ++t) workers_.emplace_back([this] { work(); });
}

Jobs::~Jobs() {
    {
        std::lock_guard l(m_);
        stop_ = true;
    }
    start_.notify_all();
    workers_.clear();  // joins
}

void Jobs::drain() {
    for (uint32_t i; (i = next_.fetch_add(1, std::memory_order_relaxed)) < n_;) (*f_)(i);
}

void Jobs::work() {
    uint64_t seen = 0;
    for (;;) {
        {
            std::unique_lock l(m_);
            start_.wait(l, [&] { return stop_ || generation_ != seen; });
            if (stop_) return;
            seen = generation_;
        }
        drain();
        {
            std::lock_guard l(m_);
            if (++finished_ == workers_.size()) done_.notify_one();
        }
    }
}

void Jobs::parallel_for(uint32_t n, const std::function<void(uint32_t)>& f) {
    if (n == 0) return;
    if (workers_.empty() || n == 1) {
        for (uint32_t i = 0; i < n; ++i) f(i);
        return;
    }
    {
        std::lock_guard l(m_);
        f_ = &f;
        n_ = n;
        next_.store(0, std::memory_order_relaxed);
        finished_ = 0;
        ++generation_;
    }
    start_.notify_all();
    drain();
    std::unique_lock l(m_);
    // Every worker takes part in every loop (finding nothing left if it wakes late), so no worker
    // can still be in this loop when the next one changes f_ and n_.
    done_.wait(l, [&] { return finished_ == workers_.size(); });
    f_ = nullptr;
}

}  // namespace core
