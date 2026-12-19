#include "core/metrics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#include <unistd.h>
#include <fstream>
#endif

namespace core {

Series::Summary Series::summary() const {
    Summary s;
    if (v_.empty()) return s;
    std::vector<double> v(v_);
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    // Nearest rank: the smallest value with at least p of the samples at or below it.
    auto rank = [&](double p) { return v[std::min(n - 1, size_t(std::max(1.0, std::ceil(p * double(n)))) - 1)]; };
    double sum = 0;
    for (double x : v) sum += x;
    const size_t worst = std::max<size_t>(1, n / 100);
    double wsum = 0;
    for (size_t i = n - worst; i < n; ++i) wsum += v[i];
    s.count = n;
    s.mean = sum / double(n);
    s.min = v.front();
    s.max = v.back();
    s.p50 = rank(0.50);
    s.p99 = rank(0.99);
    s.worst_1pct = wsum / double(worst);
    return s;
}

namespace {

double now_s() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

struct Cpu {
    double user = 0, kernel = 0;
};

#ifdef _WIN32
double filetime_s(const FILETIME& f) { return double((uint64_t(f.dwHighDateTime) << 32) | f.dwLowDateTime) * 1e-7; }
Cpu cpu_now() {
    FILETIME c, e, k, u;
    if (!GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u)) return {};
    return {filetime_s(u), filetime_s(k)};
}
#else
Cpu cpu_now() {
    rusage r{};
    if (getrusage(RUSAGE_SELF, &r) != 0) return {};
    auto tv = [](const timeval& t) { return double(t.tv_sec) + double(t.tv_usec) * 1e-6; };
    return {tv(r.ru_utime), tv(r.ru_stime)};
}
#endif

}  // namespace

ProcessSampler::ProcessSampler() { restart(); }

void ProcessSampler::restart() {
    wall0_ = now_s();
    const Cpu c = cpu_now();
    user0_ = c.user;
    kernel0_ = c.kernel;
}

ProcessUsage ProcessSampler::sample() const {
    ProcessUsage u;
    u.wall_s = now_s() - wall0_;
    const Cpu c = cpu_now();
    u.user_s = c.user - user0_;
    u.kernel_s = c.kernel - kernel0_;
    u.cores = std::max(1u, std::thread::hardware_concurrency());
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS pm{};
    pm.cb = sizeof(pm);
    if (K32GetProcessMemoryInfo(GetCurrentProcess(), &pm, sizeof(pm))) {
        u.working_set = pm.WorkingSetSize;
        u.peak_working_set = pm.PeakWorkingSetSize;
    }
#else
    // VmRSS and VmHWM, in kB.
    std::ifstream f("/proc/self/status");
    std::string key;
    while (f >> key) {
        uint64_t kb = 0;
        if (key == "VmRSS:" && f >> kb) u.working_set = kb * 1024;
        else if (key == "VmHWM:" && f >> kb) u.peak_working_set = kb * 1024;
        f.ignore(1 << 20, '\n');
    }
#endif
    return u;
}

std::string json_summary(const std::string& name, const Series::Summary& s, int d) {
    return std::format(R"("{}": {{"count": {}, "mean": {:.{}f}, "min": {:.{}f}, "p50": {:.{}f}, "p99": {:.{}f}, "max": {:.{}f}, "worst_1pct": {:.{}f}}})",
                       name, s.count, s.mean, d, s.min, d, s.p50, d, s.p99, d, s.max, d, s.worst_1pct, d);
}

}  // namespace core
