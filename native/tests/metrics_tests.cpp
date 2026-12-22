// core::Series and core::ProcessSampler (src/core/metrics.hpp).
#include "core/metrics.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

static int fails = 0;
#define CHECK(c)                                                    \
    do {                                                            \
        if (!(c)) {                                                 \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
            ++fails;                                                \
        }                                                           \
    } while (0)

static bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

int main() {
    {
        core::Series s;
        auto e = s.summary();
        CHECK(e.count == 0 && e.mean == 0 && e.p99 == 0);
    }
    {
        // 1..200 shuffled: nearest-rank p50 = 100, p99 = 198, slowest 1 % = {199, 200}.
        core::Series s;
        for (int i = 0; i < 200; ++i) s.add(double((i * 37) % 200 + 1));
        auto m = s.summary();
        CHECK(m.count == 200);
        CHECK(near(m.mean, 100.5));
        CHECK(near(m.min, 1) && near(m.max, 200));
        CHECK(near(m.p50, 100));
        CHECK(near(m.p99, 198));
        CHECK(near(m.worst_1pct, 199.5));
        std::printf("series: mean %.2f p50 %.0f p99 %.0f worst1%% %.1f\n", m.mean, m.p50, m.p99, m.worst_1pct);
    }
    {
        // Fewer than 100 samples: the slowest 1 % is the single slowest.
        core::Series s;
        for (double v : {16.6, 16.7, 33.4, 16.5}) s.add(v);
        auto m = s.summary();
        CHECK(near(m.worst_1pct, 33.4));
        CHECK(near(m.p99, 33.4));
        CHECK(near(m.p50, 16.6));
        CHECK(near(core::fps_of(20.0), 50.0));
        CHECK(core::fps_of(0) == 0);
    }
    {
        core::ProcessSampler ps;
        // Busy for 0.2 s of wall time: CPU time follows.
        const auto t0 = std::chrono::steady_clock::now();
        volatile double x = 0;
        while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(200)) x = x + std::sqrt(x + 1.0);
        // 96 MB touched: resident memory and its peak include it.
        const auto before = ps.sample();
        std::vector<char> big(96u << 20);
        for (size_t i = 0; i < big.size(); i += 4096) big[i] = char(i);
        const auto after = ps.sample();
        std::printf("process: wall %.3f s, cpu %.3f s (%.1f %% of %u cores), rss %.1f -> %.1f MB, peak %.1f MB\n",
                    after.wall_s, after.user_s + after.kernel_s, after.cpu_percent(), after.cores,
                    before.working_set / 1048576.0, after.working_set / 1048576.0, after.peak_working_set / 1048576.0);
        CHECK(after.wall_s >= 0.2);
        CHECK(after.user_s + after.kernel_s > 0.1);
        CHECK(after.cpu_percent() > 0 && after.cpu_percent() <= 100.0 * 1.05);
        CHECK(after.working_set >= before.working_set + (80u << 20));
        CHECK(after.peak_working_set >= after.working_set);
        ps.restart();
        CHECK(ps.sample().wall_s < 0.1);
        (void)big[12345];
    }
    {
        core::Series s;
        s.add(1.5);
        const auto j = core::json_summary("frame_ms", s.summary(), 2);
        CHECK(j == R"("frame_ms": {"count": 1, "mean": 1.50, "min": 1.50, "p50": 1.50, "p99": 1.50, "max": 1.50, "worst_1pct": 1.50})");
    }
    std::printf(fails ? "metrics: %d FAILED\n" : "metrics: all passed\n", fails);
    return fails ? 1 : 0;
}
