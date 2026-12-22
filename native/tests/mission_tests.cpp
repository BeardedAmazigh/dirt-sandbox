// The first mission's rules (src/app/mission.hpp, docs/NATIVE_MISSION.md M3) on the highland map, with water laid
// by hand: the lake alone, then a canal of water along the suggested route, part way, all the way, then cut.
#include <cstdio>
#include <string>

#include "app/mission.hpp"

namespace {
int checks = 0, failures = 0;
void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what.c_str());
}
constexpr int C = mission::kC;
double ccx(int a) { return (a + 0.5) * 0.5 - 256; }

// Water 0.3 m deep within 1.5 m of the route's first `upto` points (and the segments between them).
void canal(std::vector<float>& d, const mission::Mission& m, size_t upto, float depth = 0.3f) {
    const auto& r = m.route();
    for (size_t k = 0; k + 1 < upto && k + 1 < r.size(); ++k) {
        const auto [x0, z0] = r[k];
        const auto [x1, z1] = r[k + 1];
        const double L = std::max(1e-6, std::hypot(x1 - x0, z1 - z0));
        for (int b = std::max(0, int((std::min(z0, z1) + 254) * 2)); b < std::min(C, int((std::max(z0, z1) + 258) * 2)); ++b)
            for (int a = std::max(0, int((std::min(x0, x1) + 254) * 2)); a < std::min(C, int((std::max(x0, x1) + 258) * 2)); ++a) {
                const double px = ccx(a) - x0, pz = ccx(b) - z0;
                const double t = std::clamp((px * (x1 - x0) + pz * (z1 - z0)) / (L * L), 0.0, 1.0);
                if (std::hypot(px - t * (x1 - x0), pz - t * (z1 - z0)) < 1.5) d[size_t(b) * C + size_t(a)] = depth;
            }
    }
}
}  // namespace

int main() {
    mapgen::use_highland(true);
    mission::Mission m;
    const auto& r = m.route();
    std::printf("lake level %.2f m, river top %.2f m; suggested route %zu points from (%.0f, %.0f) to (%.0f, %.0f)\n", m.lake_level(),
                m.river_top(), r.size(), r.empty() ? 0 : r.front().first, r.empty() ? 0 : r.front().second, m.target().first, m.target().second);
    check(r.size() > 20, "there is a suggested route");

    // The starting water: the lake to its level, the river 1 m deep.
    std::vector<float> lake(size_t(C) * C, 0.f);
    for (int b = 0; b < C; ++b)
        for (int a = 0; a < C; ++a) {
            const double x = ccx(a), z = ccx(b);
            const auto L = mapgen::lake_at(x, z);
            if (L.d < 1.2) lake[size_t(b) * C + size_t(a)] = float(std::max(0.0, L.level - mapgen::surface_at(x, z)));
            const auto rv = mapgen::river_at(x, z);
            if (std::fabs(rv.sd) < rv.half_w) lake[size_t(b) * C + size_t(a)] = 1.f;
        }
    auto run = [&](const std::vector<float>& d, double seconds) {
        std::vector<mission::Event> all;
        for (double t = 0; t < seconds; t += 0.1) for (auto& e : m.update(0.1, d)) { std::printf("    event: %s\n", e.text.c_str()); all.push_back(e); }
        return all;
    };
    auto has = [](const std::vector<mission::Event>& ev, mission::Event::Kind k) {
        for (const auto& e : ev) if (e.kind == k) return true;
        return false;
    };

    auto ev = run(lake, 2);
    std::printf("  (lake alone: progress %.3f, %zu cells)\n", m.progress(), m.lake_cells());
    check(m.progress() < 0.02 && !m.canal() && !m.joined() && ev.empty(), "the lake alone: no progress, no canal, no events");

    auto half = lake;
    canal(half, m, r.size() / 2);
    ev = run(half, 2);
    std::printf("  (half the route: progress %.3f)\n", m.progress());
    check(has(ev, mission::Event::canal) && m.canal(), "water down half the route: 'entered the canal'");
    check(m.progress() > 0.1 && m.progress() < 0.75, "and progress part way (nearness to the river, not length of canal)");
    check(!m.joined(), "not joined yet");

    auto full = lake;
    canal(full, m, r.size());
    ev = run(full, 5);
    int milestones = 0;
    for (const auto& e : ev) milestones += e.kind == mission::Event::milestone;
    check(milestones >= 2, "milestones on the way");
    check(m.joined() && has(ev, mission::Event::reached) && !m.won(), "water all the way: reached the river, not won yet");
    ev = run(full, 3);
    auto cut = full;
    const auto [mx, mz] = r[r.size() * 3 / 4];
    for (int b = 0; b < C; ++b)
        for (int a = 0; a < C; ++a)
            if (std::hypot(ccx(a) - mx, ccx(b) - mz) < 5) cut[size_t(b) * C + size_t(a)] = 0;
    ev = run(cut, 1);
    check(!m.joined() && has(ev, mission::Event::lost) && m.held() == 0, "the canal cut before 10 s: the flow is lost and the count restarts");
    ev = run(full, 9);
    check(!m.won(), "joined again for 9 s: not won");
    ev = run(full, 2);
    check(m.won() && has(ev, mission::Event::won), "joined for more than 10 s: won");
    check(run(lake, 2).empty() && m.won(), "and it stays won");
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
