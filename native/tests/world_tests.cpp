// Tests of the application's diagnostic world (src/app/diag_world): the existing Rust systems,
// driven from C++ the way the app drives them, behave as the browser's do. Portable (Windows, Linux).
#include "app/diag_world.hpp"

#include <cmath>
#include <cstdio>
#include <format>
#include <string>

namespace {
int failures = 0, checks = 0;
#define CHECK(c, ...)                                                                                     \
    do {                                                                                                  \
        ++checks;                                                                                         \
        if (!(c)) {                                                                                       \
            ++failures;                                                                                   \
            std::printf("  FAIL %s:%d: %s %s\n", __FILE__, __LINE__, #c, std::format("" __VA_ARGS__).c_str()); \
        }                                                                                                 \
    } while (0)

struct Heap {
    double cx = 0, cz = 0, top = 0, low = 1e9, spread = 0;
    bool finite = true;
};
Heap measure(std::span<const float> g, uint32_t n) {
    Heap h;
    for (uint32_t i = 0; i < n; ++i) {
        const float* x = &g[i * 4];
        h.finite &= std::isfinite(x[0]) && std::isfinite(x[1]) && std::isfinite(x[2]);
        h.cx += x[0] / n;
        h.cz += x[2] / n;
        h.top = std::max<double>(h.top, x[1]);
        h.low = std::min<double>(h.low, x[1]);
    }
    for (uint32_t i = 0; i < n; ++i) {
        const float* x = &g[i * 4];
        h.spread = std::max(h.spread, std::hypot(x[0] - h.cx, x[2] - h.cz));
    }
    return h;
}
}  // namespace

int main() {
    constexpr uint32_t kGrains = 1470;  // 30 layers of 7 x 7
    auto w = app::DiagWorld::create(kGrains);
    if (!w) {
        std::printf("FATAL create: %s\n", w.error().message.c_str());
        return 2;
    }
    const Heap start = measure(*w->grains(), kGrains);
    for (int k = 0; k < 600; ++k)
        if (auto r = w->step(); !r) {
            std::printf("FATAL step %d: %s\n", k, r.error().message.c_str());
            return 2;
        }
    const auto& s = w->stats();
    std::printf("Rapier: %u bodies, %u colliders, %u awake; rays %u of %u hit the heightfield\n", s.rapier.bodies,
                s.rapier.colliders, s.rapier.awake, s.rays_hit, s.rays);
    CHECK(s.rapier.bodies == app::DiagWorld::kBodies + 1 && s.rapier.colliders == app::DiagWorld::kBodies + 1);
    CHECK(s.rays_hit == s.rays && s.rays == 16);
    std::array<float, app::DiagWorld::kBodies * 4> b{};
    CHECK(w->body_spheres(b).has_value());
    // Every body still over the heightfield rests on it (one may roll off its edge and fall: the
    // heightfield is a finite 8 m tile).
    int over = 0, resting = 0;
    const float half = app::DiagWorld::kExtent / 2;
    for (uint32_t i = 0; i < app::DiagWorld::kBodies; ++i) {
        const float* p = &b[i * 4];
        if (std::abs(p[0]) > half || std::abs(p[2]) > half) continue;
        ++over;
        resting += p[1] > -0.5f && p[1] < 1.f;
    }
    std::printf("Bodies over the heightfield: %d, resting on it: %d\n", over, resting);
    CHECK(over >= int(app::DiagWorld::kBodies) - 4 && resting == over);

    const Heap end = measure(*w->grains(), kGrains);
    const double r = app::DiagWorld::kGrainR;
    std::printf("Grains: column %.2f m high -> heap %.2f m high, %.2f m radius; centre moved (%.3f, %.3f) m; "
                "lowest %.3f m; %u ground misses\n",
                start.top, end.top, end.spread, end.cx - start.cx, end.cz - start.cz, end.low, s.ground_misses);
    CHECK(end.finite);
    CHECK(s.ground_misses == 0);
    CHECK(end.low > r * 0.5, "grains sank into the ground: {}", end.low);
    CHECK(end.top < start.top * 0.6, "the column must collapse: {} -> {}", start.top, end.top);
    CHECK(end.spread > 0.8, "the heap must spread: radius {}", end.spread);
    // No direction is preferred: the heap stays centred on the column (within a grain diameter).
    CHECK(std::hypot(end.cx - start.cx, end.cz - start.cz) < 2 * r, "heap drifted");
    // The angle of the heap: height over radius, well below vertical and above flat.
    const double angle = std::atan2(end.top, end.spread) * 180 / 3.14159265358979;
    std::printf("Heap outline angle (top / radius): %.1f deg\n", angle);
    CHECK(angle > 10 && angle < 60, "{}", angle);
    // A new round removes and re-adds every body through the ABI.
    CHECK(w->reset().has_value());
    CHECK(w->step().has_value());
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
