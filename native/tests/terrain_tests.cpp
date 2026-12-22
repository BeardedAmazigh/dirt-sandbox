// The native terrain (terrain::TerrainT) against the browser's own Terrain, on six windows of the
// generated map (road, yard, field, beach, river bank, bare rock), edited by the same script of every
// ground function (data/terrain_ref.bin, made by tests/reference/make_terrain_reference.ts). Run in both
// storage layouts: the browser's (PlainStore) and the compact one (CompactStore). Every result and every
// field must match to the bit. Then the compact layout's memory on the whole map, from the map's own
// statistics in the same file.
#include "terrain/terrain.hpp"

#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <fstream>
#include <string>
#include <vector>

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

constexpr int V = 2049;
const char* kKinds[] = {"road", "yard", "field", "beach", "river bank", "bare rock"};

struct Reader {
    std::vector<char> d;
    size_t p = 0;
    template <class T>
    T get() {
        T v;
        std::memcpy(&v, d.data() + p, sizeof v);
        p += sizeof v;
        return v;
    }
    template <class T>
    void get(T* out, size_t n) {
        std::memcpy(out, d.data() + p, n * sizeof(T));
        p += n * sizeof(T);
    }
};

// One window's 11 fields, as the file holds them.
struct Window {
    int x0 = 0, z0 = 0, kind = 0;
    std::vector<float> f32[6];   // rock, bed, soil, loose, fresh, water
    std::vector<uint8_t> u8[5];  // disturbed, pressed, paved, pavedK, sand
    std::vector<double> results;
    std::vector<float> after32[6];
    std::vector<uint8_t> after8[5];
};

void read_fields(Reader& r, int w, std::vector<float>* f32, std::vector<uint8_t>* u8) {
    for (int k = 0; k < 6; ++k) { f32[k].resize(size_t(w) * w); r.get(f32[k].data(), f32[k].size()); }
    for (int k = 0; k < 5; ++k) { u8[k].resize(size_t(w) * w); r.get(u8[k].data(), u8[k].size()); }
}

bool same(double a, double b) { return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b); }
bool same(float a, float b) { return std::bit_cast<uint32_t>(a) == std::bit_cast<uint32_t>(b); }

// The script of make_terrain_reference.ts, call for call.
template <class T>
std::vector<double> script(T& t, const Window& w, int W) {
    std::vector<double> res;
    auto r = [&](auto... v) { (res.push_back(double(v)), ...); };
    const double cx = (w.x0 + W / 2) * 0.25 - 256, cz = (w.z0 + W / 2) * 0.25 - 256;
    if (w.kind == 3) {
        const int mid = w.x0 + W / 2;
        t.submerged = [mid](int ix, int) { return ix < mid; };
    } else {
        t.submerged = nullptr;
    }
    auto probe = [&] {
        for (int a = -4; a <= 4; ++a)
            for (int b = -4; b <= 4; ++b) {
                const double x = cx + a * 1.37 + 0.11, z = cz + b * 1.29 - 0.07;
                r(t.height_at(x, z), t.rock_at(x, z), t.water_at(x, z));
                const size_t i = t.index(int(js::round(T::to_grid(x))), int(js::round(T::to_grid(z))));
                r(t.topsoil(i), t.height(i));
            }
        r(t.ground_version(cx - 8, cz - 8, cx + 8, cz + 8));
        const auto g = t.take_gpu_rect();
        if (g) r((*g)[0], (*g)[1], (*g)[2], (*g)[3]);
        else r(-1, -1, -1, -1);
    };
    auto relax = [&](int n) { for (int k = 0; k < n; ++k) t.relax(4); };
    probe();
    for (int s = 0; s < 12; ++s) {
        const double x = cx - 3 + s * 0.35, z = cz + 2;
        r(t.cut(x, z, 0.8, 0.6, 0.45, 0.3, t.height_at(x, z) - 0.45, 0.25));
        relax(1);
    }
    for (int s = 0; s < 6; ++s) {
        const double v = t.take(w.x0 + 40 + s, w.z0 + 70, 0.3);
        r(v, t.last_native);
    }
    relax(2);
    probe();
    for (int s = 0; s < 5; ++s) t.deposit(cx + 3, cz - 3, 0.4);
    for (int s = 0; s < 8; ++s) t.deposit_at(cx - 2.3 + s * 0.13, cz - 4.1, s % 2 ? 0.01 : 0.5);
    relax(3);
    for (int s = 0; s < 10; ++s) {
        const double x = cx - 4 + s * 0.3;
        r(t.loosen(x, cz + 5, t.height_at(x, cz + 5) - 0.4));
    }
    relax(1);
    probe();
    terrain::BladeCut bc;
    for (int s = 0; s < 24; ++s) {
        const bool back = s >= 18;
        const int d = back ? 18 - (s - 18) : s;
        const double x = cx - 6 + 0.8 * d * 0.12, z = cz - 1 + 0.6 * d * 0.12, e = t.height_at(x, z) - 0.12;
        t.blade_cut(x, z, 0.8, 0.6, 1.4, 0.5, e, s % 3 == 0 ? 0.05 : 0, e + 1.1, back ? -1 : 1, bc);
        r(bc.loose, bc.native, bc.area_native, bc.area_loose, bc.heap, bc.on_rock, bc.nx, bc.nz, bc.nv);
        relax(1);
    }
    probe();
    for (int s = 0; s < 20; ++s) {
        const double x = cx + 4 - s * 0.2, z = cz + 6;
        const double a = t.press(x, z, -1, 0, 0.25, 0.4, 0.09, 0.012);
        const double b = t.press(x, z + 1.6, -1, 0, 0.25, 0.4, 0.09, 0.012);
        r(a, b);
    }
    for (int s = 0; s < 15; ++s) t.trample(cx - 5 + s * 0.27, cz + 7.5);
    // Road and yard edges: steps and presses around the vertices whose pavedK is nearest 121 and 120,
    // either side of the cut-off (> 120 is hard ground).
    for (const int target : {121, 120}) {
    int ex = -1, ez = -1;
    double ek = 1e9;
    for (int iz = w.z0 + 8; iz < w.z0 + W - 8; ++iz)
        for (int ix = w.x0 + 8; ix < w.x0 + W - 8; ++ix) {
            const size_t i = t.index(ix, iz);
            const int p = t.paved(i);
            const double d = std::fabs(double(t.paved_k(i)) - target);
            if (p >= 1 && p <= 3 && d < ek) { ek = d; ex = ix; ez = iz; }
        }
    r(ex, ez, ek);
    if (ex >= 0) {
        for (int a = -3; a <= 3; ++a)
            for (int b = -3; b <= 3; ++b) t.trample((ex + a) * T::CELL - T::HALF, (ez + b) * T::CELL - T::HALF);
        for (int s = 0; s < 13; ++s)
            r(t.press((ex - 6 + s) * T::CELL - T::HALF, ez * T::CELL - T::HALF, 1, 0, 0.25, 0.4, 0.09, 0.012));
    }
    }
    relax(30);
    probe();
    return res;
}

template <class T>
int compare_window(const T& t, const Window& w, int W, const std::vector<float>* f32, const std::vector<uint8_t>* u8) {
    int bad = 0;
    for (int z = 0; z < W; ++z)
        for (int x = 0; x < W; ++x) {
            const size_t i = t.index(w.x0 + x, w.z0 + z), k = size_t(z) * W + x;
            const float a[6] = {t.rock(i), t.bed(i), t.soil(i), t.loose(i), t.fresh(i), t.water(i)};
            const uint8_t b[5] = {t.disturbed(i), t.pressed(i), t.paved(i), t.paved_k(i), t.sand(i)};
            for (int f = 0; f < 6; ++f) bad += !same(a[f], f32[f][k]);
            for (int f = 0; f < 5; ++f) bad += b[f] != u8[f][k];
        }
    return bad;
}

template <class T>
void run(const char* layout, T& t, const std::vector<Window>& wins, int W) {
    std::printf("[%s]\n", layout);
    for (const auto& w : wins) {
        const int before = compare_window(t, w, W, w.f32, w.u8);
        const auto res = script(t, w, W);
        int differ = 0;
        size_t first = res.size();
        for (size_t k = 0; k < std::min(res.size(), w.results.size()); ++k)
            if (!same(res[k], w.results[k])) { ++differ; if (first == res.size()) first = k; }
        const int after = compare_window(t, w, W, w.after32, w.after8);
        std::printf("  %-10s at (%4d, %4d): %zu results, %d differ%s; fields %d / %d values differ before / after\n", kKinds[w.kind],
                    w.x0, w.z0, res.size(), differ,
                    differ ? std::format(" (first #{}: {} vs {})", first, res[first], w.results[first]).c_str() : "", before, after);
        CHECK(res.size() == w.results.size(), "{} {}: {} results vs {}", layout, kKinds[w.kind], res.size(), w.results.size());
        CHECK(differ == 0 && before == 0 && after == 0, "{} {}", layout, kKinds[w.kind]);
    }
}
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    Reader r;
    {
        std::ifstream f(data + "/terrain_ref.bin", std::ios::binary | std::ios::ate);
        if (!f) { std::printf("FATAL %s/terrain_ref.bin missing\n", data.c_str()); return 2; }
        r.d.resize(size_t(f.tellg()));
        f.seekg(0);
        f.read(r.d.data(), std::streamsize(r.d.size()));
    }
    if (r.get<uint32_t>() != 0x314e5254) { std::printf("FATAL bad magic\n"); return 2; }
    const int nwin = int(r.get<uint32_t>()), W = int(r.get<uint32_t>());
    std::vector<Window> wins(static_cast<size_t>(nwin));
    for (auto& w : wins) {
        w.x0 = r.get<int32_t>();
        w.z0 = r.get<int32_t>();
        w.kind = int(r.get<uint32_t>());
        read_fields(r, W, w.f32, w.u8);
        w.results.resize(r.get<uint32_t>());
        r.get(w.results.data(), w.results.size());
        read_fields(r, W, w.after32, w.after8);
    }
    std::vector<double> stats(size_t{r.get<uint32_t>()});
    r.get(stats.data(), stats.size());
    CHECK(nwin == 6, "{} windows", nwin);

    // The map: the windows as the browser had them before their scripts; elsewhere empty ground, so a
    // function that reached outside a window would show as a difference.
    terrain::Fields f(V);
    for (const auto& w : wins)
        for (int z = 0; z < W; ++z)
            for (int x = 0; x < W; ++x) {
                const size_t i = size_t(w.z0 + z) * V + size_t(w.x0 + x), k = size_t(z) * W + x;
                f.rock[i] = w.f32[0][k]; f.bed[i] = w.f32[1][k]; f.soil[i] = w.f32[2][k]; f.loose[i] = w.f32[3][k];
                f.fresh[i] = w.f32[4][k]; f.water[i] = w.f32[5][k];
                f.disturbed[i] = w.u8[0][k]; f.pressed[i] = w.u8[1][k]; f.paved[i] = w.u8[2][k]; f.paved_k[i] = w.u8[3][k];
                f.sand[i] = w.u8[4][k];
            }
    {
        terrain::Terrain plain{terrain::PlainStore(f)};
        run("browser layout (PlainStore)", plain, wins, W);
    }
    terrain::CompactStore cs(f);
    CHECK(!cs.lossy(), "the compact layout must hold every value");
    terrain::CompactTerrain compact{std::move(cs)};
    run("compact layout (CompactStore)", compact, wins, W);

    // Memory on the whole generated map, from its statistics (make_terrain_reference.ts stats()):
    // vertices, tiles, tiles holding water / paved / pavedK / sand, ..., vertices with fresh 0 or 1.
    std::printf("[memory on the generated map]\n");
    const double verts = stats[0], tiles = stats[1], tile = 32.0 * 32.0;
    const double browser = verts * (6 * 4 + 5);
    const double dense = verts * (4 * 4 + 3);
    const double sparse = (stats[2] * 4 + stats[3] + stats[4] + stats[5]) * tile + 4 * tiles * 4;
    std::printf("  browser layout  %.1f MB (29 bytes a vertex; the browser also keeps 33.6 MB of shading caches)\n", browser / 1048576);
    std::printf("  compact layout  %.1f MB: dense %.1f MB (19 bytes a vertex) + sparse layers %.2f MB (water %g, paved %g, pavedK %g, sand %g of %g tiles)\n",
                (dense + sparse) / 1048576, dense / 1048576, sparse / 1048576, stats[2], stats[3], stats[4], stats[5], tiles);
    std::printf("  saving          %.1f MB (%.0f%%)\n", (browser - dense - sparse) / 1048576, 100 * (1 - (dense + sparse) / browser));
    CHECK(stats[8] == verts, "fresh must be 0 or 1 everywhere on the generated map ({} of {})", stats[8], verts);
    CHECK(dense + sparse < browser * 0.75, "the compact layout must save at least a quarter");
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
