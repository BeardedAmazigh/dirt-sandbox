// The map view's picture (src/app/map_image.hpp, docs/NATIVE_MISSION.md M2): drawn from the game's map, only the
// blocks whose ground changed drawn again, the water on top. --bmp FILE writes the picture to look at.
#include <cstdio>
#include <fstream>
#include <string>

#include "app/map_image.hpp"
#include "core/jobs.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

namespace {
int checks = 0, failures = 0;
void check(bool ok, const char* what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
}
void write_bmp(const std::string& file, const std::vector<uint32_t>& px) {
    const int W = mapview::kPx, H = mapview::kPx;
    std::ofstream f(file, std::ios::binary);
    auto u32 = [&](uint32_t v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    auto u16 = [&](uint16_t v) { f.write(reinterpret_cast<const char*>(&v), 2); };
    f.write("BM", 2); u32(54 + W * H * 3); u32(0); u32(54); u32(40); u32(W); u32(uint32_t(-H)); u16(1); u16(24); u32(0); u32(W * H * 3);
    u32(2835); u32(2835); u32(0); u32(0);
    for (uint32_t p : px) { const char c[3] = {char((p >> 16) & 255), char((p >> 8) & 255), char(p & 255)}; f.write(c, 3); }
}
double blue(uint32_t p) { return double((p >> 16) & 255) - 0.5 * (double(p & 255) + double((p >> 8) & 255)); }
}  // namespace

int main(int argc, char** argv) {
    std::string bmp;
    for (int i = 1; i < argc; ++i) if (std::string(argv[i]) == "--bmp" && i + 1 < argc) bmp = argv[++i];
    mapgen::use_highland(true);
    core::Jobs jobs;
    terrain::CompactTerrain t{terrain::CompactStore(mapgen::build_map(&jobs))};
    terrain::colour::NoiseCache cache(size_t(2049) * 2049);
    mapview::Image img;
    const int first = img.update_ground(t, cache);
    check(first == mapview::kBlocks * mapview::kBlocks, "the first update draws every block");
    check(img.update_ground(t, cache) == 0, "an update with no change draws nothing");
    bool opaque = true;
    for (uint32_t p : img.base()) opaque = opaque && (p >> 24) == 255;
    check(opaque, "every pixel is drawn");

    // Water: the starting lake (its level over the ground) as coarse depths.
    std::vector<float> depth(size_t(water::kCoarse) * water::kCoarse, 0.f);
    const double lv = mapgen::lake_at(-168, -150).level;
    for (size_t b = 0; b < water::kCoarse; ++b)
        for (size_t a = 0; a < water::kCoarse; ++a) {
            const double x = (double(a) + 0.5) * 0.5 - 256, z = (double(b) + 0.5) * 0.5 - 256;
            if (mapgen::lake_at(x, z).d < 1.2) depth[b * water::kCoarse + a] = float(std::max(0.0, lv - t.height_at(x, z)));
        }
    img.compose(depth);
    auto at = [&](double x, double z) { return img.rgba[size_t(mapview::to_px(z)) * mapview::kPx + size_t(mapview::to_px(x))]; };
    check(blue(at(-168, -150)) > 40, "the lake is blue on the map");
    check(blue(at(-50, 30)) < 20, "the yard is not");

    // Earth dumped in one place: only the blocks round it are drawn again, and they change.
    const uint32_t before = at(-50, 30);
    t.deposit(-50, 30, 40);
    const int again = img.update_ground(t, cache);
    img.compose(depth);
    std::printf("  (%d blocks drawn again after a deposit)\n", again);
    check(again > 0 && again <= 16, "a deposit draws only the blocks round it again");
    check(at(-50, 30) != before, "and the picture changes there");
    if (!bmp.empty()) write_bmp(bmp, img.rgba);
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
