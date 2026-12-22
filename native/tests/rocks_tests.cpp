// The rocks and the far terrain against the browser (tests/reference/make_rocks_reference.ts): every boulder's
// variant, size and pose (as Rapier's floats hold them), every big rock's instance matrix, and the far
// terrain's mesh (positions, colours, rockiness, normals, triangles) and colours.
#include "core/jobs.hpp"
#include "render/model_pack.hpp"
#include "scenery/rocks.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {
int fails = 0;
struct Reader {
    std::vector<char> b;
    size_t at = 0;
    template <class T>
    T get() {
        T v;
        std::memcpy(&v, b.data() + at, sizeof v);
        at += sizeof v;
        return v;
    }
};
template <class T>
uint64_t fnv(const std::vector<T>& a) {
    uint64_t h = 0xcbf29ce484222325ull;
    const auto* p = reinterpret_cast<const unsigned char*>(a.data());
    for (size_t i = 0; i < a.size() * sizeof(T); ++i) {
        h ^= p[i];
        h *= 0x100000001b3ull;
    }
    return h;
}
bool same(float a, float b) { return std::memcmp(&a, &b, 4) == 0; }
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    const std::string models = argc > 2 ? argv[2] : "../public/models";
    Reader r;
    {
        std::ifstream f(data + "/rocks_ref.bin", std::ios::binary | std::ios::ate);
        if (!f) {
            std::printf("FATAL cannot read %s/rocks_ref.bin\n", data.c_str());
            return 2;
        }
        r.b.resize(size_t(f.tellg()));
        f.seekg(0);
        f.read(r.b.data(), std::streamsize(r.b.size()));
    }
    if (r.get<uint32_t>() != 0x314b4352u) {
        std::printf("FATAL bad magic\n");
        return 2;
    }
    std::string err;
    const auto pack = render::load_model_pack(models + "/rocks.glb", &err);
    if (!pack) {
        std::printf("FATAL %s\n", err.c_str());
        return 2;
    }
    std::vector<const std::vector<float>*> shapes;
    for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) shapes.push_back(&pack->geo.at("rock" + std::to_string(v)).position);

    core::Jobs jobs;
    const terrain::CompactTerrain t{terrain::CompactStore(mapgen::build_map(&jobs))};

    // ---- Boulders.
    const auto boulders = scenery::place_boulders(t, shapes, true);
    {
        // The game's seat (not the browser's): every boulder rests on the ground, its lowest point just under it,
        // also where the ground is below 0 (the browser hangs those at about 0).
        int floating = 0, low = 0;
        double worst = 0;
        for (const auto& b : scenery::place_boulders(t, shapes)) {
            const auto& P = *shapes[b.variant];
            double gap = 1e9;
            for (size_t k = 0; k + 3 <= P.size(); k += 3) {
                double vx = P[k] * b.size, vy = P[k + 1] * b.size, vz = P[k + 2] * b.size;
                scenery::apply_quat(b.q, vx, vy, vz);
                gap = std::min(gap, b.y + vy - t.height_at(b.x + vx, b.z + vz));
            }
            if (t.height_at(b.x, b.z) < 0) ++low;
            if (gap > 1e-9) { ++floating; worst = std::max(worst, gap); }
        }
        std::printf("boulders (game seat): %d on ground below 0, %d floating (worst %.3f m)\n", low, floating, worst);
        if (floating) ++fails;
    }
    const uint32_t nb = r.get<uint32_t>();
    int bad = 0, rot_bad = 0;
    if (boulders.size() != nb) {
        std::printf("boulders: %zu placed, the browser %u\n", boulders.size(), nb);
        ++fails;
    }
    for (uint32_t i = 0; i < nb; ++i) {
        const uint32_t v = r.get<uint32_t>();
        const double size = r.get<double>();
        float ref[7];
        for (float& f : ref) f = r.get<float>();
        if (i >= boulders.size()) continue;
        const auto& b = boulders[i];
        const float mine[7] = {float(b.x), float(b.y), float(b.z), float(b.q.x), float(b.q.y), float(b.q.z), float(b.q.w)};
        bool ok = v == b.variant && size == b.size;
        for (int k = 0; k < 3; ++k) ok = ok && same(mine[k], ref[k]);
        bool rot = true;
        for (int k = 3; k < 7; ++k) rot = rot && same(mine[k], ref[k]);
        if (!ok || !rot) {
            if (bad + rot_bad < 5)
                std::printf("  boulder %u: v %u size %.17g at (%.9g, %.9g, %.9g) q (%.9g, %.9g, %.9g, %.9g); browser v %u size %.17g at (%.9g, "
                            "%.9g, %.9g) q (%.9g, %.9g, %.9g, %.9g)\n",
                            i, b.variant, b.size, mine[0], mine[1], mine[2], mine[3], mine[4], mine[5], mine[6], v, size, ref[0], ref[1], ref[2],
                            ref[3], ref[4], ref[5], ref[6]);
            if (!ok) ++bad;
            else ++rot_bad;
        }
    }
    std::printf("boulders: %u seated, %d differ in place or size, %d in rotation only\n", nb, bad, rot_bad);
    fails += bad + rot_bad;

    // ---- Big rocks.
    const auto rocks = scenery::place_rocks(t, int(shapes.size()));
    const uint32_t nv = r.get<uint32_t>();
    int rbad = 0;
    uint32_t total = 0;
    for (uint32_t v = 0; v < nv; ++v) {
        const uint32_t n = r.get<uint32_t>();
        std::vector<const scenery::PlacedRock*> mine;
        for (const auto& rk : rocks)
            if (rk.variant == v) mine.push_back(&rk);
        if (mine.size() != n) {
            std::printf("  rock variant %u: %zu placed, the browser %u\n", v, mine.size(), n);
            ++rbad;
        }
        for (uint32_t i = 0; i < n; ++i) {
            float ref[16];
            for (float& f : ref) f = r.get<float>();
            if (i >= mine.size()) continue;
            const auto m = scenery::compose(mine[i]->x, mine[i]->y, mine[i]->z, mine[i]->q, mine[i]->size);
            if (std::memcmp(m.data(), ref, sizeof ref) != 0) {
                if (rbad < 5)
                    std::printf("  rock %u/%u: matrix differs, e.g. position (%.9g, %.9g, %.9g), browser (%.9g, %.9g, %.9g)\n", v, i, m[12], m[13],
                                m[14], ref[12], ref[13], ref[14]);
                ++rbad;
            }
        }
        total += n;
    }
    std::printf("rocks: %u bedded, %d differ\n", total, rbad);
    fails += rbad;

    // ---- Far terrain.
    const auto land = scenery::far_terrain(terrain::CompactTerrain::HALF, &jobs);
    const uint32_t nvx = r.get<uint32_t>(), nix = r.get<uint32_t>();
    const uint64_t hp = r.get<uint64_t>(), hc = r.get<uint64_t>(), hr = r.get<uint64_t>(), hn = r.get<uint64_t>(), hi = r.get<uint64_t>();
    const bool counts = land.position.size() / 3 == nvx && land.index.size() == nix;
    const bool hpos = fnv(land.position) == hp, hcol = fnv(land.colour) == hc, hrock = fnv(land.rocky) == hr, hnrm = fnv(land.normal) == hn,
               hidx = fnv(land.index) == hi;
    std::printf("far terrain: %zu vertices (browser %u), %zu indices (browser %u); positions %s, colours %s, rocky %s, normals %s, triangles %s\n",
                land.position.size() / 3, nvx, land.index.size(), nix, hpos ? "equal" : "DIFFER", hcol ? "equal" : "DIFFER", hrock ? "equal" : "DIFFER",
                hnrm ? "equal" : "DIFFER", hidx ? "equal" : "DIFFER");
    fails += !counts + !hpos + !hcol + !hrock + !hnrm + !hidx;
    int cbad = 0;
    const double* cols[5] = {scenery::far_colour::A, scenery::far_colour::B, scenery::far_colour::FOREST, scenery::far_colour::SNOW,
                             scenery::far_colour::BED};
    for (const double* c : cols)
        for (int k = 0; k < 3; ++k)
            if (r.get<double>() != c[k]) ++cbad;
    std::printf("far terrain colours: %d channels differ\n", cbad);
    fails += cbad;

    std::printf(fails ? "rocks: %d FAILED\n" : "rocks: all passed\n", fails);
    return fails ? 1 : 0;
}
