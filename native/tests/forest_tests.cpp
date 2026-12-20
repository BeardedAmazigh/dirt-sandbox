// The trees and model packs against the browser (tests/reference/make_forest_reference.ts): every tree the
// Forest constructor places, field by field and bit for bit, and each node of vegetation.glb and rocks.glb
// as loadModelPack leaves it (vertex count, hashes of positions, colours and normals, the first vertex),
// with the measured tree sizes.
#include "core/jobs.hpp"
#include "render/model_pack.hpp"
#include "scenery/forest.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <optional>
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
    std::string str() {
        const auto n = get<uint32_t>();
        std::string s(b.data() + at, n);
        at += n;
        return s;
    }
};
uint64_t fnv(const std::vector<float>& a) {
    uint64_t h = 0xcbf29ce484222325ull;
    const auto* p = reinterpret_cast<const unsigned char*>(a.data());
    for (size_t i = 0; i < a.size() * 4; ++i) {
        h ^= p[i];
        h *= 0x100000001b3ull;
    }
    return h;
}
bool same(double a, double b) { return std::memcmp(&a, &b, 8) == 0; }
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    const std::string models = argc > 2 ? argv[2] : "../public/models";
    Reader r;
    {
        std::ifstream f(data + "/forest_ref.bin", std::ios::binary | std::ios::ate);
        if (!f) {
            std::printf("FATAL cannot read %s/forest_ref.bin\n", data.c_str());
            return 2;
        }
        r.b.resize(size_t(f.tellg()));
        f.seekg(0);
        f.read(r.b.data(), std::streamsize(r.b.size()));
    }
    if (r.get<uint32_t>() != 0x31524f46u) {
        std::printf("FATAL bad magic\n");
        return 2;
    }

    // ---- Trees.
    core::Jobs jobs;
    const terrain::CompactTerrain t{terrain::CompactStore(mapgen::build_map(&jobs))};
    const auto trees = scenery::place_trees(t);
    const uint32_t n = r.get<uint32_t>();
    int bad = 0, in_map = 0;
    if (trees.size() != n) {
        std::printf("trees: %zu placed, the browser %u\n", trees.size(), n);
        ++fails;
    }
    for (uint32_t i = 0; i < n; ++i) {
        const double x = r.get<double>(), z = r.get<double>(), base = r.get<double>(), yaw = r.get<double>(), s = r.get<double>();
        const uint8_t sp = r.get<uint8_t>(), va = r.get<uint8_t>(), ti = r.get<uint8_t>(), im = r.get<uint8_t>();
        if (i >= trees.size()) continue;
        const auto& m = trees[i];
        in_map += m.in_map;
        if (!same(x, m.x) || !same(z, m.z) || !same(base, m.base) || !same(yaw, m.yaw) || !same(s, m.s) || sp != m.species ||
            va != m.variant || ti != m.tint || bool(im) != m.in_map) {
            if (bad < 5)
                std::printf("  tree %u: (%.17g, %.17g) base %.17g yaw %.17g s %.17g sp %d v %d tint %d; browser (%.17g, %.17g) base %.17g "
                            "yaw %.17g s %.17g sp %d v %d tint %d\n",
                            i, m.x, m.z, m.base, m.yaw, m.s, m.species, m.variant, m.tint, x, z, base, yaw, s, sp, va, ti);
            ++bad;
        }
    }
    std::printf("trees: %u placed (%d on the map), %d differ from the browser\n", n, in_map, bad);
    fails += bad;

    // ---- Model packs.
    const uint32_t packs = r.get<uint32_t>();
    std::optional<render::ModelPack> veg;
    for (uint32_t p = 0; p < packs; ++p) {
        const std::string name = r.str();
        std::string err;
        const auto pack = render::load_model_pack(models + "/" + name + ".glb", &err);
        if (!pack) {
            std::printf("FAIL %s\n", err.c_str());
            ++fails;
        }
        const uint32_t nodes = r.get<uint32_t>();
        int pbad = 0;
        uint64_t verts = 0;
        for (uint32_t k = 0; k < nodes; ++k) {
            const std::string node = r.str();
            const uint32_t count = r.get<uint32_t>();
            const uint64_t hp = r.get<uint64_t>(), hc = r.get<uint64_t>(), hn = r.get<uint64_t>();
            float first[9];
            for (float& f : first) f = r.get<float>();
            if (!pack) continue;
            const auto it = pack->geo.find(node);
            if (it == pack->geo.end()) {
                std::printf("  %s: node %s missing\n", name.c_str(), node.c_str());
                ++pbad;
                continue;
            }
            const auto& g = it->second;
            verts += g.vertices();
            const bool ok = g.vertices() == count && fnv(g.position) == hp && fnv(g.colour) == hc && fnv(g.normal) == hn;
            if (!ok) {
                std::printf("  %s/%s: %u vertices (browser %u); positions %s, colours %s, normals %s\n", name.c_str(), node.c_str(),
                            g.vertices(), count, fnv(g.position) == hp ? "equal" : "differ", fnv(g.colour) == hc ? "equal" : "differ",
                            fnv(g.normal) == hn ? "equal" : "differ");
                if (g.vertices())
                    std::printf("    first vertex: normal (%.9g, %.9g, %.9g), browser (%.9g, %.9g, %.9g)\n", g.normal[0], g.normal[1],
                                g.normal[2], first[6], first[7], first[8]);
                ++pbad;
            }
        }
        if (pack && pack->order.size() != nodes) {
            std::printf("  %s: %zu nodes, browser %u\n", name.c_str(), pack->order.size(), nodes);
            ++pbad;
        }
        std::printf("pack %s: %u nodes, %llu vertices, %d differ\n", name.c_str(), nodes, (unsigned long long)verts, pbad);
        fails += pbad;
        if (p == 0) veg = pack;
    }
    {
        const uint32_t nd = r.get<uint32_t>();
        int dbad = 0;
        for (uint32_t d = 0; d < nd; ++d) {
            const std::string sp = r.str();
            double v[6];
            for (double& x : v) x = r.get<double>();
            const render::TreeDims* m = nullptr;
            if (veg)
                if (auto it = veg->dims.find(sp); it != veg->dims.end()) m = &it->second;
            const double mine[6] = {m ? m->trunkR : 0, m ? m->trunkH : 0, m ? m->crownY : 0, m ? m->crownR : 0, m ? m->crownH : 0, m ? m->top : 0};
            for (int j = 0; j < 6; ++j)
                if (!m || !same(mine[j], v[j])) ++dbad;
        }
        std::printf("tree sizes: %u species, %d values differ\n", nd, dbad);
        fails += dbad;
    }
    if (packs < 1) ++fails;
    std::printf(fails ? "forest: %d FAILED\n" : "forest: all passed\n", fails);
    return fails ? 1 : 0;
}
