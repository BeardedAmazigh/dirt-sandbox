// The machine rigs against the browser's (tests/reference/make_machines_reference.ts): for each machine, every
// mesh in traversal order: material, shadow flags, world matrix at the rest pose, and its triangles
// (vertex count and hashes of positions, colours and normals).
#include "machines/backhoe_rig.hpp"
#include "machines/crane_rig.hpp"
#include "machines/dozer_rig.hpp"
#include "machines/excavator_rig.hpp"
#include "machines/fleet.hpp"
#include "machines/grader_rig.hpp"
#include "machines/loader_rig.hpp"
#include "machines/recovery_rig.hpp"
#include "machines/transporter_rig.hpp"
#include "machines/walker2_rig.hpp"
#include "machines/wheeled_rigs.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

namespace {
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
        const uint32_t n = get<uint32_t>();
        std::string s(b.data() + at, n);
        at += n;
        return s;
    }
};
uint64_t fnv(const std::vector<float>& a) {
    if (a.empty()) return 0;
    uint64_t h = 0xcbf29ce484222325ull;
    const auto* p = reinterpret_cast<const unsigned char*>(a.data());
    for (size_t i = 0; i < a.size() * 4; ++i) {
        h ^= p[i];
        h *= 0x100000001b3ull;
    }
    return h;
}
uint64_t fnv16(const std::vector<std::array<float, 16>>& a) {
    std::vector<float> f;
    for (const auto& m : a) f.insert(f.end(), m.begin(), m.end());
    return fnv(f);
}
}  // namespace

/// The truck's rig less the heap in its body: the browser draws that from granular.ts, not with the model.
static machines::Rig without_heap(const machines::TruckRig& t) {
    machines::Rig r = t.rig;
    for (auto& n : r.nodes)
        if (n.mesh == t.heap_mesh) n.mesh = -1;
    r.meshes.erase(r.meshes.begin() + t.heap_mesh);
    for (auto& n : r.nodes)
        if (n.mesh > t.heap_mesh) --n.mesh;
    return r;
}

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    const std::string models = argc > 2 ? argv[2] : "../public/models";
    Reader r;
    {
        std::ifstream f(data + "/machines_ref.bin", std::ios::binary | std::ios::ate);
        if (!f) {
            std::printf("FATAL cannot read %s/machines_ref.bin\n", data.c_str());
            return 2;
        }
        r.b.resize(size_t(f.tellg()));
        f.seekg(0);
        f.read(r.b.data(), std::streamsize(r.b.size()));
    }
    if (r.get<uint32_t>() != 0x3148434du) {
        std::printf("FATAL bad magic\n");
        return 2;
    }
    using namespace machines;
    std::string err;
    // The rigs, in the reference's order.
    std::vector<std::pair<std::string, std::function<std::optional<Rig>()>>> rigs = {
        {"truck DT-25", [&]() -> std::optional<Rig> { auto t = load_truck_rig(models + "/truck.glb", truck_dt25(), &err); return t ? std::optional(without_heap(*t)) : std::nullopt; }},
        {"truck HT-30", [&]() -> std::optional<Rig> { auto t = load_truck_rig(models + "/truck2.glb", truck_ht30(), &err); return t ? std::optional(without_heap(*t)) : std::nullopt; }},
        {"car SC-4", [&]() -> std::optional<Rig> { auto t = load_car_rig(models + "/car.glb", car_sc4(), &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"car CW", [&]() -> std::optional<Rig> { auto t = load_car_rig(models + "/wagon.glb", car_cw(), &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"loader", [&]() -> std::optional<Rig> { auto t = load_loader_rig(models + "/loader.glb", &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"grader", [&]() -> std::optional<Rig> { auto t = load_grader_rig(models + "/grader.glb", &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"crane TC-16", [&]() -> std::optional<Rig> { auto t = load_crane_rig(models + "/crane.glb", crane_tc16(), &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"crane TC-16 hook", [&]() -> std::optional<Rig> { auto t = load_crane_rig(models + "/crane.glb", crane_tc16(), &err); return t ? std::optional(t->hook) : std::nullopt; }},
        {"crane MC-60", [&]() -> std::optional<Rig> { auto t = load_crane_rig(models + "/crane2.glb", crane_mc25(), &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"crane MC-60 hook", [&]() -> std::optional<Rig> { auto t = load_crane_rig(models + "/crane2.glb", crane_mc25(), &err); return t ? std::optional(t->hook) : std::nullopt; }},
        {"backhoe", [&]() -> std::optional<Rig> { auto t = load_backhoe_rig(models + "/backhoe.glb", &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"dozer BZ-24", [&]() -> std::optional<Rig> { auto t = load_dozer_rig(models + "/dozer.glb", dozer_bz24(), &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"dozer CZ-7", [&]() -> std::optional<Rig> { auto t = load_dozer_rig(models + "/crawler.glb", dozer_cz7(), &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"recovery", [&]() -> std::optional<Rig> { auto t = load_recovery_rig(models + "/recovery.glb", &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"recovery hook L", [&]() -> std::optional<Rig> { auto t = load_recovery_rig(models + "/recovery.glb", &err); return t ? std::optional(t->hooks[0]) : std::nullopt; }},
        {"recovery hook R", [&]() -> std::optional<Rig> { auto t = load_recovery_rig(models + "/recovery.glb", &err); return t ? std::optional(t->hooks[1]) : std::nullopt; }},
        {"transporter", [&]() -> std::optional<Rig> { auto t = load_transporter_rig(models + "/transporter.glb", &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"transporter trailer", [&]() -> std::optional<Rig> { auto t = load_transporter_rig(models + "/transporter.glb", &err); return t ? std::optional(t->trailer) : std::nullopt; }},
        {"excavator", [&]() -> std::optional<Rig> { auto t = load_excavator_rig(models + "/excavator.glb", &err); return t ? std::optional(t->rig) : std::nullopt; }},
        {"walker", {}},  // (on its legs there: the native game's is the Mk II, below)
    };
    const uint32_t n_rigs = r.get<uint32_t>();
    int fails = 0;
    if (n_rigs != rigs.size()) {
        std::printf("FATAL the reference has %u rigs, the test %zu\n", n_rigs, rigs.size());
        return 2;
    }
    for (uint32_t ri = 0; ri < n_rigs; ++ri) {
        const std::string name = r.str();
        const uint32_t nm = r.get<uint32_t>();
        const bool skip = !rigs[ri].second;
        auto rig = skip ? std::optional<Rig>(Rig{}) : rigs[ri].second();
        if (!rig) {
            std::printf("%s: FAILED to load: %s\n", name.c_str(), err.c_str());
            return 1;
        }
        rig->update_world();
        const auto order = rig->traverse_meshes();
        int bad_mat = 0, bad_matrix = 0, bad_geo = 0;
        if (order.size() != nm && !skip) std::printf("  %s: %zu meshes, the browser %u\n", name.c_str(), order.size(), nm);
        for (uint32_t k = 0; k < nm; ++k) {
            Material ref;
            ref.colour = {r.get<double>(), r.get<double>(), r.get<double>()};
            ref.roughness = r.get<double>();
            ref.metalness = r.get<double>();
            ref.opacity = r.get<double>();
            ref.transparent = r.get<uint8_t>();
            ref.vertex_colours = r.get<uint8_t>();
            ref.flat = r.get<uint8_t>();
            ref.double_sided = r.get<uint8_t>();
            const bool cast = r.get<uint8_t>(), receive = r.get<uint8_t>(), shown = r.get<uint8_t>();
            double world[16];
            for (double& e : world) e = r.get<double>();
            const uint32_t nv = r.get<uint32_t>();
            const uint64_t hp = r.get<uint64_t>(), hc = r.get<uint64_t>(), hn = r.get<uint64_t>();
            float first[9];
            for (float& f : first) f = r.get<float>();
            const uint32_t ninst = r.get<uint32_t>();
            const uint64_t hi = r.get<uint64_t>();
            if (k >= order.size()) continue;
            const Mesh& m = rig->meshes[size_t(order[k])];
            Material mine = m.material;
            mine.dark_back = false;  // a shader change, not a material field
            if (!(mine == ref) || cast != m.cast_shadow || receive != m.receive_shadow || shown != rig->shown(m.node)) {
                if (bad_mat < 3)
                    std::printf("  %s mesh %u: material differs (colour %.17g %.17g %.17g vs %.17g %.17g %.17g, rough %g/%g)\n", name.c_str(), k,
                                mine.colour.r, mine.colour.g, mine.colour.b, ref.colour.r, ref.colour.g, ref.colour.b, mine.roughness, ref.roughness);
                ++bad_mat;
            }
            const auto& w = rig->at(m.node).world.e;
            if (std::memcmp(w.data(), world, sizeof world) != 0) {
                if (bad_matrix < 3)
                    std::printf("  %s mesh %u: world matrix differs: translation (%.17g, %.17g, %.17g), browser (%.17g, %.17g, %.17g)\n",
                                name.c_str(), k, w[12], w[13], w[14], world[12], world[13], world[14]);
                ++bad_matrix;
            }
            const bool geo_ok = m.geo.vertices() == nv && fnv(m.geo.position) == hp && fnv(m.geo.colour) == hc && fnv(m.geo.normal) == hn &&
                                m.instances.size() == ninst && (ninst == 0 || fnv16(m.instances) == hi);
            if (!geo_ok) {
                if (bad_geo < 3) {
                    std::printf("  %s mesh %u: geometry differs: %u vertices (browser %u); positions %s, colours %s, normals %s\n", name.c_str(), k,
                                m.geo.vertices(), nv, fnv(m.geo.position) == hp ? "equal" : "DIFFER", fnv(m.geo.colour) == hc ? "equal" : "DIFFER",
                                fnv(m.geo.normal) == hn ? "equal" : "DIFFER");
                    auto v = [&](const std::vector<float>& a, int i) { return a.size() > size_t(i) ? a[size_t(i)] : 0.f; };
                    std::printf("    first vertex: p (%.9g %.9g %.9g) c (%.9g %.9g %.9g) n (%.9g %.9g %.9g)\n", v(m.geo.position, 0),
                                v(m.geo.position, 1), v(m.geo.position, 2), v(m.geo.colour, 0), v(m.geo.colour, 1), v(m.geo.colour, 2),
                                v(m.geo.normal, 0), v(m.geo.normal, 1), v(m.geo.normal, 2));
                    std::printf("    browser:      p (%.9g %.9g %.9g) c (%.9g %.9g %.9g) n (%.9g %.9g %.9g)\n", first[0], first[1], first[2],
                                first[3], first[4], first[5], first[6], first[7], first[8]);
                }
                ++bad_geo;
            }
        }
        if (skip) {
            std::printf("%s: the browser's only\n", name.c_str());
            continue;
        }
        std::printf("%s: %u meshes; %d differ in material, %d in place, %d in geometry\n", name.c_str(), nm, bad_mat, bad_matrix, bad_geo);
        fails += bad_mat + bad_matrix + bad_geo + (order.size() != nm);
    }
    // The fleet at its spawn spots on a plain 2 m high: all 20 machines and their 4 hooks, trailer and 3 rope sets placed,
    // each standing above the ground (the ropes, posed in world space, at the origin), every draw's matrix finite.
    {
        struct Flat {
            double height_at(double, double) const { return 2; }
        };
        auto fl = machines::build_fleet(Flat{}, models, models + "/../../native/assets/models");
        for (const auto& e : fl->errors) std::printf("  fleet: %s\n", e.c_str());
        const auto draws = fl->draws();
        size_t bad = 0, low = 0;
        for (const auto& d : draws)
            for (double v : d.world.e) bad += !std::isfinite(v);
        for (const auto& p : fl->placed) low += p.root.e[13] < 2 && p.name.find("ropes") == std::string::npos;
        std::printf("fleet: %u machines, %zu rigs placed, %zu draws (%zu not finite, %zu rigs under the ground)\n", fl->machines, fl->placed.size(),
                    draws.size(), bad, low);
        fails += int(!fl->errors.empty()) + (fl->machines != 20) + (fl->placed.size() != 28) + int(bad) + int(low) + draws.empty();
    }
    std::printf(fails ? "machines: %d FAILED\n" : "machines: all passed\n", fails);
    return fails ? 1 : 0;
}
