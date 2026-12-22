// The 3D view's CPU side (Phase 6.1): half floats, the packed ground colours, the camera and projection,
// and the browser's ground chunks (levels of detail, index layout).
#include "core/jobs.hpp"
#include "render/view.hpp"
#include "terrain/ground_colours.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

#include <cmath>
#include <cstdio>
#include <format>
#include <memory>
#include <random>
#include <string>

namespace {
int fails = 0;
void expect(bool ok, const std::string& what) {
    if (!ok) {
        std::printf("FAIL %s\n", what.c_str());
        ++fails;
    }
}
}  // namespace

int main() {
    using terrain::f16_to_f32;
    using terrain::f32_to_f16;

    // ---- Half floats: every half survives the round trip, and floats round to the nearest half (ties even).
    {
        int bad = 0;
        for (uint32_t h = 0; h < 0x10000; ++h) {
            if ((h & 0x7c00) == 0x7c00 && (h & 0x3ff)) continue;  // NaN
            if (f32_to_f16(f16_to_f32(uint16_t(h))) != h) ++bad;
        }
        expect(bad == 0, std::format("{} halves change in a round trip", bad));
        std::mt19937 rng(7);
        std::uniform_real_distribution<float> e(-26, 16);
        bad = 0;
        for (int k = 0; k < 200000; ++k) {
            const float f = std::ldexp(1.f + float(rng() % 8388608) / 8388608.f, int(e(rng))) * (rng() & 1 ? -1.f : 1.f);
            const uint16_t h = f32_to_f16(f);
            if ((h & 0x7c00) == 0x7c00) {
                if (std::fabs(f) < 65520.f) ++bad;
                continue;
            }
            const double d = std::fabs(double(f) - f16_to_f32(h));
            const uint16_t up = uint16_t(h + 1), down = uint16_t(h - 1);
            const double du = (up & 0x7c00) == 0x7c00 ? 1e30 : std::fabs(double(f) - f16_to_f32(up));
            const double dd = (h & 0x7fff) == 0 ? 1e30 : std::fabs(double(f) - f16_to_f32(down));
            if (d > du || d > dd || ((d == du || d == dd) && (h & 1))) ++bad;
        }
        expect(bad == 0, std::format("{} of 200000 floats not rounded to the nearest half", bad));
        expect(f32_to_f16(1.f) == 0x3c00 && f32_to_f16(0.5f) == 0x3800 && f32_to_f16(65504.f) == 0x7bff &&
                   f32_to_f16(-2.f) == 0xc000 && f32_to_f16(0.f) == 0 && f32_to_f16(std::ldexp(1.f, -24)) == 1,
               "half constants");
        std::printf("half floats: round trip and rounding checked\n");
    }

    // ---- The camera: the target in the middle of the picture, depth 1 at the near plane and 0 at the far one.
    {
        const render::Vec3 eye{10, 20, 30}, target{-5, 2, 4};
        const auto cam = render::Camera::look_at(eye, target, 1.5);
        const auto m = cam.view_proj();
        auto ndc = [&](const render::Vec3& p) {
            const auto c = m.apply(p);
            return std::array<double, 4>{c[0] / c[3], c[1] / c[3], c[2] / c[3], c[3]};
        };
        const auto t = ndc(target);
        expect(std::fabs(t[0]) < 1e-5 && std::fabs(t[1]) < 1e-5, std::format("target at ({}, {})", t[0], t[1]));
        const auto n = ndc(eye + cam.forward * cam.near_m), f = ndc(eye + cam.forward * cam.far_m);
        expect(std::fabs(n[2] - 1) < 1e-4 && std::fabs(f[2]) < 1e-4, std::format("depth near {} far {}", n[2], f[2]));
        expect(std::fabs(t[3] - std::sqrt(render::dot(target - eye, target - eye))) < 1e-3, "w is the distance along the view");
        const auto r = ndc(target + cam.right), u = ndc(target + render::Vec3{0, 1, 0});
        expect(r[0] > 0 && std::fabs(r[1]) < 1e-5 && u[1] > 0, "right is +x and up is +y");
        // The edge of the picture is at the lens's half angle.
        const double d = 10, h = d * cam.tan_half();
        const auto top = ndc(eye + cam.forward * d + cam.up * h), side = ndc(eye + cam.forward * d + cam.right * (h * cam.aspect));
        expect(std::fabs(top[1] - 1) < 1e-4 && std::fabs(side[0] - 1) < 1e-4, "field of view");

        const render::Frustum fr(m);
        expect(fr.overlaps(target - render::Vec3{1, 1, 1}, target + render::Vec3{1, 1, 1}), "the target's box is in view");
        const auto behind = eye - cam.forward * 20;
        expect(!fr.overlaps(behind - render::Vec3{1, 1, 1}, behind + render::Vec3{1, 1, 1}), "a box behind the eye is not");
        const auto beyond = eye + cam.forward * 2000;
        expect(!fr.overlaps(beyond - render::Vec3{1, 1, 1}, beyond + render::Vec3{1, 1, 1}), "nor one past the far plane");
        const auto aside = eye + cam.forward * 10 + cam.right * 100;
        expect(!fr.overlaps(aside - render::Vec3{1, 1, 1}, aside + render::Vec3{1, 1, 1}), "nor one far to the side");
        expect(fr.overlaps(eye - render::Vec3{1, 1, 1}, eye + render::Vec3{1, 1, 1}), "a box round the eye is");

        // The sun's shadow camera: the target in the middle at its distance, the box's edges at +-1.
        {
            const render::Vec3 sun_eye = target + render::Vec3{-55, 48, 38};
            const auto L = render::light_view_proj(sun_eye, target, 45, 1, 220);
            const auto lt = L.apply(target);
            const double dist = std::sqrt(55.0 * 55 + 48 * 48 + 38 * 38);
            expect(std::fabs(lt[0]) < 1e-5 && std::fabs(lt[1]) < 1e-5 && std::fabs(lt[3] - 1) < 1e-9, "light: target in the middle");
            expect(std::fabs(lt[2] - (dist - 1) / 219) < 1e-6, std::format("light depth {}", lt[2]));
            const auto lc = render::Camera::look_at(sun_eye, target, 1);
            const auto edge = L.apply(target + lc.right * 45 + lc.up * 45);
            expect(std::fabs(edge[0] - 1) < 1e-5 && std::fabs(edge[1] - 1) < 1e-5, "light: box edges");
            const render::Frustum lf(L);
            expect(lf.overlaps(target - render::Vec3{1, 1, 1}, target + render::Vec3{1, 1, 1}), "light: target in its box");
            const auto far_side = target + lc.right * 60;
            expect(!lf.overlaps(far_side - render::Vec3{1, 1, 1}, far_side + render::Vec3{1, 1, 1}), "light: outside its box");
        }

        render::OrbitCamera o;
        o.target = {1, 2, 3};
        const auto e = o.eye([](double, double) { return -1e9; });
        expect(std::fabs(std::sqrt(render::dot(e - o.target, e - o.target)) - 15) < 1e-9, "orbit distance");
        expect(o.eye([](double, double) { return 100.0; }).y == 100.8, "the eye stays above the ground");
        o.orbit(0, 1e6, -1e6);
        expect(o.pitch == 1.35 && o.dist == 5, "orbit clamps");
        std::printf("camera: projection, reversed depth and the orbit checked\n");
    }

    // ---- Chunks: levels of detail by distance, and the browser's index layout.
    {
        using T = terrain::CompactTerrain;
        const int chunks = T::N / render::kChunkCells;
        expect(chunks == 32, "32 chunks a side");
        int counts[4] = {};
        for (int c = 0; c < chunks * chunks; ++c) ++counts[render::chunk_lod(c % chunks, c / chunks, 4, 6, T::CELL, T::HALF)];
        // From (4, 6): chunks within 24 m of their nearest corner at full detail, and so on.
        expect(counts[0] > 0 && counts[1] > counts[0] && counts[3] > counts[2], std::format("levels {} {} {} {}", counts[0], counts[1], counts[2], counts[3]));
        expect(render::chunk_lod(16, 16, 0, 0, T::CELL, T::HALF) == 0 && render::chunk_lod(0, 0, 0, 0, T::CELL, T::HALF) == 3, "near and far");
        for (int lod = 0; lod < 4; ++lod) {
            const int n = render::kChunkCells / render::kLodSteps[size_t(lod)];
            const auto idx = render::chunk_index(n);
            int top = 0;
            for (auto i : idx) top = std::max(top, int(i));
            expect(idx.size() == size_t(n) * n * 6 + size_t(4) * n * 12, std::format("LOD {}: {} indices", lod, idx.size()));
            expect(top == render::chunk_vertices(n) - 1, std::format("LOD {}: highest index {}", lod, top));
        }
        std::printf("chunks: levels from (4, 6): %d %d %d %d\n", counts[0], counts[1], counts[2], counts[3]);
    }

    // ---- Packed colours: what build writes is ground_colour, packed, on any number of threads.
    {
        using T = terrain::CompactTerrain;
        core::Jobs jobs;
        T t{terrain::CompactStore(mapgen::build_map(&jobs))};
        auto threaded = std::make_unique<terrain::GroundColours<T>>();
        threaded->build(t, 600, 700, 900, 1100, &jobs);
        terrain::colour::NoiseCache cache(size_t(T::V) * T::V);
        int bad = 0, worst_ulp = 0;
        double worst = 0;
        for (int iz = 700; iz <= 1100; ++iz)
            for (int ix = 600; ix <= 900; ++ix) {
                const auto c = terrain::ground_colour(t, cache, ix, iz);
                const auto& p = threaded->at(ix, iz);
                const auto q = terrain::pack(c);
                if (p.x != q.x || p.y != q.y) ++bad;
                const float r = f16_to_f32(uint16_t(p.x & 0xffff)), g = f16_to_f32(uint16_t(p.x >> 16)), b = f16_to_f32(uint16_t(p.y & 0xffff));
                worst = std::max({worst, std::fabs(double(r) - c.r), std::fabs(double(g) - c.g), std::fabs(double(b) - c.b)});
                const int loose = int((p.y >> 16) & 255), bare = int((p.y >> 24) & 127), rocky = int(p.y >> 31);
                worst_ulp = std::max({worst_ulp, std::abs(loose - int(std::lround(c.loose * 255))), std::abs(bare - int(std::lround(c.bare * 127)))});
                if (rocky != (c.rocky > 0.5f)) ++bad;
            }
        expect(bad == 0, std::format("{} packed colours differ between threads and one", bad));
        expect(worst < 2.5e-4 && worst_ulp == 0, std::format("packing error {} (colour), {} (looseness, bare)", worst, worst_ulp));
        expect(threaded->at(599, 800).x == 0 && threaded->at(901, 800).x == 0, "nothing written outside the rectangle");
        std::printf("packed colours: 301 x 401 vertices on %u threads equal one thread; worst colour error %.2g\n", jobs.threads(), worst);
    }

    std::printf(fails ? "render: %d FAILED\n" : "render: all passed\n", fails);
    return fails ? 1 : 0;
}
