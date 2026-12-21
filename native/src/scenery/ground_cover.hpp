// The ground cover (src/scenery.ts Grass and Bushes), placed as the browser places it:
// - Grass: tufts on a 0.46 m grid, thinned and jittered by hash2, in a 72 m window that follows the camera
//   (re-seeded once the view has moved 12 m: deterministic per spot, so nothing shifts), none on bare,
//   disturbed, paved or wet ground nor on steps; each tinted (drier, straw-coloured in the dry patches); about
//   one in fourteen with a wild flower beside it, its petals coloured by patch. At most 26000 tufts and 3120
//   flowers.
// - Bushes: up to 1300 low shrubs along the forest edges and in the meadows (rng 77), placed once.
// Where a machine drives or digs (Terrain.disturbed over 100) the tufts, flowers and bushes go; tufts left
// standing follow the ground's height. The renderer draws them through the props' instance path.
#pragma once

#include "sim/three_math.hpp"
#include "terrain/js_math.hpp"
#include "terrain/mapgen.hpp"
#include "scenery/forest.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace scenery {

class GroundCover {
public:
    static constexpr double WIN = 72, STEP = 0.46;
    static constexpr size_t CAP = 26000, FLOWER_CAP = 3120;  // Grass's cap and ceil(cap * 0.12)
    static constexpr size_t BUSH_CAP = 1300;
    struct Item {
        three::Mat4 m;
        float r = 1, g = 1, b = 1;
        double x = 0, z = 0;
        size_t i = 0;  // the vertex under it
        bool hidden = false;
    };
    std::vector<Item> grass, flowers, bushes;
    double density = 1;  // share of the tufts drawn (the quality presets: 1, 0.65, 0.4)

    template <class T>
    explicit GroundCover(const T& t) {
        place_bushes(t);
    }

    /// Grass.update: re-seeds the tufts when the view has moved 12 m from the window's centre; true if it did.
    template <class T>
    bool update(const T& t, double vx, double vz) {
        if (std::hypot(vx - cx_, vz - cz_) <= 12) return false;
        fill(t, vx, vz);
        return true;
    }
    /// Forget the window (a density change): the next update re-seeds.
    void reseed() { cx_ = cz_ = 1e9; }

    /// onSurfaceChanged over the vertex rectangle [x0, x1] x [z0, z1]: true if anything changed.
    template <class T>
    bool on_surface_changed(const T& t, int x0, int z0, int x1, int z1) {
        const double wx0 = x0 * T::CELL - T::HALF, wx1 = x1 * T::CELL - T::HALF, wz0 = z0 * T::CELL - T::HALF, wz1 = z1 * T::CELL - T::HALF;
        bool any = false;
        for (auto& g : grass) {
            if (g.x < wx0 || g.x > wx1 || g.z < wz0 || g.z > wz1) continue;
            if (t.disturbed(g.i) > 100) g.hidden = true;
            else g.m.e[13] = t.height_at(g.x, g.z) - 0.02;
            any = true;
        }
        for (auto* list : {&flowers, &bushes})
            for (auto& f : *list) {
                if (f.hidden || f.x < wx0 || f.x > wx1 || f.z < wz0 || f.z > wz1) continue;
                if (t.disturbed(f.i) > 100) {
                    f.hidden = true;
                    any = true;
                }
            }
        return any;
    }

private:
    double cx_ = 1e9, cz_ = 1e9;

    /// The petals (Grass.PETALS), three.js linear values of '#f4f1e6', '#f2d544', '#b98be0', '#e4574b',
    /// '#f6f0a0', '#ffffff'.
    static three::Vec3 petal(int k) {
        static const uint32_t hex[6] = {0xf4f1e6, 0xf2d544, 0xb98be0, 0xe4574b, 0xf6f0a0, 0xffffff};
        auto lin = [](double c) { return c < 0.04045 ? c * 0.0773993808 : std::pow(c * 0.9478672986 + 0.0521327014, 2.4); };
        const uint32_t h = hex[k];
        return {lin(((h >> 16) & 255) / 255.0), lin(((h >> 8) & 255) / 255.0), lin((h & 255) / 255.0)};
    }

    template <class T>
    void fill(const T& t, double cx, double cz) {
        cx_ = cx;
        cz_ = cz;
        grass.clear();
        flowers.clear();
        const double W = WIN / 2, sp = STEP;
        const int V = T::N + 1;
        const three::Vec3 up{0, 1, 0};
        const int gx0 = int(std::ceil((cx - W) / sp)), gx1 = int(std::floor((cx + W) / sp));
        const int gz0 = int(std::ceil((cz - W) / sp)), gz1 = int(std::floor((cz + W) / sp));
        for (int gz = gz0; gz <= gz1 && grass.size() < CAP; ++gz) {
            for (int gx = gx0; gx <= gx1 && grass.size() < CAP; ++gx) {
                const double h1 = js::hash2(gx, gz), h2 = js::hash2(gx + 7919, gz - 104729);
                if (h1 > 0.62) continue;  // thin the grid so it never reads as rows
                if (density < 1 && js::hash2(gx * 5 + 3, gz * 11 - 7) > density) continue;
                const double x = (gx + h2 - 0.5) * sp, z = (gz + h1 * 1.6 - 0.5) * sp;
                if (!T::in_bounds(x, z, 1)) continue;
                const int ix = int(js::round(T::to_grid(x))), iz = int(js::round(T::to_grid(z)));
                const size_t i = size_t(iz) * size_t(V) + size_t(ix);
                if (t.topsoil(i) < 0.2 || t.disturbed(i) > 100) continue;
                if (t.paved(i) && t.paved_k(i) > 40) continue;
                if (t.sand(i) > 110 && h1 > 0.62 * (1 - t.sand(i) / 300.0)) continue;  // sparse marram on the sand
                const double y = t.height_at(x, z);
                if (y < t.water(i) + 0.5) continue;
                if (std::fabs(t.height_at(x + 0.5, z) - y) + std::fabs(t.height_at(x, z + 0.5) - y) > 0.6) continue;
                if (mapgen::fbm(x * 0.08, z * 0.08, 2) < -0.35) continue;
                const double sc = 0.6 + h2 * 0.7;
                three::Quat q;
                q.set_from_axis_angle(up, h1 * 40);
                Item g;
                g.m.compose(three::Vec3{x, y - 0.02, z}, q, three::Vec3{sc, sc * (0.8 + js::hash2(gx * 3, gz) * 0.6), sc});
                // Tint: drier, straw-coloured tufts in the dry patches, a little variety everywhere.
                const double d = mapgen::fbm((x + T::HALF) * 0.018 + 13, (z + T::HALF) * 0.018 - 5, 3) * 0.5 + 0.5;
                const double dt = std::clamp((d - 0.55) / 0.3, 0.0, 1.0), dry = dt * dt * (3 - 2 * dt);
                const double v = 0.88 + js::hash2(gx * 5, gz * 3) * 0.22;
                g.r = float(v * (1 + dry * 0.35));
                g.g = float(v * (1 + dry * 0.12));
                g.b = float(v * (1 - dry * 0.3));
                g.x = x;
                g.z = z;
                g.i = i;
                if (js::hash2(gx * 11, gz * 17) < 0.07 && flowers.size() < FLOWER_CAP) {
                    const double fs = 0.8 + h1 * 0.6;
                    Item f;
                    f.m.compose(three::Vec3{x + 0.08, y - 0.02, z}, q, three::Vec3{fs, fs, fs});
                    const int patch = int(std::floor(mapgen::fbm(x * 0.05 + 3, z * 0.05, 2) * 3 + 3 + js::hash2(gx, gz * 7) * 1.4)) % 6;
                    const three::Vec3 c = petal(patch < 0 ? patch + 6 : patch);
                    f.r = float(c.x);
                    f.g = float(c.y);
                    f.b = float(c.z);
                    f.x = x;
                    f.z = z;
                    f.i = i;
                    flowers.push_back(f);
                }
                grass.push_back(g);
            }
        }
    }

    template <class T>
    void place_bushes(const T& t) {
        Rng r(77);
        const int V = T::N + 1;
        const three::Vec3 up{0, 1, 0};
        const double M = mapgen::MAP_HALF - 4;
        for (int k = 0; k < 9000 && bushes.size() < BUSH_CAP; ++k) {
            const double x = (r() * 2 - 1) * M, z = (r() * 2 - 1) * M;
            if (std::hypot(x - 4, z - 6) < 38) continue;
            const double dens = mapgen::fbm(x * 0.018 + 9, z * 0.018 - 4, 3);
            if (dens < 0.0 || dens > 0.4) continue;  // forest edges
            const double y = t.height_at(x, z);
            const double sl = std::hypot(t.height_at(x + 1, z) - t.height_at(x - 1, z), t.height_at(x, z + 1) - t.height_at(x, z - 1)) / 2;
            if (!mapgen::fertile(x, z, y, sl)) continue;
            const size_t i = size_t(js::round(T::to_grid(z))) * size_t(V) + size_t(js::round(T::to_grid(x)));
            if (t.topsoil(i) < 0.3) continue;
            const double s = 0.7 + r() * 0.8;
            three::Quat q;
            q.set_from_axis_angle(up, r() * 6.28);
            const double sy = s * (0.8 + r() * 0.4);
            Item b;
            b.m.compose(three::Vec3{x, y - 0.1, z}, q, three::Vec3{s, sy, s});
            b.x = x;
            b.z = z;
            b.i = i;
            bushes.push_back(b);
        }
    }
};

}  // namespace scenery
