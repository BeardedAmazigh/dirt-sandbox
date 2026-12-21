// Rows of corn and wheat over the fields (src/props.ts Crops): where each plant stands, its turn and size, as the
// browser places them (bit for bit: the instance matrices are compared with the browser's in the props test), and
// which have been flattened where a machine drove or dug (Terrain.disturbed over 60).
#pragma once

#include "sim/three_math.hpp"
#include "terrain/js_math.hpp"
#include "terrain/mapgen.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <vector>

namespace scenery {

class Crops {
public:
    struct Plant {
        double x, z;
        size_t i;   // the vertex under it
        int mesh;   // 0 corn, 1 wheat
        int slot;   // its instance in its mesh's list
    };
    std::vector<Plant> pts;
    /// Per mesh (corn, wheat): each plant's matrix as the browser's InstancedMesh holds it (f32, column-major); a
    /// flattened plant's is all zeros (makeScale(0, 0, 0)).
    std::array<std::vector<std::array<float, 16>>, 2> matrices;

    template <class T>
    explicit Crops(const T& terrain) {
        const int V = T::N + 1;
        const three::Vec3 up{0, 1, 0};
        for (const auto& f : mapgen::fields()) {
            const int kind = f.crop == mapgen::Field::Corn ? 0 : 1;
            const double row = 0.75, along = kind == 0 ? 0.32 : 0.22;
            for (double z = f.z0 + 0.6; z < f.z1 - 0.4; z += kind == 0 ? row : row / 2) {
                for (double x = f.x0 + 0.5; x < f.x1 - 0.5; x += along) {
                    const double jx = x + (js::hash2(js::round(x * 10), js::round(z * 10)) - 0.5) * 0.12;
                    const int ix = int(js::round(T::to_grid(jx))), iz = int(js::round(T::to_grid(z)));
                    const size_t i = size_t(iz) * size_t(V) + size_t(ix);
                    if (terrain.paved(i) < 4) continue;
                    const double y = terrain.height_at(jx, z);
                    const double s = kind == 0 ? 0.85 + js::hash2(ix, iz) * 0.3 : 0.85 + js::hash2(ix, iz) * 0.35;
                    three::Quat q;
                    q.set_from_axis_angle(up, js::hash2(iz, ix) * 6.28);
                    three::Mat4 m;
                    m.compose(three::Vec3{jx, y - 0.03, z}, q, three::Vec3{s, s, s});
                    std::array<float, 16> e{};
                    for (int k = 0; k < 16; ++k) e[size_t(k)] = float(m.e[size_t(k)]);
                    const int slot = int(matrices[size_t(kind)].size());
                    matrices[size_t(kind)].push_back(e);
                    pts.push_back({jx, z, i, kind, slot});
                }
            }
        }
        for (size_t j = 0; j < pts.size(); ++j) grid_[key(pts[j].x, pts[j].z)].push_back(int(j));
        flat_.assign(pts.size(), 0);
    }

    /// Crops.onSurfaceChanged: plants on disturbed ground in the rectangle (vertices) are flattened. Whether any were.
    template <class T>
    bool on_surface_changed(const T& terrain, int x0, int z0, int x1, int z1) {
        const double C = T::CELL, H = T::HALF;
        const double wx0 = x0 * C - H, wx1 = x1 * C - H, wz0 = z0 * C - H, wz1 = z1 * C - H;
        bool touched = false;
        for (long long gx = (long long)std::floor(wx0 / 8); gx <= (long long)std::floor(wx1 / 8); ++gx)
            for (long long gz = (long long)std::floor(wz0 / 8); gz <= (long long)std::floor(wz1 / 8); ++gz) {
                const auto it = grid_.find(gx * 4096 + gz);
                if (it == grid_.end()) continue;
                for (const int j : it->second) {
                    const Plant& p = pts[size_t(j)];
                    if (p.x < wx0 || p.x > wx1 || p.z < wz0 || p.z > wz1) continue;
                    if (terrain.disturbed(p.i) > 60) {
                        if (!flat_[size_t(j)]) touched = true;
                        flat_[size_t(j)] = 1;
                        matrices[size_t(p.mesh)][size_t(p.slot)] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
                    }
                }
            }
        return touched;
    }

private:
    std::map<long long, std::vector<int>> grid_;
    std::vector<uint8_t> flat_;
    static long long key(double x, double z) { return (long long)std::floor(x / 8) * 4096 + (long long)std::floor(z / 8); }
};

}  // namespace scenery
