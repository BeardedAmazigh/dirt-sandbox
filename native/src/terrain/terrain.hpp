// The browser's terrain (src/terrain.ts) without its drawing and its physics collider: the ground's
// fields and every function that reads or edits them, ported line for line so that the results are the
// same to the bit (tests/terrain_tests.cpp checks this against the browser's own Terrain on the
// generated map). Templated on the storage layout (terrain_store.hpp), so the compact layout runs the
// very same code.
//
// Arithmetic is in doubles over float storage, as JavaScript does; build without FMA contraction.
#pragma once

#include "terrain/ground.hpp"
#include "terrain/js_math.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain_store.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace terrain {

/// What a dozer blade's sweep reports (as the browser's BladeCut).
struct BladeCut {
    double loose = 0, native = 0, area_native = 0, area_loose = 0, heap = 0, on_rock = 0, nx = 0, nz = 0, nv = 0;
};

template <class Store>
class TerrainT {
public:
    static constexpr int N = 2048, V = N + 1;
    static constexpr double CELL = 0.25, HALF = N * CELL / 2;
    static constexpr int RB = 32, RBS = N / RB;      // relaxation blocks
    static constexpr int TILE = 64, TILES = N / TILE;  // physics collider tiles

    explicit TerrainT(Store s) : s_(std::move(s)) {
        rock_ = s_.rock(); soil_ = s_.soil(); loose_ = s_.loose(); disturbed_ = s_.disturbed(); pressed_ = s_.pressed();
        bed_ = s_.bed();
        relax_rect_.fill({-1, -1, -1, -1});
        relax_scan_.fill({-1, -1, -1, -1});
        block_ver_.fill(0);
        tile_dirty_.fill(1);
    }

    Store& store() { return s_; }
    const Store& store() const { return s_; }

    // ---- the fields, as the browser's arrays
    size_t index(int ix, int iz) const { return size_t(iz) * V + size_t(ix); }
    float rock(size_t i) const { return rock_[i]; }
    float bed(size_t i) const { return bed_[i]; }
    float soil(size_t i) const { return soil_[i]; }
    float loose(size_t i) const { return loose_[i]; }
    uint8_t disturbed(size_t i) const { return disturbed_[i]; }
    uint8_t pressed(size_t i) const { return pressed_[i]; }
    float fresh(size_t i) const { return s_.fresh(i); }
    float water(size_t i) const { return s_.water(i); }
    uint8_t paved(size_t i) const { return s_.paved(i); }
    uint8_t paved_k(size_t i) const { return s_.paved_k(i); }
    uint8_t sand(size_t i) const { return s_.sand(i); }

    double height(size_t i) const { return double(rock_[i]) + double(soil_[i]) + double(loose_[i]); }
    double topsoil(size_t i) const { return std::fmax(0.0, double(rock_[i]) + double(soil_[i]) - double(bed_[i])); }
    static double to_grid(double x) { return (x + HALF) / CELL; }

    /// Whether vertex (ix, iz) is under water (the water simulation says): loose soil there slumps as mud.
    std::function<bool(int, int)> submerged;
    /// Native (compact) soil volume removed by the last take().
    double last_native = 0;

    double take(int ix, int iz, double depth) {
        last_native = 0;
        if (ix < 1 || iz < 1 || ix > N - 1 || iz > N - 1 || depth <= 0) return 0;
        const size_t i = index(ix, iz);
        const double from_loose = std::fmin(loose_[i], depth);
        loose_[i] = float(loose_[i] - from_loose);
        const double from_soil = std::fmin(soil_[i], depth - from_loose);
        soil_[i] = float(soil_[i] - from_soil);
        const double took = from_loose + from_soil;
        last_native = from_soil * CELL * CELL;
        if (took <= 0) return 0;
        if (from_soil > 0) s_.set_fresh(i);
        disturb(ix, iz, 255, 140);
        mark_dirty(ix, iz);
        return took * CELL * CELL;
    }

    /// The rock breaker's: rock at a vertex broken out `depth` deep (m), what lies on it coming down with it. Volume (m³).
    double crumble(int ix, int iz, double depth) {
        if (ix < 2 || iz < 2 || ix > N - 2 || iz > N - 2 || depth <= 0) return 0;
        const size_t i = index(ix, iz);
        rock_[i] = float(rock_[i] - depth);
        mark_dirty(ix, iz);
        return depth * CELL * CELL;
    }

    /// The vertex rectangle changed since the last call (for GPU copies of the heights); clears it.
    std::optional<std::array<int, 4>> take_gpu_rect() {
        if (g_[2] < 0) return std::nullopt;
        const std::array<int, 4> r{g_[0], g_[1], g_[2], g_[3]};
        g_ = {V, V, -1, -1};
        return r;
    }
    /// The vertex rectangle whose surface changed since the last call (drawing, grass); clears it.
    std::optional<std::array<int, 4>> take_surface_rect() {
        if (sf_[2] < 0) return std::nullopt;
        const std::array<int, 4> r{sf_[0], sf_[1], sf_[2], sf_[3]};
        sf_ = {V, V, -1, -1};
        return r;
    }
    /// Collider tiles (64 cells) touched since the last call; clears the flags.
    /// Whether any collider tile changed (the browser's `colliderDirty`, set with every tile mark).
    bool tiles_dirty() const {
        for (const uint8_t d : tile_dirty_)
            if (d) return true;
        return false;
    }
    std::vector<int> take_dirty_tiles() {
        std::vector<int> out;
        for (int t = 0; t < TILES * TILES; ++t)
            if (tile_dirty_[size_t(t)]) { out.push_back(t); tile_dirty_[size_t(t)] = 0; }
        return out;
    }

    /// Multiplayer (net/terrain_sync.hpp): vertex (ix, iz) set to the host's values and marked as changed, so it
    /// is drawn, collided with and run over by the water like any cut. `fresh` only ever sets (it never decays).
    void set_vertex(int ix, int iz, float rock, float soil, float loose, uint8_t disturbed, uint8_t pressed, bool fresh) {
        const size_t i = index(ix, iz);
        if (rock_[i] == rock && soil_[i] == soil && loose_[i] == loose && disturbed_[i] == disturbed && pressed_[i] == pressed &&
            (!fresh || s_.fresh(i) != 0.f))
            return;
        rock_[i] = rock;
        soil_[i] = soil;
        loose_[i] = loose;
        disturbed_[i] = disturbed;
        pressed_[i] = pressed;
        if (fresh) s_.set_fresh(i);
        mark_dirty(ix, iz);
    }

    double height_at(double x, double z) const {
        const double gx = js::clamp(to_grid(x), 0, N - 1e-4), gz = js::clamp(to_grid(z), 0, N - 1e-4);
        const int ix = int(std::floor(gx)), iz = int(std::floor(gz));
        const double fx = gx - ix, fz = gz - iz;
        const size_t i = index(ix, iz);
        const double h00 = height(i), h10 = height(i + 1), h01 = height(i + V), h11 = height(i + V + 1);
        return (h00 * (1 - fx) + h10 * fx) * (1 - fz) + (h01 * (1 - fx) + h11 * fx) * fz;
    }
    double rock_at(double x, double z) const {
        const int ix = int(js::round(js::clamp(to_grid(x), 0, N))), iz = int(js::round(js::clamp(to_grid(z), 0, N)));
        return rock_[index(ix, iz)];
    }
    /// Whether the map puts rock within `depth` of the starting surface, height `y` here. On the browser's map that is the
    /// undiggable rock itself; the game's map digs through it, and keeps where it was in `bed`.
    bool rocky_at(double x, double z, double y, double depth) const {
        const int ix = int(js::round(js::clamp(to_grid(x), 0, N))), iz = int(js::round(js::clamp(to_grid(z), 0, N)));
        const size_t i = index(ix, iz);
        if (!mapgen::highland()) return rock_[i] > y - depth;
        return height(i) - bed_[i] < 0.05 && bed_[i] > y - depth;
    }
    double water_at(double x, double z) const {
        const int ix = int(js::round(js::clamp(to_grid(x), 0, N))), iz = int(js::round(js::clamp(to_grid(z), 0, N)));
        return s_.water(index(ix, iz));
    }
    static bool in_bounds(double x, double z, double margin = 1) {
        return std::fabs(x) < HALF - margin && std::fabs(z) < HALF - margin;
    }

    double cut(double cx, double cz, double dir_x, double dir_z, double half_width, double half_len, double floor_y,
               double max_volume) {
        if (max_volume <= 0) return 0;
        const double r = js::hypot({half_width, half_len});
        const int ix0 = std::max(1, int(std::floor(to_grid(cx - r)))), ix1 = std::min(N - 1, int(std::ceil(to_grid(cx + r))));
        const int iz0 = std::max(1, int(std::floor(to_grid(cz - r)))), iz1 = std::min(N - 1, int(std::ceil(to_grid(cz + r))));
        const double area = CELL * CELL;
        double removed = 0;
        for (int iz = iz0; iz <= iz1; ++iz)
            for (int ix = ix0; ix <= ix1; ++ix) {
                const double x = ix * CELL - HALF - cx, z = iz * CELL - HALF - cz;
                const double along = x * dir_x + z * dir_z;
                const double side = -x * dir_z + z * dir_x;
                if (std::fabs(along) > half_len || std::fabs(side) > half_width) continue;
                const size_t i = index(ix, iz);
                const double h = height(i);
                if (h <= floor_y) continue;
                double depth = std::fmin(h - floor_y, 0.12);
                const double room = (max_volume - removed) / area;
                if (room <= 0) return removed;
                depth = std::fmin(depth, room);
                const double from_loose = std::fmin(loose_[i], depth);
                loose_[i] = float(loose_[i] - from_loose);
                const double from_soil = std::fmin(soil_[i], depth - from_loose);
                soil_[i] = float(soil_[i] - from_soil);
                const double took = from_loose + from_soil;
                if (took <= 0) continue;
                removed += took * area;
                if (from_soil > 0) s_.set_fresh(i);
                disturb(ix, iz, 255, 140);
                mark_dirty(ix, iz);
            }
        return removed;
    }

    void deposit(double x, double z, double volume) {
        const int gx = int(js::round(to_grid(x))), gz = int(js::round(to_grid(z)));
        if (gx < 1 || gz < 1 || gx > N - 1 || gz > N - 1) return;
        static constexpr double w[3] = {0.25, 0.5, 0.25};
        const double h = volume / (CELL * CELL);
        for (int dz = -1; dz <= 1; ++dz)
            for (int dx = -1; dx <= 1; ++dx) {
                const int ix = gx + dx, iz = gz + dz;
                const size_t i = index(ix, iz);
                loose_[i] = float(loose_[i] + h * w[dx + 1] * w[dz + 1]);
                disturb(ix, iz, 255, 110);
                mark_dirty(ix, iz);
            }
    }

    void deposit_at(double x, double z, double volume) {
        const double gx = js::clamp(to_grid(x), 1, N - 1.001), gz = js::clamp(to_grid(z), 1, N - 1.001);
        const int ix = int(std::floor(gx)), iz = int(std::floor(gz));
        const double fx = gx - ix, fz = gz - iz;
        const double h = volume / (CELL * CELL);
        const double ws[4] = {(1 - fx) * (1 - fz), fx * (1 - fz), (1 - fx) * fz, fx * fz};
        static constexpr int ofs[4][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 1}};
        const bool little = volume < 0.02;
        for (int k = 0; k < 4; ++k) {
            const int jx = ix + ofs[k][0], jz = iz + ofs[k][1];
            const size_t j = index(jx, jz);
            loose_[j] = float(loose_[j] + h * ws[k]);
            if (little) {
                if (ws[k] > 0.25) {
                    disturbed_[j] = uint8_t(std::min(255, disturbed_[j] + 90));
                    mark_dirty(jx, jz);
                } else {
                    mark_dirty(jx, jz);
                }
            } else {
                disturb(jx, jz, 255, 110);
                mark_dirty(jx, jz);
            }
        }
    }

    double loosen(double x, double z, double floor_y) {
        const int ix = int(js::round(to_grid(x))), iz = int(js::round(to_grid(z)));
        if (ix < 1 || iz < 1 || ix > N - 1 || iz > N - 1) return 0;
        const size_t i = index(ix, iz);
        const double m = std::fmin(soil_[i], double(rock_[i]) + double(soil_[i]) - floor_y);
        if (m <= 0.005) return 0;
        soil_[i] = float(soil_[i] - m);
        loose_[i] = float(loose_[i] + m);
        disturb(ix, iz, 255, 120);
        mark_dirty(ix, iz);
        return m * CELL * CELL;
    }

    /// `wing_from`, `wing_out`: a U-blade's wings (the native game's own): beyond wing_from from its middle the edge runs
    /// forward, wing_out ahead at its ends. Without them, the browser's straight blade.
    void blade_cut(double cx, double cz, double fx, double fz, double half_w, double back, double edge_y, double slope,
                   double top_y, double dir, BladeCut& out, double wing_from = 1e9, double wing_out = 0) {
        out = {};
        const double sx = -fz, sz = fx, area = CELL * CELL;
        const double reach = back + 3.6, r = js::hypot({half_w + 0.6, reach + wing_out});
        const int ix0 = std::max(2, int(std::floor(to_grid(cx - r)))), ix1 = std::min(N - 2, int(std::ceil(to_grid(cx + r))));
        const int iz0 = std::max(2, int(std::floor(to_grid(cz - r)))), iz1 = std::min(N - 2, int(std::ceil(to_grid(cz + r))));
        if (ix0 > ix1 || iz0 > iz1) return;
        blade_seq_ = (blade_seq_ + 1) & 1023;
        for (int iz = iz0; iz <= iz1; ++iz)
            for (int ix = ix0; ix <= ix1; ++ix) {
                const double x = ix * CELL - HALF - cx, z = iz * CELL - HALF - cz;
                const double side = x * sx + z * sz;
                const double wing = std::fabs(side) > wing_from ? std::fmin(1.0, (std::fabs(side) - wing_from) / (half_w - wing_from)) * wing_out : 0;
                const double along = x * fx + z * fz - wing;
                if (along < -back - 0.05 || along > reach || std::fabs(side) > half_w + 0.5) continue;
                const size_t i = index(ix, iz);
                const double e = edge_y + slope * js::clamp(side, -half_w, half_w);
                const double rk = rock_[i], sl = soil_[i], ls = loose_[i];
                const double h = rk + sl + ls;
                if (along > 0.05) {
                    if (std::fabs(side) > half_w) continue;
                    if (along < 0.45) {
                        const double native = rk + sl;
                        const double depth_n = std::fmax(0.0, native - std::fmax(e, rk));
                        const double depth_l = std::fmax(0.0, std::fmin(ls, h - std::fmax(e, native)));
                        out.area_native += depth_n * CELL / 2;
                        out.area_loose += depth_l * CELL / 2;
                        if (rk > e + 0.02) out.on_rock = std::fmax(out.on_rock, rk - e);
                    }
                    out.heap += std::fmax(0.0, std::fmin(ls, h - e)) * area;
                    continue;
                }
                if (std::fabs(side) > half_w) continue;
                const double floor = std::fmax(e, rk);
                if (h <= floor + 0.003) continue;
                const double depth = h - floor;
                const double from_loose = std::fmin(loose_[i], depth);
                loose_[i] = float(loose_[i] - from_loose);
                const double from_soil = std::fmin(soil_[i], depth - from_loose);
                soil_[i] = float(soil_[i] - from_soil);
                const double took = (from_loose + from_soil) * area;
                if (took <= 0) continue;
                out.loose += from_loose * area;
                out.native += from_soil * area;
                if (from_soil > 0) {
                    s_.set_fresh(i);
                    out.nx += (ix * CELL - HALF) * from_soil * area;
                    out.nz += (iz * CELL - HALF) * from_soil * area;
                    out.nv += from_soil * area;
                }
                disturb(ix, iz, 255, 140);
                mark_dirty(ix, iz);
                const double j = js::hash2(double(ix * 7 + blade_seq_), double(iz * 13 - blade_seq_));
                const double s = std::fabs(side) > half_w - 0.5 ? side * 0.9 : side;
                double a = (dir >= 0 ? 0.3 + j * 0.9 : -back - 0.3 - j * 0.6) + wing;
                double px = cx + fx * a + sx * s, pz = cz + fz * a + sz * s;
                if (dir >= 0 && height_at(px, pz) > top_y) {
                    const double o = (side >= 0 ? 1 : -1) * (half_w + 0.35 + j * 0.7);
                    a = 0.1 - j * 0.8 + wing;
                    px = cx + fx * a + sx * o;
                    pz = cz + fz * a + sz * o;
                }
                deposit_at(px, pz, took);
            }
    }

    double press(double cx, double cz, double dir_x, double dir_z, double half_width, double half_len, double depth,
                 double rate) {
        const int want = int(std::fmin(250, js::round(depth * 1000)));
        if (want <= 0) return 0;
        const double r = js::hypot({half_width, half_len});
        const int ix0 = std::max(1, int(std::floor(to_grid(cx - r)))), ix1 = std::min(N - 1, int(std::ceil(to_grid(cx + r))));
        const int iz0 = std::max(1, int(std::floor(to_grid(cz - r)))), iz1 = std::min(N - 1, int(std::ceil(to_grid(cz + r))));
        double moved = 0;
        for (int iz = iz0; iz <= iz1; ++iz)
            for (int ix = ix0; ix <= ix1; ++ix) {
                const double x = ix * CELL - HALF - cx, z = iz * CELL - HALF - cz;
                if (std::fabs(x * dir_x + z * dir_z) > half_len || std::fabs(-x * dir_z + z * dir_x) > half_width) continue;
                const size_t i = index(ix, iz);
                if (pressed_[i] >= want || loose_[i] > 0.06) continue;
                const uint8_t pv = s_.paved(i);
                if (mapgen::hard_paved(pv) && s_.paved_k(i) > 120) continue;
                const double d = std::fmin(std::fmin((want - pressed_[i]) / 1000.0, rate), double(soil_[i]));
                const int mm = int(js::round(d * 1000));
                if (mm < 1) continue;
                const double al = x * dir_x + z * dir_z, o = half_width + CELL * 0.75;
                const double bx[2] = {cx + dir_x * al - dir_z * o, cx + dir_x * al + dir_z * o};
                const double bz[2] = {cz + dir_z * al + dir_x * o, cz + dir_z * al - dir_x * o};
                soil_[i] = float(soil_[i] - d);
                pressed_[i] = uint8_t(std::min(255, pressed_[i] + mm));
                moved += d * CELL * CELL;
                mark_dirty(ix, iz);
                for (int k = 0; k < 2; ++k) {
                    const int jx = std::max(1, std::min(N - 1, int(js::round(to_grid(bx[k])))));
                    const int jz = std::max(1, std::min(N - 1, int(js::round(to_grid(bz[k])))));
                    const size_t j = index(jx, jz);
                    if (loose_[j] > 0.02) loose_[j] = float(loose_[j] + d / 2);
                    else soil_[j] = float(soil_[j] + d / 2);
                    disturb(jx, jz, 255, 90);
                    mark_dirty(jx, jz);
                }
            }
        return moved;
    }

    void trample(double x, double z) {
        const int ix = int(js::round(to_grid(x))), iz = int(js::round(to_grid(z)));
        if (ix < 1 || iz < 1 || ix > N - 1 || iz > N - 1) return;
        const size_t i = index(ix, iz);
        const uint8_t pv = s_.paved(i);
        if (mapgen::hard_paved(pv) && s_.paved_k(i) > 120) return;
        if (disturbed_[i] < 255) disturb(ix, iz, 255, 90);
    }

    double ground_version(double x0, double z0, double x1, double z1) const {
        auto blk = [](double g) { return std::max(0, std::min(RBS - 1, int(std::floor(g / RB)))); };
        const int bx0 = blk(to_grid(x0) - 1), bx1 = blk(to_grid(x1) + 1), bz0 = blk(to_grid(z0) - 1), bz1 = blk(to_grid(z1) + 1);
        double v = 0;
        for (int bz = bz0; bz <= bz1; ++bz)
            for (int bx = bx0; bx <= bx1; ++bx) v += block_ver_[size_t(bz * RBS + bx)];
        return v;
    }
    uint32_t block_version(int b) const { return block_ver_[size_t(b)]; }

    void relax(int iterations = 3) {
        if (relax_list_.empty()) return;
        for (int it = 0; it < iterations; ++it) {
            take_relax_scan();
            bool moved = false;
            for (int c : scan_list_) {
                auto& sc = relax_scan_[size_t(c)];
                const int x0 = sc[0], z0 = sc[1], x1 = sc[2], z1 = sc[3];
                sc[0] = -1;
                for (int iz = z0; iz <= z1; ++iz)
                    for (int ix = x0; ix <= x1; ++ix) {
                        const size_t i = index(ix, iz);
                        double hi = double(rock_[i]) + double(soil_[i]) + double(loose_[i]);
                        int mud = -1;
                        for (int n = 0; n < 8; ++n) {
                            const int jx = ix + kNX[n], jz = iz + kNZ[n];
                            if (jx < 0 || jz < 0 || jx > N || jz > N) continue;
                            const size_t j = index(jx, jz);
                            const double dist = kND[n] * kCell;
                            const double diff = hi - (double(rock_[j]) + double(soil_[j]) + double(loose_[j]));
                            if (diff <= 0) continue;
                            if (loose_[i] > 0 && diff - kTanMud * dist > kThreshold) {
                                if (mud < 0) mud = submerged && submerged(ix, iz) ? 1 : 0;
                                if (diff - (mud ? kTanMud : kTanLoose) * dist > kThreshold) {
                                    const double m = std::fmin(loose_[i], (diff - (mud ? kTanMudStop : kTanLooseStop) * dist) * 0.2);
                                    loose_[i] = float(loose_[i] - m);
                                    loose_[j] = float(loose_[j] + m);
                                    hi = double(rock_[i]) + double(soil_[i]) + double(loose_[i]);
                                    if (disturbed_[j] < 255) disturbed_[j] = 255;
                                    mark_dirty(ix, iz);
                                    mark_dirty(jx, jz);
                                    moved = true;
                                    continue;
                                }
                            }
                            const double excess = diff - kTanCompact * dist;
                            if (excess > kThreshold && soil_[i] > 0) {
                                const double m = std::fmin(soil_[i], excess * 0.4);
                                soil_[i] = float(soil_[i] - m);
                                loose_[j] = float(loose_[j] + m);
                                hi = double(rock_[i]) + double(soil_[i]) + double(loose_[i]);
                                s_.set_fresh(i);
                                disturbed_[i] = 255;
                                disturbed_[j] = 255;
                                mark_dirty(ix, iz);
                                mark_dirty(jx, jz);
                                moved = true;
                            }
                        }
                    }
            }
            if (!moved) break;
        }
    }

    /// Total material above rock (m³), for conservation checks.
    double total_material() const {
        double s = 0;
        for (size_t i = 0; i < size_t(V) * V; ++i) s += double(soil_[i]) + double(loose_[i]);
        return s * CELL * CELL;
    }

private:
    void mark_dirty(int ix, int iz) {
        {
            const int b = std::min(RBS - 1, iz / RB) * RBS + std::min(RBS - 1, ix / RB);
            auto& rr = relax_rect_[size_t(b)];
            block_ver_[size_t(b)]++;
            if (rr[0] < 0) {
                relax_list_.push_back(b);
                rr = {ix, iz, ix, iz};
            } else {
                if (ix < rr[0]) rr[0] = ix;
                if (iz < rr[1]) rr[1] = iz;
                if (ix > rr[2]) rr[2] = ix;
                if (iz > rr[3]) rr[3] = iz;
            }
        }
        grow(sf_, ix, iz);
        grow(g_, ix, iz);
        const int tx0 = std::max(0, int(std::floor((ix - 1) / double(TILE)))), tx1 = std::min(TILES - 1, ix / TILE);
        const int tz0 = std::max(0, int(std::floor((iz - 1) / double(TILE)))), tz1 = std::min(TILES - 1, iz / TILE);
        for (int tz = tz0; tz <= tz1; ++tz)
            for (int tx = tx0; tx <= tx1; ++tx) tile_dirty_[size_t(tz * TILES + tx)] = 1;
    }
    static void grow(std::array<int, 4>& r, int ix, int iz) {
        if (ix < r[0]) r[0] = ix;
        if (ix > r[2]) r[2] = ix;
        if (iz < r[1]) r[1] = iz;
        if (iz > r[3]) r[3] = iz;
    }
    void disturb(int ix, int iz, uint8_t centre, uint8_t ring) {
        for (int dz = -1; dz <= 1; ++dz)
            for (int dx = -1; dx <= 1; ++dx) {
                const int jx = ix + dx, jz = iz + dz;
                if (jx < 0 || jz < 0 || jx > N || jz > N) continue;
                const size_t j = index(jx, jz);
                const uint8_t v = dx == 0 && dz == 0 ? centre : ring;
                if (disturbed_[j] < v) {
                    disturbed_[j] = v;
                    mark_dirty(jx, jz);
                }
            }
    }
    void take_relax_scan() {
        scan_list_.clear();
        for (int b : relax_list_) {
            auto& rr = relax_rect_[size_t(b)];
            const int x0 = std::max(1, rr[0] - 1), z0 = std::max(1, rr[1] - 1), x1 = std::min(N - 1, rr[2] + 1), z1 = std::min(N - 1, rr[3] + 1);
            rr[0] = -1;
            if (x0 > x1 || z0 > z1) continue;
            const int bx0 = std::min(RBS - 1, x0 / RB), bx1 = std::min(RBS - 1, x1 / RB);
            const int bz0 = std::min(RBS - 1, z0 / RB), bz1 = std::min(RBS - 1, z1 / RB);
            for (int bz = bz0; bz <= bz1; ++bz)
                for (int bx = bx0; bx <= bx1; ++bx) {
                    const int cx0 = std::max(x0, bx * RB), cx1 = std::min(x1, bx == RBS - 1 ? N : bx * RB + RB - 1);
                    const int cz0 = std::max(z0, bz * RB), cz1 = std::min(z1, bz == RBS - 1 ? N : bz * RB + RB - 1);
                    if (cx0 > cx1 || cz0 > cz1) continue;
                    const int c = bz * RBS + bx;
                    auto& q = relax_scan_[size_t(c)];
                    if (q[0] < 0) {
                        scan_list_.push_back(c);
                        q = {cx0, cz0, cx1, cz1};
                    } else {
                        if (cx0 < q[0]) q[0] = cx0;
                        if (cz0 < q[1]) q[1] = cz0;
                        if (cx1 > q[2]) q[2] = cx1;
                        if (cz1 > q[3]) q[3] = cz1;
                    }
                }
        }
        relax_list_.clear();
        std::sort(scan_list_.begin(), scan_list_.end());
    }

    Store s_;
    float *rock_, *bed_, *soil_, *loose_;
    uint8_t *disturbed_, *pressed_;
    std::array<std::array<int, 4>, RBS * RBS> relax_rect_, relax_scan_;
    std::vector<int> relax_list_, scan_list_;
    std::array<uint32_t, RBS * RBS> block_ver_;
    std::array<uint8_t, TILES * TILES> tile_dirty_;
    std::array<int, 4> sf_{V, V, -1, -1}, g_{V, V, -1, -1};
    int blade_seq_ = 0;
};

using Terrain = TerrainT<PlainStore>;
using CompactTerrain = TerrainT<CompactStore>;

}  // namespace terrain
