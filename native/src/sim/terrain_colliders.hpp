// The ground's physics collider: Rapier heightfield tiles built from the native terrain, through the
// FFI. A port of the browser's Terrain.rebuildCollider and the collider half of Terrain.update
// (src/terrain.ts): 32 x 32 tiles of 64 cells, each on its own fixed body (Rapier wakes everything
// touching a body whose colliders change, so one shared body would wake the whole map at every dig),
// friction 0.9, the terrain collision group; edited tiles rebuilt at most every 0.1 s.
//
// Heights go to Rapier as copies (Rapier owns its heightfields); one tile is 65 x 65 floats (17 KB),
// rebuilt only when edited.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "ffi/dirt.hpp"

namespace sim {

/// groups.ts: GROUPS_EXTRA.terrain (member TERRAIN, filter everything).
constexpr uint32_t kTerrainGroups = (1u << 16) | 0xffffu;

class TerrainColliders {
public:
    static constexpr int TILE = 64, TILES = 32, N = TILE * TILES, V = N + 1;
    static constexpr double CELL = 0.25, HALF = N * CELL / 2;

    TerrainColliders() {
        bodies_.fill(DIRT_NONE);
        colliders_.fill(DIRT_NONE);
    }

    /// Rebuilds every dirty tile now (the Terrain constructor calls this once, with every tile dirty).
    template <class Terrain>
    dirt::Result<> rebuild(dirt::Physics& w, Terrain& t) {
        constexpr int R = TILE + 1;
        std::vector<float> h(size_t(R) * R);
        for (const int k : t.take_dirty_tiles()) {
            const int tx = k % TILES, tz = k / TILES;
            // Rapier's layout: rows along z, columns along x, column-major.
            for (int ix = 0; ix < R; ++ix)
                for (int iz = 0; iz < R; ++iz)
                    h[size_t(iz) + size_t(ix) * R] = float(t.height(size_t(tz * TILE + iz) * V + size_t(tx * TILE + ix)));
            const float span = float(TILE * CELL);
            DirtBody& body = bodies_[size_t(k)];
            const DirtCollider old = colliders_[size_t(k)];
            // As the browser: the old collider goes first, then the body is made if it is new.
            if (old != DIRT_NONE) {
                if (auto r = w.remove_collider(old, false); !r) return r;
                colliders_[size_t(k)] = DIRT_NONE;
            }
            if (body == DIRT_NONE) {
                DirtBodyDesc d{};
                d.kind = DIRT_BODY_FIXED;
                d.rotation[3] = 1;
                d.can_sleep = 1;
                auto b = w.add_body(d);
                if (!b) return std::unexpected(b.error());
                body = *b;
            }
            const std::array<float, 3> at = {float(-HALF + (tx + 0.5) * TILE * CELL), 0.f,
                                             float(-HALF + (tz + 0.5) * TILE * CELL)};
            auto c = w.set_heightfield(body, DIRT_NONE, TILE, TILE, h, {span, 1.f, span}, at, 0.9f, kTerrainGroups);
            if (!c) return std::unexpected(c.error());
            colliders_[size_t(k)] = *c;
            ++rebuilt_;
        }
        return {};
    }

    /// The collider half of Terrain.update(dt): edited tiles are rebuilt, at most every 0.1 s.
    template <class Terrain>
    dirt::Result<> update(dirt::Physics& w, Terrain& t, double dt) {
        timer_ -= dt;
        if (t.tiles_dirty() && timer_ <= 0) {
            if (auto r = rebuild(w, t); !r) return r;
            timer_ = 0.1;
        }
        return {};
    }

    /// The tile a collider belongs to, or -1.
    int tile_of(DirtCollider c) const {
        for (int k = 0; k < TILES * TILES; ++k)
            if (colliders_[size_t(k)] == c) return k;
        return -1;
    }
    uint64_t tiles_rebuilt() const { return rebuilt_; }

private:
    std::array<DirtBody, TILES * TILES> bodies_;
    std::array<DirtCollider, TILES * TILES> colliders_;
    double timer_ = 0;
    uint64_t rebuilt_ = 0;
};

}  // namespace sim
