// How the terrain's fields are stored. Two layouts behind the same accessors, used by terrain::TerrainT:
//
//   PlainStore    the browser's layout (src/terrain.ts): six f32 and five u8 arrays, 29 bytes a vertex.
//   CompactStore  the same values, losslessly, in less memory (docs/NATIVE_PHASE3.md, 3.3):
//                 - rock, bed, soil, loose: f32 as before (soil and loose change in steps far below
//                   any quantisation step; rock and bed are exact map-generation values);
//                 - disturbed, pressed: u8 as before;
//                 - fresh: a flag byte (it is only ever 0 or 1: set to 1 by cuts, never decays);
//                 - water level, paved, pavedK, sand: written only by map generation, and empty over
//                   most of the map, so kept in 32 x 32-vertex tiles, only where a tile holds anything.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>
#include <vector>

namespace terrain {

/// The terrain's fields as plain arrays (row-major vertices): how a map arrives, and PlainStore itself.
struct Fields {
    uint32_t v = 0;  // vertices per side
    std::vector<float> rock, bed, soil, loose, fresh, water;
    std::vector<uint8_t> disturbed, pressed, paved, paved_k, sand;
    explicit Fields(uint32_t verts = 2049) : v(verts) {
        const size_t n = size_t(v) * v;
        for (auto* f : {&rock, &bed, &soil, &loose, &fresh}) f->assign(n, 0.f);
        water.assign(n, -std::numeric_limits<float>::infinity());
        for (auto* f : {&disturbed, &pressed, &paved, &paved_k, &sand}) f->resize(n);  // zeros (assign trips a GCC 13 false warning)
    }
};

class PlainStore {
public:
    explicit PlainStore(Fields f) : f_(std::move(f)) {}
    uint32_t verts() const { return f_.v; }
    float* rock() { return f_.rock.data(); }
    float* bed() { return f_.bed.data(); }
    float* soil() { return f_.soil.data(); }
    float* loose() { return f_.loose.data(); }
    uint8_t* disturbed() { return f_.disturbed.data(); }
    uint8_t* pressed() { return f_.pressed.data(); }
    float fresh(size_t i) const { return f_.fresh[i]; }
    void set_fresh(size_t i) { f_.fresh[i] = 1; }
    float water(size_t i) const { return f_.water[i]; }
    uint8_t paved(size_t i) const { return f_.paved[i]; }
    uint8_t paved_k(size_t i) const { return f_.paved_k[i]; }
    uint8_t sand(size_t i) const { return f_.sand[i]; }
    size_t bytes() const {
        const size_t n = size_t(f_.v) * f_.v;
        return n * (6 * sizeof(float) + 5);
    }

private:
    Fields f_;
};

/// A field written once at map generation, kept only in the tiles that differ from its default.
template <class T>
class SparseLayer {
public:
    static constexpr uint32_t kTile = 32;
    SparseLayer() = default;
    SparseLayer(const std::vector<T>& dense, uint32_t v, T def) : v_(v), side_((v + kTile - 1) / kTile), def_(def) {
        offset_.assign(size_t(side_) * side_, -1);
        for (uint32_t tz = 0; tz < side_; ++tz)
            for (uint32_t tx = 0; tx < side_; ++tx) {
                bool any = false;
                for (uint32_t z = tz * kTile; z < std::min(v, tz * kTile + kTile) && !any; ++z)
                    for (uint32_t x = tx * kTile; x < std::min(v, tx * kTile + kTile); ++x)
                        if (!same(dense[size_t(z) * v + x], def)) { any = true; break; }
                if (!any) continue;
                offset_[size_t(tz) * side_ + tx] = int32_t(pool_.size());
                pool_.resize(pool_.size() + kTile * kTile, def);
                T* t = pool_.data() + offset_[size_t(tz) * side_ + tx];
                for (uint32_t z = tz * kTile; z < std::min(v, tz * kTile + kTile); ++z)
                    for (uint32_t x = tx * kTile; x < std::min(v, tx * kTile + kTile); ++x)
                        t[(z % kTile) * kTile + (x % kTile)] = dense[size_t(z) * v + x];
            }
        pool_.shrink_to_fit();
    }
    T at(size_t i) const {
        const uint32_t x = uint32_t(i % v_), z = uint32_t(i / v_);
        const int32_t o = offset_[size_t(z / kTile) * side_ + x / kTile];
        return o < 0 ? def_ : pool_[size_t(o) + (z % kTile) * kTile + (x % kTile)];
    }
    size_t tiles() const { return pool_.size() / (kTile * kTile); }
    size_t bytes() const { return pool_.size() * sizeof(T) + offset_.size() * sizeof(int32_t); }

private:
    static bool same(T a, T b) {
        if constexpr (std::is_floating_point_v<T>) return a == b || (std::isnan(a) && std::isnan(b));
        else return a == b;
    }
    uint32_t v_ = 0, side_ = 0;
    T def_{};
    std::vector<int32_t> offset_;
    std::vector<T> pool_;
};

class CompactStore {
public:
    explicit CompactStore(const Fields& f)
        : v_(f.v), rock_(f.rock), bed_(f.bed), soil_(f.soil), loose_(f.loose), disturbed_(f.disturbed), pressed_(f.pressed),
          water_(f.water, f.v, -std::numeric_limits<float>::infinity()), paved_(f.paved, f.v, 0), paved_k_(f.paved_k, f.v, 0),
          sand_(f.sand, f.v, 0) {
        flags_.assign(f.fresh.size(), 0);
        for (size_t i = 0; i < f.fresh.size(); ++i) {
            // Only 0 and 1 occur (cuts set 1; nothing decays it). Anything else cannot be kept here.
            if (f.fresh[i] != 0.f && f.fresh[i] != 1.f) lossy_ = true;
            if (f.fresh[i] == 1.f) flags_[i] = kFresh;
        }
    }
    /// True if the fields held a value this layout cannot keep (a `fresh` other than 0 or 1).
    bool lossy() const { return lossy_; }
    uint32_t verts() const { return v_; }
    float* rock() { return rock_.data(); }
    float* bed() { return bed_.data(); }
    float* soil() { return soil_.data(); }
    float* loose() { return loose_.data(); }
    uint8_t* disturbed() { return disturbed_.data(); }
    uint8_t* pressed() { return pressed_.data(); }
    float fresh(size_t i) const { return (flags_[i] & kFresh) ? 1.f : 0.f; }
    void set_fresh(size_t i) { flags_[i] |= kFresh; }
    float water(size_t i) const { return water_.at(i); }
    uint8_t paved(size_t i) const { return paved_.at(i); }
    uint8_t paved_k(size_t i) const { return paved_k_.at(i); }
    uint8_t sand(size_t i) const { return sand_.at(i); }
    size_t bytes() const {
        const size_t n = size_t(v_) * v_;
        return n * (4 * sizeof(float) + 3) + water_.bytes() + paved_.bytes() + paved_k_.bytes() + sand_.bytes();
    }
    const SparseLayer<float>& water_layer() const { return water_; }
    const SparseLayer<uint8_t>& paved_layer() const { return paved_; }
    const SparseLayer<uint8_t>& paved_k_layer() const { return paved_k_; }
    const SparseLayer<uint8_t>& sand_layer() const { return sand_; }

private:
    static constexpr uint8_t kFresh = 1;
    uint32_t v_;
    std::vector<float> rock_, bed_, soil_, loose_;
    std::vector<uint8_t> disturbed_, pressed_, flags_;
    SparseLayer<float> water_;
    SparseLayer<uint8_t> paved_, paved_k_, sand_;
    bool lossy_ = false;
};

}  // namespace terrain
