// The ground from the host to the guests (docs/NATIVE_MULTIPLAYER.md), by the terrain's own 8 m blocks
// (TerrainT::RB = 32 cells). A block's values: rock, soil and loose to the millimetre, disturbed, pressed and
// fresh. The first time a block is sent it goes whole (each value predicted from its left and upper neighbours);
// after that only its difference from what was last sent, in which ground that did not change is runs of zeros
// a couple of bytes long. WebSocket messages arrive whole and in order, so every guest holds what was last sent.
// A guest who joins late is sent that, whole, for every block that has changed.
//
// A guest writes the vertices with TerrainT::set_vertex, so its view, its colliders and its water take them like
// any cut.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>
#include <unordered_map>
#include <vector>

#include "net/protocol.hpp"

namespace net {

constexpr int kFields = 6;

/// The vertices block b owns: [x0, x1) x [z0, z1) (the last row and column take the map's far edge too).
template <class T>
inline void block_span(int b, int& x0, int& z0, int& x1, int& z1) {
    const int bx = b % T::RBS, bz = b / T::RBS;
    x0 = bx * T::RB;
    z0 = bz * T::RB;
    x1 = bx == T::RBS - 1 ? T::V : x0 + T::RB;
    z1 = bz == T::RBS - 1 ? T::V : z0 + T::RB;
}

inline int32_t mm(float v) { return int32_t(std::lround(double(v) * 1000.0)); }

/// A block's values, field after field (each row by row).
using BlockValues = std::vector<int32_t>;

template <class T>
BlockValues gather(const T& t, int b) {
    int x0, z0, x1, z1;
    block_span<T>(b, x0, z0, x1, z1);
    const size_t n = size_t(x1 - x0) * size_t(z1 - z0);
    BlockValues v(n * kFields);
    size_t k = 0;
    for (int iz = z0; iz < z1; ++iz)
        for (int ix = x0; ix < x1; ++ix, ++k) {
            const size_t i = t.index(ix, iz);
            v[k] = mm(t.rock(i));
            v[n + k] = mm(t.soil(i));
            v[2 * n + k] = mm(t.loose(i));
            v[3 * n + k] = t.disturbed(i);
            v[4 * n + k] = t.pressed(i);
            v[5 * n + k] = t.fresh(i) != 0.f;
        }
    return v;
}

template <class T>
void apply(T& t, int b, const BlockValues& v) {
    int x0, z0, x1, z1;
    block_span<T>(b, x0, z0, x1, z1);
    const size_t n = size_t(x1 - x0) * size_t(z1 - z0);
    size_t k = 0;
    for (int iz = z0; iz < z1; ++iz)
        for (int ix = x0; ix < x1; ++ix, ++k)
            t.set_vertex(ix, iz, float(v[k] / 1000.0), float(v[n + k] / 1000.0), float(v[2 * n + k] / 1000.0), uint8_t(std::clamp(v[3 * n + k], 0, 255)),
                         uint8_t(std::clamp(v[4 * n + k], 0, 255)), v[5 * n + k] != 0);
}

/// Residuals: a zero is followed by how many more zeros come after it.
inline void write_residuals(Writer& w, std::span<const int32_t> r) {
    for (size_t k = 0; k < r.size();) {
        w.svar(r[k]);
        if (r[k] != 0) { ++k; continue; }
        size_t run = 1;
        while (k + run < r.size() && r[k + run] == 0) ++run;
        w.var(uint32_t(run - 1));
        k += run;
    }
}
inline bool read_residuals(Reader& rd, std::span<int32_t> r) {
    for (size_t k = 0; k < r.size();) {
        const int32_t v = rd.svar();
        if (!rd.ok()) return false;
        if (v != 0) { r[k++] = v; continue; }
        const size_t run = size_t(rd.var()) + 1;
        if (!rd.ok() || k + run > r.size()) return false;
        std::fill(r.begin() + long(k), r.begin() + long(k + run), 0);
        k += run;
    }
    return true;
}

/// left + above - above-left (a plane through them), or the one neighbour there is.
inline int32_t predict(const int32_t* v, int W, int x, int z) {
    if (x > 0 && z > 0) return v[z * W + x - 1] + v[(z - 1) * W + x] - v[(z - 1) * W + x - 1];
    if (x > 0) return v[z * W + x - 1];
    if (z > 0) return v[(z - 1) * W + x];
    return 0;
}

/// One block: [u16 index][u8 mode: 0 whole, 1 difference][residuals].
template <class T>
void write_block(Writer& w, int b, const BlockValues& v, const BlockValues* base) {
    int x0, z0, x1, z1;
    block_span<T>(b, x0, z0, x1, z1);
    const int W = x1 - x0;
    const size_t n = v.size() / kFields;
    w.u16(uint16_t(b));
    w.u8(base ? 1 : 0);
    std::vector<int32_t> r(v.size());
    for (int f = 0; f < kFields; ++f) {
        const int32_t* p = v.data() + size_t(f) * n;
        for (size_t k = 0; k < n; ++k)
            r[size_t(f) * n + k] = base ? p[k] - (*base)[size_t(f) * n + k] : p[k] - predict(p, W, int(k % size_t(W)), int(k / size_t(W)));
    }
    write_residuals(w, r);
}

/// The host's side.
template <class T>
class BlockSender {
public:
    /// The blocks to send now (at most `limit`, those waiting longest first), as a `blocks` body; empty when none
    /// changed. A block still changing is sent again at most every `min_gap` calls.
    std::vector<uint8_t> changed(const T& t, int limit = 8, int min_gap = 4) {
        constexpr int B = T::RBS * T::RBS;
        if (ver_.empty()) { ver_.assign(B, 0); last_.assign(B, -1000000); }
        ++tick_;
        std::vector<int> due;
        for (int b = 0; b < B; ++b)
            if (t.block_version(b) != ver_[size_t(b)] && tick_ - last_[size_t(b)] >= min_gap) due.push_back(b);
        if (due.empty()) return {};
        std::stable_sort(due.begin(), due.end(), [&](int a, int b) { return last_[size_t(a)] < last_[size_t(b)]; });
        if (int(due.size()) > limit) due.resize(size_t(limit));
        Writer w;
        w.u16(uint16_t(due.size()));
        for (int b : due) {
            BlockValues v = gather(t, b);
            auto it = sent_.find(b);
            write_block<T>(w, b, v, it == sent_.end() ? nullptr : &it->second);
            sent_[b] = std::move(v);
            ver_[size_t(b)] = t.block_version(b);
            last_[size_t(b)] = tick_;
        }
        blocks_sent_ += due.size();
        return std::move(w.out);
    }
    /// For a guest who joins now (its ground is the map as generated): every block sent so far, as sent, and
    /// every other block changed since the start (version above 0) as it is, all whole, `per` to a message.
    std::vector<std::vector<uint8_t>> for_newcomer(const T& t, int per = 16) {
        constexpr int B = T::RBS * T::RBS;
        std::vector<std::pair<int, BlockValues>> list;
        for (int b = 0; b < B; ++b) {
            auto it = sent_.find(b);
            if (it != sent_.end()) list.push_back({b, it->second});
            else if (t.block_version(b) != 0) {
                // Sent now to everyone as a whole block next, so all hold the same from here on.
                list.push_back({b, gather(t, b)});
            }
        }
        std::vector<std::vector<uint8_t>> out;
        for (size_t k = 0; k < list.size(); k += size_t(per)) {
            Writer w;
            const size_t n = std::min(list.size() - k, size_t(per));
            w.u16(uint16_t(n));
            for (size_t j = 0; j < n; ++j) write_block<T>(w, list[k + j].first, list[k + j].second, nullptr);
            out.push_back(std::move(w.out));
        }
        return out;
    }
    uint64_t blocks_sent() const { return blocks_sent_; }

private:
    std::unordered_map<int, BlockValues> sent_;  // what every guest holds of the blocks sent
    std::vector<uint32_t> ver_;
    std::vector<int64_t> last_;
    int64_t tick_ = 0;
    uint64_t blocks_sent_ = 0;
};

/// A guest's side.
template <class T>
class BlockReceiver {
public:
    /// A `blocks` body written into `t`; how many blocks, or -1 if it does not fit.
    int read(std::span<const uint8_t> body, T& t) {
        Reader rd(body);
        const int count = rd.u16();
        for (int c = 0; c < count; ++c) {
            const int b = rd.u16();
            const int mode = rd.u8();
            if (!rd.ok() || b >= T::RBS * T::RBS || mode > 1) return -1;
            int x0, z0, x1, z1;
            block_span<T>(b, x0, z0, x1, z1);
            const int W = x1 - x0;
            const size_t n = size_t(W) * size_t(z1 - z0);
            BlockValues r(n * kFields);
            if (!read_residuals(rd, r)) return -1;
            BlockValues& v = held_[b];
            if (mode == 1) {
                // A difference from a block not yet received (sent before this guest's whole copy, which follows).
                if (v.size() != r.size()) { held_.erase(b); continue; }
                for (size_t k = 0; k < r.size(); ++k) v[k] += r[k];
            } else {
                v.assign(r.size(), 0);
                for (int f = 0; f < kFields; ++f) {
                    int32_t* p = v.data() + size_t(f) * n;
                    for (size_t k = 0; k < n; ++k) p[k] = r[size_t(f) * n + k] + predict(p, W, int(k % size_t(W)), int(k / size_t(W)));
                }
            }
            apply(t, b, v);
        }
        return rd.ok() ? count : -1;
    }

private:
    std::unordered_map<int, BlockValues> held_;
};

}  // namespace net
