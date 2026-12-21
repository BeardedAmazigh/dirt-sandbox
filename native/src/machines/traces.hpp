// Tyre and track prints left on the ground (src/traces.ts), ported line for line. Each wheel or track that
// bears on the ground lays a strip behind it along the path it actually took: a tyre leaves its tread's
// chevron lugs, a crawler track the bars of its grousers. The prints fade over a few minutes, and a print whose
// ground has since been dug, filled or washed away disappears with it.
//
// This is the CPU side: the emitters, the ring of segments per kind (positions, texture coordinates and birth
// times as the browser's Float32Arrays hold them), the check against the ground, and the tread textures' texels.
// The renderer draws the strips. One set is shared by every machine (the browser's `traces` singleton): the
// machines reach it through Machine::traces, which is null where nothing is printed.
#pragma once

#include "terrain/js_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

namespace machines {

enum class TraceKind : int { Tyre = 0, Track = 1 };

namespace traces_detail {
/// Segments kept per kind (a ring: the oldest is reused first).
inline constexpr int CAP = 6000;
/// How long a print lasts (s) before it has faded out, and when the fade starts.
inline constexpr double LIFE = 360, FADE_FROM = 200;
/// Height above the ground the print floats (m): enough to clear the terrain mesh's facets.
inline constexpr double LIFT = 0.035;
/// A print whose ground has moved this much (m) since it was laid is gone.
inline constexpr double MOVED = 0.09;
/// Columns across a print: the edges and the middle, so it follows a rut's dip.
inline constexpr int COLS = 3;
/// Vertices per segment (two rows of COLS).
inline constexpr int VPS = COLS * 2;
/// One pitch of the tread pattern repeats over this many tyre (or track) widths.
inline constexpr double PITCH[2] = {1.4, 0.45};
/// Distance (m) a wheel moves before its print gets a new segment.
inline constexpr double STEP = 0.3;
/// The birth time of a segment that is not there (the browser's -1e9 in a Float32Array).
inline const float DEAD = float(-1e9);
/// Tread texture size (texels).
inline constexpr int TEX = 64;

struct P3 { double x = 0, y = 0, z = 0; };
}  // namespace traces_detail

/// A tread pattern as heights 0..1 (1 = soil pressed deepest, a lug's groove) over one pitch.
inline double tread_height(TraceKind kind, double u, double v) {
    const double edge = std::min({1.0, u / 0.1, (1 - u) / 0.1});
    if (kind == TraceKind::Track) {
        // Grouser bars across the shoe, the gap between shoes, and the shoe plate pressed flat between.
        const double f = v - std::floor(v);
        const double bar = std::max(0.0, 1 - std::fabs(f - 0.12) / 0.09);
        return std::min(1.0, 0.45 + 0.55 * std::min(1.0, bar * 1.6)) * edge;
    }
    // A directional lug tread: lugs run in from each shoulder at an angle, staggered side to side, with a
    // plain rib down the middle.
    const double side = u < 0.5 ? 0 : 0.5, d = std::fabs(u - 0.5);
    const double f = 2 * v + d * 2.4 + side;
    const double lug = d > 0.06 ? std::max(0.0, 1 - std::fabs(f - std::floor(f) - 0.25) / 0.13) * std::min(1.0, (0.5 - d) / 0.06 + 0.4) : 0;
    return std::min(1.0, 0.35 + 0.65 * std::min(1.0, lug * 1.8)) * edge;
}

/// The tread textures' texels (treadTextures): the pressed soil's colour (sRGB, alpha) and the normal map, RGBA8
/// each, TEX x TEX, rows along the strip.
struct TreadTexels { std::vector<uint8_t> colour, normal; };

inline TreadTexels tread_texels(TraceKind kind) {
    using namespace traces_detail;
    constexpr int W = TEX, H = TEX;
    std::vector<double> h(size_t(W * H));
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) h[size_t(y * W + x)] = double(float(tread_height(kind, (x + 0.5) / W, (y + 0.5) / H)));  // a Float32Array
    TreadTexels t{std::vector<uint8_t>(size_t(W * H * 4)), std::vector<uint8_t>(size_t(W * H * 4))};
    const auto at = [&](int x, int y) { return h[size_t(((y + H) % H) * W + std::min(W - 1, std::max(0, x)))]; };
    // Uint8Array stores truncate (the values here are all within 0..255).
    const auto u8 = [](double v) { return uint8_t(int(std::trunc(v)) & 255); };
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            const size_t i = size_t(y * W + x) * 4;
            const double d = h[size_t(y * W + x)];
            const double u = (x + 0.5) / W, edge = std::min({1.0, u / 0.12, (1 - u) / 0.12});
            // Pressed soil: dark, smeared and damp-looking in the grooves; the soil squeezed up between the lugs
            // lighter and drier.
            const double tt = std::min(1.0, std::max(0.0, (d - 0.35) / 0.65));
            t.colour[i] = u8(140 + (64 - 140) * tt);
            t.colour[i + 1] = u8(94 + (37 - 94) * tt);
            t.colour[i + 2] = u8(64 + (24 - 64) * tt);
            t.colour[i + 3] = u8(255 * std::min(1.0, edge * (0.5 + 0.42 * tt)));
            // Normal of the pressed surface: the grooves are low (d high).
            const double k = 3;
            const double dx = (at(x + 1, y) - at(x - 1, y)) * k, dy = (at(x, y + 1) - at(x, y - 1)) * k;
            double len = std::sqrt(dx * dx + dy * dy + 1 * 1);  // Vector3.normalize: divideScalar(length || 1)
            if (len == 0) len = 1;
            const double s = 1 / len;
            const double nx = dx * s, ny = dy * s, nz = 1 * s;
            t.normal[i] = u8((nx * 0.5 + 0.5) * 255);
            t.normal[i + 1] = u8((ny * 0.5 + 0.5) * 255);
            t.normal[i + 2] = u8((nz * 0.5 + 0.5) * 255);
            t.normal[i + 3] = 255;
        }
    return t;
}

/// One kind's strip (the browser's Strip): a ring of CAP segments of VPS vertices each.
struct TraceStrip {
    std::vector<float> pos, uv, born;  // per vertex: 3, 2, 1 (as the browser's attributes)
    std::vector<float> ground, where;  // per segment: the ground it was laid on at its middle, and where (x, z)
    int next = 0, count = 0, check = 0;
    int dirty_lo = traces_detail::CAP, dirty_hi = -1;  // segments changed since the renderer last took them
    double time = 0;

    TraceStrip()
        : pos(size_t(traces_detail::CAP * traces_detail::VPS * 3), 0.0f),
          uv(size_t(traces_detail::CAP * traces_detail::VPS * 2), 0.0f),
          born(size_t(traces_detail::CAP * traces_detail::VPS), traces_detail::DEAD),
          ground(size_t(traces_detail::CAP), 0.0f),
          where(size_t(traces_detail::CAP * 2), 0.0f) {}

    void dirty(int s) { dirty_lo = std::min(dirty_lo, s); dirty_hi = std::max(dirty_hi, s); }

    void clear() {
        std::fill(born.begin(), born.end(), traces_detail::DEAD);
        count = 0;
        next = 0;
        dirty_lo = 0;
        dirty_hi = traces_detail::CAP - 1;
    }
};

class Traces {
public:
    using Height = std::function<double(double, double)>;

    /// The ground's height (Terrain.heightAt); nothing is printed until it is attached.
    void attach(Height height) { height_ = std::move(height); }

    std::array<TraceStrip, 2> strips;

    /// A wheel or track (`key`, stable per contact) bearing on the ground at (x, z), `width` wide. Call every step
    /// it touches; the print breaks where it lifts off (it isn't called) or jumps.
    void touch(uint64_t key, TraceKind kind, double x, double z, double width) {
        using namespace traces_detail;
        if (!height_) return;
        const auto it = emitters_.find(key);
        Emitter* e = it == emitters_.end() ? nullptr : &it->second;
        if (!e || now_ - e->seen > 0.25 || js::hypot({x - e->x, z - e->z}) > 3) {
            Emitter n{x, z, 0, {}, {}, {}, now_};
            edge(x, z, 1, 0, width, n.l, n.c, n.r);
            emitters_[key] = n;
            // (fixStart on a stale emitter lays the same edge again.)
            return;
        }
        e->seen = now_;
        const double dx = x - e->x, dz = z - e->z, d = js::hypot({dx, dz});
        if (d < STEP) return;
        P3 l, c, r;
        edge(x, z, dx / d, dz / d, width, l, c, r);
        // The first segment's start edge was laid before the direction was known: square it up.
        if (e->v == 0) edge(e->x, e->z, dx / d, dz / d, width, e->l, e->c, e->r);
        const double v1 = e->v + d / (width * PITCH[int(kind)]);
        add(strips[size_t(kind)], *e, l, c, r, v1);
        e->x = x;
        e->z = z;
        e->v = std::fmod(v1, 64.0);
        if (e->v == 0) e->v = 1e-3;
        e->l = l;
        e->c = c;
        e->r = r;
    }

    /// Advance the clock and check a share of the prints against the ground under them.
    void update(double dt) {
        now_ += dt;
        if (!height_) return;
        for (auto& s : strips) update_strip(s);
    }

    void clear() {
        for (auto& s : strips) s.clear();
        emitters_.clear();
    }

    double now() const { return now_; }

private:
    using P3 = traces_detail::P3;
    struct Emitter { double x, z, v; P3 l, c, r; double seen; };

    void edge(double x, double z, double fx, double fz, double width, P3& l, P3& c, P3& r) const {
        const double hw = width / 2, rx = -fz * hw, rz = fx * hw;
        l = {x - rx, 0, z - rz};
        c = {x, 0, z};
        r = {x + rx, 0, z + rz};
        for (P3* p : {&l, &c, &r}) p->y = height_(p->x, p->z) + traces_detail::LIFT;
    }

    void add(TraceStrip& st, const Emitter& e, const P3& l, const P3& c, const P3& r, double v1) {
        using namespace traces_detail;
        const int s = st.next;
        const P3* rows[2][3] = {{&e.l, &e.c, &e.r}, {&l, &c, &r}};
        const double vs[2] = {e.v, v1};
        for (int row = 0; row < 2; ++row)
            for (int col = 0; col < COLS; ++col) {
                const P3& p = *rows[row][col];
                const size_t k = size_t(s * VPS + row * COLS + col);
                st.pos[k * 3] = float(p.x);
                st.pos[k * 3 + 1] = float(p.y);
                st.pos[k * 3 + 2] = float(p.z);
                st.uv[k * 2] = float(double(col) / (COLS - 1));
                st.uv[k * 2 + 1] = float(vs[row]);
                st.born[k] = float(now_);
            }
        st.ground[size_t(s)] = float((e.c.y + c.y) / 2 - LIFT);
        st.where[size_t(s) * 2] = float((e.c.x + c.x) / 2);
        st.where[size_t(s) * 2 + 1] = float((e.c.z + c.z) / 2);
        st.dirty(s);
        st.next = (s + 1) % CAP;
        st.count = std::min(CAP, st.count + 1);
    }

    void update_strip(TraceStrip& st) {
        using namespace traces_detail;
        st.time = now_;
        const int n = std::min(st.count, 400);
        for (int i = 0; i < n; ++i) {
            const int s = st.check = (st.check + 1) % std::max(1, st.count);
            if (double(st.born[size_t(s * VPS)]) < -1e8) continue;
            const double y = height_(double(st.where[size_t(s) * 2]), double(st.where[size_t(s) * 2 + 1]));
            const double dy = y - double(st.ground[size_t(s)]);
            if (std::fabs(dy) > MOVED) {
                for (int k = 0; k < VPS; ++k) st.born[size_t(s * VPS + k)] = DEAD;
                st.dirty(s);
            } else if (std::fabs(dy) > 0.01) {
                // The rut under it deepened (or a little soil settled): follow the ground.
                for (int k = 0; k < VPS; ++k) {
                    const size_t j = size_t(s * VPS + k) * 3;
                    st.pos[j + 1] = float(height_(double(st.pos[j]), double(st.pos[j + 2])) + LIFT);
                }
                st.ground[size_t(s)] = float(y);
                st.dirty(s);
            }
        }
    }

    Height height_;
    std::unordered_map<uint64_t, Emitter> emitters_;
    double now_ = 0;
};

/// The key of a wheel's print (`${body.handle}:${i}`) and of a track's (`${body.handle}:t${side}`).
inline uint64_t tyre_key(uint64_t body, size_t i) { return body * 256 + uint64_t(i & 127); }
inline uint64_t track_key(uint64_t body, int side) { return body * 256 + 128 + uint64_t(side); }

}  // namespace machines
