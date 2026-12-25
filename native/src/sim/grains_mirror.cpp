#include "sim/grains_mirror.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <vector>

namespace sim {
namespace {
constexpr uint32_t HASH = 1u << 16;

/// Direct3D lets a division or a square root be 1 ULP off the nearest float. With MirrorGrains::round_seed each of
/// them here is off by -1, 0 or +1 ULP, from this generator (0: exact).
thread_local uint64_t g_round = 0;
float gpu_round(float v) {
    if (!g_round) return v;
    uint64_t z = (g_round += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z ^= z >> 31;
    return z % 3 == 0 ? v : std::nextafter(v, z % 3 == 1 ? INFINITY : -INFINITY);
}
float quot(float a, float b) { return gpu_round(a / b); }
float root(float a) { return gpu_round(std::sqrt(a)); }

struct V3 {
    float x, y, z;
};
V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator-(V3 a) { return {-a.x, -a.y, -a.z}; }
V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
V3 operator*(float s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
V3 operator/(V3 a, float s) { return {quot(a.x, s), quot(a.y, s), quot(a.z, s)}; }
float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float length(V3 a) { return root(dot(a, a)); }
V3 normalize(V3 a) { return a / length(a); }
struct V2 {
    float x, y;
};
float length(V2 a) { return root(a.x * a.x + a.y * a.y); }

V3 xyz(const MirrorGrains::F4& v) { return {v.x, v.y, v.z}; }
MirrorGrains::F4 f4(V3 v, float w) { return {v.x, v.y, v.z, w}; }
// WGSL's i32(f32) and u32(f32) saturate; so do these.
int32_t toi(float f) { return f >= 2147483520.f ? INT32_MAX : f <= -2147483648.f ? INT32_MIN : f != f ? 0 : int32_t(f); }
uint32_t tou(float f) { return f >= 4294967040.f ? UINT32_MAX : f <= 0.f || f != f ? 0u : uint32_t(f); }
float sel(float f, float t, bool c) { return c ? t : f; }
float fsign(float v) { return v > 0.f ? 1.f : (v < 0.f ? -1.f : 0.f); }
uint32_t hashc(int32_t x, int32_t y, int32_t z) {
    return ((uint32_t(x) * 73856093u) ^ (uint32_t(y) * 19349663u) ^ (uint32_t(z) * 83492791u)) & (HASH - 1u);
}

struct M4 {
    float e[16];  // column-major
};
struct Rec {
    M4 mk, mp, inv;
    float ce[4], a[4], b[4], c[4], d[4];
};
}  // namespace

struct MirrorGrains::P {
    uint32_t n, sub, nB, nBed;
    float h, R, cellS, gy, muS, muK, muG, omega, vMax, vFresh, dvMax;
    uint32_t nOps;
    float tN;
    uint32_t tV;
    float tCell, tHalf;
    uint32_t bkOff, bedOff, bedHOff, opsOff;
    float damp, plate, under_floor;
    uint32_t max;
};

namespace {
// mat4x4f * vec4f: the columns scaled by the vector's components, summed in order.
V3 mul(const M4& m, V3 v, float w) {
    const float* e = m.e;
    return {e[0] * v.x + e[4] * v.y + e[8] * v.z + e[12] * w, e[1] * v.x + e[5] * v.y + e[9] * v.z + e[13] * w,
            e[2] * v.x + e[6] * v.y + e[10] * v.z + e[14] * w};
}
Rec rec(const std::vector<float>& D, uint32_t o) {
    Rec r;
    std::memcpy(r.mk.e, &D[o], 64);
    std::memcpy(r.mp.e, &D[o + 16], 64);
    std::memcpy(r.inv.e, &D[o + 32], 64);
    std::memcpy(r.ce, &D[o + 48], 16);
    std::memcpy(r.a, &D[o + 52], 16);
    std::memcpy(r.b, &D[o + 56], 16);
    std::memcpy(r.c, &D[o + 60], 16);
    std::memcpy(r.d, &D[o + 64], 16);
    return r;
}
}  // namespace

MirrorGrains::MirrorGrains(const GrainParams& p, GrainGround ground) : prm_(p), g_(std::move(ground)) {
    v_ = uint32_t(g_.n_cells + 1);
    h_.resize(size_t(v_) * v_);
    for (size_t i = 0; i < h_.size(); ++i) h_[i] = float(g_.height(i));
    g_.take_rect();
    s_.assign(size_t(p.max) * 4, F4{0, 0, 0, 0});
    i_.assign(size_t(p.max) * 6 + HASH, 0);
    c_.assign(HASH, 0);
    f_.assign(4, 0.f);
}

float MirrorGrains::height_at(const P& c, float x, float z) const {
    const float gx = std::clamp(quot(x + c.tHalf, c.tCell), 0.f, c.tN - 1e-3f);
    const float gz = std::clamp(quot(z + c.tHalf, c.tCell), 0.f, c.tN - 1e-3f);
    const float ix = std::floor(gx), iz = std::floor(gz);
    const float fx = gx - ix, fz = gz - iz;
    const uint32_t i = tou(iz) * c.tV + tou(ix);
    const float* H = h_.data();
    return (H[i] * (1.f - fx) + H[i + 1] * fx) * (1.f - fz) + (H[i + c.tV] * (1.f - fx) + H[i + c.tV + 1] * fx) * fz;
}

void MirrorGrains::edits(const P& c) {
    const uint32_t MAX = c.max;
    const auto& D = d_;
    for (uint32_t k = 0; k < c.nOps; ++k) {
        const uint32_t o = c.opsOff + k * OP;
        const uint32_t t = tou(D[o]), i = tou(D[o + 1]), j = tou(D[o + 2]);
        if (t == uint32_t(OP_ADD)) {
            const F4 x{D[o + 4], D[o + 5], D[o + 6], 0.f};
            s_[i] = x; s_[MAX + i] = x; s_[2 * MAX + i] = F4{D[o + 8], D[o + 9], D[o + 10], 0.f};
        } else if (t == uint32_t(OP_MOVE)) {
            s_[i] = s_[j]; s_[MAX + i] = s_[MAX + j]; s_[2 * MAX + i] = s_[2 * MAX + j];
        } else if (t == uint32_t(OP_SETV)) {
            s_[2 * MAX + i] = F4{D[o + 8], D[o + 9], D[o + 10], 0.f};
        } else if (t == uint32_t(OP_SPILL)) {
            V3 v = xyz(s_[2 * MAX + i]);
            const float hs = length(V2{v.x, v.z});
            if (hs > D[o + 8]) v = V3{quot(v.x * D[o + 8], hs), v.y, quot(v.z * D[o + 8], hs)};
            v.y = std::min(v.y, 0.f);
            s_[2 * MAX + i] = f4(v, 0.f);
        }
    }
}

void MirrorGrains::predict(const P& c, uint32_t i) {
    const uint32_t MAX = c.max;
    V3 v = xyz(s_[2 * MAX + i]);
    v.y += c.gy * c.h;
    v = v * c.damp;
    const F4 x0 = s_[i];
    s_[MAX + i] = f4(xyz(x0), length(v));
    const V3 x = xyz(x0) + v * c.h;
    s_[i] = f4(x, x0.w);
    s_[2 * MAX + i] = f4(v, 0.f);
    const int32_t cx = toi(std::floor(quot(x.x, c.cellS))), cy = toi(std::floor(quot(x.y, c.cellS))), cz = toi(std::floor(quot(x.z, c.cellS)));
    const uint32_t hh = hashc(cx, cy, cz);
    i_[4 * i] = uint32_t(cx); i_[4 * i + 1] = uint32_t(cy); i_[4 * i + 2] = uint32_t(cz); i_[4 * i + 3] = hh;
    i_[4 * MAX + i] = c_[hh]++;  // the rank: an atomic add on the GPU
}

void MirrorGrains::scan() {
    const uint32_t STARTS = 6 * prm_.max;
    uint32_t run = 0;
    for (uint32_t k = 0; k < HASH; ++k) { i_[STARTS + k] = run; run += c_[k]; }
}

void MirrorGrains::contacts(const P& c, uint32_t i) {
    const uint32_t MAX = c.max, SORTED = 5 * MAX, STARTS = 6 * MAX;
    const F4 xi4 = s_[i];
    const V3 xi = xyz(xi4), pi = xyz(s_[MAX + i]);
    const int32_t ci[3] = {int32_t(i_[4 * i]), int32_t(i_[4 * i + 1]), int32_t(i_[4 * i + 2])};
    const float d0 = 2.f * c.R;
    V3 dx{0, 0, 0};
    float cnt = 0;
    for (int a = -1; a <= 1; a++)
        for (int b = -1; b <= 1; b++)
            for (int cc = -1; cc <= 1; cc++) {
                const int32_t q[3] = {int32_t(uint32_t(ci[0]) + uint32_t(a)), int32_t(uint32_t(ci[1]) + uint32_t(b)), int32_t(uint32_t(ci[2]) + uint32_t(cc))};
                const uint32_t hh = hashc(q[0], q[1], q[2]);
                const uint32_t st = i_[STARTS + hh], en = st + c_[hh];
                for (uint32_t k = st; k < en; k++) {
                    const uint32_t j = i_[SORTED + k];
                    if (j == i) continue;
                    if (int32_t(i_[4 * j]) != q[0] || int32_t(i_[4 * j + 1]) != q[1] || int32_t(i_[4 * j + 2]) != q[2]) continue;
                    const V3 xj = xyz(s_[j]);
                    V3 nrm = xj - xi;
                    const float d2 = dot(nrm, nrm);
                    if (d2 >= d0 * d0 || d2 < 1e-12f) continue;
                    const float d = root(d2);
                    nrm = nrm / d;
                    const float pen = d0 - d;
                    V3 corr = -nrm * (pen * 0.5f);
                    V3 r = (xj - xyz(s_[MAX + j])) - (xi - pi);
                    r = r - dot(r, nrm) * nrm;
                    const float rt = length(r);
                    if (rt > 1e-9f) {
                        const float kk = sel(std::min(1.f, quot(c.muK * pen, rt)), 1.f, rt < c.muS * pen);
                        corr = corr + r * (kk * 0.5f);
                    }
                    dx = dx + corr;
                    cnt += 1.f;
                }
            }
    V3 o = xi;
    if (cnt > 0.f) o = xi + dx * std::min(1.f, quot(c.omega, cnt));
    s_[3 * MAX + i] = f4(o, xi4.w);
}

void MirrorGrains::boundary(const P& c, uint32_t i) {
    const uint32_t MAX = c.max;
    const std::vector<float>& D = d_;
    const float* Fp = f_.data();
    const auto F = [&](uint32_t k) { return k < f_.size() ? Fp[k] : 0.f; };  // WGSL clamps out-of-range reads
    const F4 x4 = s_[3 * MAX + i];
    V3 x = xyz(x4), p = xyz(s_[MAX + i]);
    const float R = c.R;
    bool shield = false;
    auto rub = [&](V3 wNow, V3 wPrev, V3 nn, float pen) {
        x = wNow;
        V3 r = (x - p) - (wNow - wPrev);
        const float rn = dot(r, nn);
        if (rn > 0.f) p = p + nn * rn;
        r = r - rn * nn;
        const float rt = length(r);
        if (rt < 1e-9f) return;
        const float kk = sel(std::min(1.f, quot(c.muK * pen, rt)), 1.f, rt < c.muS * pen);
        x = x - r * kk;
    };
    auto dist_at = [&](const Rec& k, float y, float z) {
        const float fy = quot(y - k.a[2], k.b[0]), fz = quot(z - k.a[3], k.b[0]);
        const int32_t iy = toi(std::floor(fy)), iz = toi(std::floor(fz));
        const int32_t gw = toi(k.b[1]), gh = toi(k.b[2]);
        if (iy < 0 || iz < 0 || iy >= gw - 1 || iz >= gh - 1) return 1.f;
        const float ty = fy - float(iy), tz = fz - float(iz);
        const uint32_t cc = tou(k.d[0]) + uint32_t(iz * gw + iy), W = uint32_t(gw);
        return (F(cc) * (1.f - ty) + F(cc + 1) * ty) * (1.f - tz) + (F(cc + W) * (1.f - ty) + F(cc + W + 1) * ty) * tz;
    };
    auto mask_at = [&](const Rec& k, float y, float z) -> uint32_t {
        const int32_t iy = toi(std::floor(quot(y - k.a[2], k.b[0]) + 0.5f)), iz = toi(std::floor(quot(z - k.a[3], k.b[0]) + 0.5f));
        const int32_t gw = toi(k.b[1]), gh = toi(k.b[2]);
        if (iy < 0 || iz < 0 || iy >= gw || iz >= gh) return 0u;
        return tou(F(tou(k.d[0]) + uint32_t(gw * gh) + uint32_t(iz * gw + iy)));
    };
    auto push_out = [&](const Rec& k, float y, float z) {
        float best = 1e9f;
        V2 o{0, 0};
        const uint32_t hn = tou(k.d[2]), ho = tou(k.d[1]), me = tou(k.d[3]);
        for (uint32_t e = 0; e < hn; e++) {
            if (e == me) continue;
            const uint32_t e2 = (e + 1) % hn;
            const V2 pp{F(ho + 2 * e), F(ho + 2 * e + 1)}, q{F(ho + 2 * e2), F(ho + 2 * e2 + 1)};
            const V2 ed{q.x - pp.x, q.y - pp.y};
            const float l = length(ed);
            if (l < 1e-6f) continue;
            const V2 nrm{quot(ed.y, l), quot(-ed.x, l)};
            const float d = -((y - pp.x) * nrm.x + (z - pp.y) * nrm.y);
            if (d < best) { best = d; o = nrm; }
        }
        return V3{best, o.x, o.y};
    };
    for (uint32_t b = 0; b < c.nB; b++) {
        const Rec k = rec(D, c.bkOff + (c.sub * c.nB + b) * REC);
        const V3 e = x - V3{k.ce[0], k.ce[1], k.ce[2]};
        if (dot(e, e) > k.ce[3] * k.ce[3]) continue;
        V3 loc = mul(k.inv, x, 1.f);
        const float cx = k.a[0], halfW = k.a[1], w = halfW + c.plate;
        const float ax = std::fabs(loc.x - cx);
        if (ax < halfW && (mask_at(k, loc.y, loc.z) & 2u) != 0u) shield = true;
        if (ax > w + R || loc.y < k.c[0] - R || loc.y > k.c[1] + R || loc.z < k.c[2] - R || loc.z > k.c[3] + R) continue;
        V3 nrm{0, 0, 0};
        float pen = 0;
        if (ax < w) {
            const float d = dist_at(k, loc.y, loc.z);
            if (d < R) {
                const float s = k.b[0];
                V2 gr{dist_at(k, loc.y + s, loc.z) - dist_at(k, loc.y - s, loc.z), dist_at(k, loc.y, loc.z + s) - dist_at(k, loc.y, loc.z - s)};
                const float gl = length(gr);
                if (gl > 1e-6f) {
                    gr = V2{quot(gr.x, gl), quot(gr.y, gl)};
                    const float push = R - d;
                    loc = V3{loc.x, loc.y + gr.x * push, loc.z + gr.y * push};
                    pen = push; nrm = V3{0, gr.x, gr.y};
                }
            }
        }
        const uint32_t m = mask_at(k, loc.y, loc.z);
        const bool in_prof = (m & 1u) != 0u, in_hull = (m & 2u) != 0u;
        if (k.b[3] < 0.5f && in_hull && ax > halfW - R && ax < w + R) {
            float sgn = fsign(loc.x - cx);
            if (sgn == 0.f) sgn = 1.f;
            const bool inside_side = ax < halfW + c.plate * 0.5f;
            const float tgt = sel(w + R, halfW - R, inside_side);
            const float push = std::fabs(ax - tgt);
            loc.x = cx + sgn * tgt;
            if (push > pen) { pen = push; nrm = V3{sel(sgn, -sgn, inside_side), 0, 0}; }
        } else if (in_hull && !in_prof && ax < halfW && dist_at(k, loc.y, loc.z) >= R) {
            const V3 po = push_out(k, loc.y, loc.z);
            const float d = po.x;
            if (d > 0.f && d < 0.5f) {
                loc = V3{loc.x, loc.y + po.y * (d + R), loc.z + po.z * (d + R)};
                if (d + R > pen) { pen = d + R; nrm = V3{0, po.y, po.z}; }
            }
        }
        if (pen <= 0.f) continue;
        rub(mul(k.mk, loc, 1.f), mul(k.mp, loc, 1.f), normalize(mul(k.mk, nrm, 0.f)), pen);
    }
    if (!shield) {
        for (uint32_t b = 0; b < c.nBed; b++) {
            const Rec k = rec(D, c.bedOff + (c.sub * c.nBed + b) * REC);
            const V3 e = x - V3{k.ce[0], k.ce[1], k.ce[2]};
            if (dot(e, e) > k.ce[3] * k.ce[3]) continue;
            V3 loc = mul(k.inv, x, 1.f);
            const float halfW = k.a[0], zTail = k.a[1], zFront = k.a[3];
            const float bottomY = k.b[2], wallTop = k.b[3], frontTop = k.c[0], wall = k.c[1];
            const float ax = std::fabs(loc.x), outW = halfW + wall;
            if (ax > outW + R || loc.z < zTail - R || loc.z > zFront + wall + R || loc.y < bottomY - c.under_floor) continue;
            V3 nrm{0, 0, 0};
            float pen = 0;
            float sgn = fsign(loc.x);
            if (sgn == 0.f) sgn = 1.f;
            if (ax < halfW && loc.z > zTail && loc.z < zFront) {
                shield = true;
                // floorAt, heapAt
                const float fl = loc.z >= k.a[2] ? k.b[0] : k.b[0] + quot((k.b[1] - k.b[0]) * (k.a[2] - std::max(loc.z, k.a[1])), k.a[2] - k.a[1]);
                const float nx = k.d[1], nz = k.d[2];
                const float fx = std::clamp(quot(loc.x + k.a[0], k.c[2]) - 0.5f, 0.f, nx - 1.f);
                const float fz = std::clamp(quot(loc.z - k.a[1], k.c[3]) - 0.5f, 0.f, nz - 1.f);
                const float x0 = std::min(nx - 2.f, std::floor(fx)), z0 = std::min(nz - 2.f, std::floor(fz));
                const float tx = fx - x0, tz = fz - z0;
                const uint32_t nn = tou(nx), o = c.bedHOff + tou(k.d[0]) + tou(z0) * nn + tou(x0);
                const float heap = (D[o] * (1.f - tx) + D[o + 1] * tx) * (1.f - tz) + (D[o + nn] * (1.f - tx) + D[o + nn + 1] * tx) * tz;
                const float surf = fl + heap + R;
                if (loc.y < surf) { pen = surf - loc.y; loc.y = surf; nrm = V3{0, 1, 0}; }
                if (loc.y < wallTop && ax > halfW - R) {
                    const float d = ax - (halfW - R);
                    loc.x = sgn * (halfW - R);
                    if (d > pen) { pen = d; nrm = V3{-sgn, 0, 0}; }
                }
                if (loc.y < frontTop && loc.z > zFront - R) {
                    const float d = loc.z - (zFront - R);
                    loc.z = zFront - R;
                    if (d > pen) { pen = d; nrm = V3{0, 0, -1}; }
                }
            } else if (loc.y < wallTop && loc.y > bottomY - R && loc.z > zTail - R) {
                if (ax >= halfW && ax < outW + R) {
                    pen = outW + R - ax; loc.x = sgn * (outW + R); nrm = V3{sgn, 0, 0};
                } else if (loc.z >= zFront && loc.y < frontTop) {
                    pen = zFront + wall + R - loc.z; loc.z = zFront + wall + R; nrm = V3{0, 0, 1};
                }
            }
            if (pen <= 0.f) continue;
            rub(mul(k.mk, loc, 1.f), mul(k.mp, loc, 1.f), normalize(mul(k.mk, nrm, 0.f)), pen);
        }
    }
    if (!shield) {
        const float hgt = height_at(c, x.x, x.z);
        if (x.y - R < hgt) {
            const float e = c.tCell;
            V3 n{height_at(c, x.x - e, x.z) - height_at(c, x.x + e, x.z), 2.f * e, height_at(c, x.x, x.z - e) - height_at(c, x.x, x.z + e)};
            n = normalize(n);
            const float pen = (hgt + R - x.y) * n.y;
            x = x + n * pen;
            V3 r = x - p;
            const float rn = dot(r, n);
            if (rn > 0.f) p = p + n * rn;
            r = r - rn * n;
            const float rt = length(r);
            if (rt > 1e-9f) {
                const float kk = sel(std::min(1.f, quot(c.muK * pen, rt)), 1.f, rt < c.muG * pen);
                x = x - r * kk;
            }
        }
    }
    s_[i] = f4(x, x4.w);
    s_[MAX + i] = f4(p, s_[MAX + i].w);
}

void MirrorGrains::finish(const P& c, uint32_t i) {
    const uint32_t MAX = c.max;
    const F4 x = s_[i], p = s_[MAX + i];
    V3 v = (xyz(x) - xyz(p)) / c.h;
    const float cap = std::min(sel(c.vMax, c.vFresh + 2.f, x.w < 0.2f), p.w + c.dvMax);
    const float sp = length(v);
    if (sp > cap) v = v * (quot(cap, sp));
    s_[2 * MAX + i] = f4(v, 0.f);
    s_[i] = f4(xyz(x), x.w + c.h);
}

int64_t MirrorGrains::step(const StepInput& in) {
    const int64_t seq = ++seq_;
    g_round = round_seed ? (round_seed * 0xD1B54A32D192ED03ull + uint64_t(seq)) | 1 : 0;
    if (auto r = g_.take_rect()) {
        const int V = int(v_);
        const int z0 = std::max(0, (*r)[1]), z1 = std::min(V - 1, (*r)[3]), x0 = std::max(0, (*r)[0]), x1 = std::min(V - 1, (*r)[2]);
        for (int z = z0; z <= z1; ++z)
            for (int x = x0; x <= x1; ++x) h_[size_t(z) * v_ + size_t(x)] = float(g_.height(size_t(z) * v_ + size_t(x)));
    }
    d_.assign(in.data.begin(), in.data.end());
    P c{};
    c.n = in.n; c.nB = in.n_b; c.nBed = in.n_bed; c.h = float(in.h);
    c.R = float(prm_.r); c.cellS = float(prm_.cell_s); c.gy = float(prm_.gy);
    c.muS = float(prm_.mu_s); c.muK = float(prm_.mu_k); c.muG = float(prm_.mu_g); c.omega = float(prm_.omega);
    c.vMax = float(prm_.v_max); c.vFresh = float(prm_.v_fresh); c.dvMax = float(prm_.dv_max); c.nOps = in.n_ops;
    c.tN = float(g_.n_cells); c.tV = v_; c.tCell = float(g_.cell); c.tHalf = float(g_.half);
    c.bkOff = in.bk_off; c.bedOff = in.bed_off; c.bedHOff = in.bed_h_off; c.opsOff = in.ops_off;
    c.damp = float(prm_.damp); c.plate = float(prm_.plate); c.under_floor = float(prm_.under_floor); c.max = prm_.max;
    const uint32_t subs = std::min<uint32_t>(MAX_SUB, in.substeps);
    if (in.n_ops > 0) edits(c);
    if (in.n > 0) {
        const uint32_t SORTED = 5 * prm_.max, STARTS = 6 * prm_.max, RANK = 4 * prm_.max;
        for (uint32_t s = 0; s < subs; ++s) {
            c.sub = s;
            std::fill(c_.begin(), c_.end(), 0u);
            if (rank_seed) {
                // A shuffled arrival order (Fisher-Yates, splitmix64), as GPU threads might reach the counters.
                if (rank_state_ == 0) rank_state_ = rank_seed * 0xD1B54A32D192ED03ull;
                std::vector<uint32_t> order(in.n);
                for (uint32_t i = 0; i < in.n; ++i) order[i] = i;
                for (uint32_t i = in.n; i > 1; --i) {
                    uint64_t z = (rank_state_ += 0x9E3779B97F4A7C15ull);
                    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
                    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
                    z ^= z >> 31;
                    std::swap(order[i - 1], order[size_t(z % i)]);
                }
                for (uint32_t i : order) predict(c, i);
            } else if (reverse_ranks)
                for (uint32_t i = in.n; i-- > 0;) predict(c, i);
            else
                for (uint32_t i = 0; i < in.n; ++i) predict(c, i);
            scan();
            for (uint32_t i = 0; i < in.n; ++i) i_[SORTED + i_[STARTS + i_[4 * i + 3]] + i_[RANK + i]] = i;
            for (uint32_t it = 0; it < prm_.iters; ++it) {
                for (uint32_t i = 0; i < in.n; ++i) contacts(c, i);
                for (uint32_t i = 0; i < in.n; ++i) boundary(c, i);
            }
            for (uint32_t i = 0; i < in.n; ++i) finish(c, i);
        }
    }
    g_round = 0;
    Snapshot sn;
    sn.seq = seq; sn.n = in.n;
    sn.x.resize(size_t(in.n) * 4); sn.v.resize(size_t(in.n) * 4);
    std::memcpy(sn.x.data(), &s_[0], size_t(in.n) * 16);
    std::memcpy(sn.v.data(), &s_[2 * size_t(prm_.max)], size_t(in.n) * 16);
    snap_ = std::move(sn);
    return seq;
}

void MirrorGrains::load_state(std::span<const float> x, std::span<const float> v) {
    const size_t n = std::min(x.size(), v.size()) / 4;
    for (size_t i = 0; i < n; ++i) {
        s_[i] = F4{x[i * 4], x[i * 4 + 1], x[i * 4 + 2], x[i * 4 + 3]};
        s_[prm_.max + i] = s_[i];
        s_[2 * size_t(prm_.max) + i] = F4{v[i * 4], v[i * 4 + 1], v[i * 4 + 2], 0.f};
    }
}

std::optional<Snapshot> MirrorGrains::take_snapshot() {
    auto s = std::move(snap_);
    snap_.reset();
    return s;
}

}  // namespace sim
