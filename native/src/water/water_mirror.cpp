#include "water/water_mirror.hpp"

#include <algorithm>
#include <cmath>

namespace water {
namespace {
constexpr int FS = int(kFine);
}

WaterMirror::WaterMirror(const terrain::Ground& g, const Coarse& init) {
    const size_t n = size_t(kFine) * kFine;
    bed_.assign(n, 0.f);
    river_.assign(n, kNone);
    out_level_.assign(n, kNone);
    rough_.assign(n, 0.f);
    for (int s = 0; s < 2; ++s) {
        wet_[s].assign(n, 0.f);
        depth_[s].assign(n, 0.f);
        flux_[s].assign(n, F4{});
    }
    summary_.assign(size_t(kCoarse) * kCoarse, F4{});
    wet_map_.assign(size_t(kCoarse) * kCoarse, 0);
    refresh_bed(g, 0, 0, FS - 1, FS - 1);
    for (int b = 0; b < FS; ++b)
        for (int a = 0; a < FS; ++a) {
            const size_t i = fi(uint32_t(a), uint32_t(b)), j = size_t(b >> 1) * kCoarse + size_t(a >> 1);
            river_[i] = init.river[j];
            out_level_[i] = init.out_level[j];
            rough_[i] = init.rough[j];
            const double level = init.depth[j] > 0 ? double(init.bed[j]) + double(init.depth[j]) : double(kNone);
            const double d = level > double(kNone) ? std::max(0.0, level - double(bed_[i])) : 0.0;
            wet_[0][i] = d > double(kMinDepth) ? 1.f : 0.f;
            depth_[0][i] = float(d);
            if (d > 0) flux_[0][i] = {float(init.fxp[j] / 2.0), float(init.fxn[j] / 2.0), float(init.fzp[j] / 2.0), float(init.fzn[j] / 2.0)};
        }
    update_wet();
}

void WaterMirror::refresh_bed(const terrain::Ground& g, int a0, int b0, int a1, int b1) {
    const size_t V = g.v;
    auto h = [&](size_t i) { return double(g.rock[i]) + double(g.soil[i]) + double(g.loose[i]); };
    for (int b = b0; b <= b1; ++b)
        for (int a = a0; a <= a1; ++a) {
            const size_t i = size_t(b) * V + size_t(a);
            bed_[size_t(b) * kFine + a] = float((h(i) + h(i + 1) + h(i + V) + h(i + V + 1)) * 0.25);
        }
}

void WaterMirror::surface_changed(const terrain::Ground& g, int x0, int z0, int x1, int z1) {
    refresh_bed(g, std::max(0, x0 - 1), std::max(0, z0 - 1), std::min(FS - 1, x1), std::min(FS - 1, z1));
}

void WaterMirror::flux_pass(int x, int z, std::span<const Push> pushes) {
    const int s = cur_;
    const size_t i = size_t(z) * kFine + x;
    const float d = depth_[s][i];
    F4 f = flux_[s][i];
    for (const Push& p : pushes) {
        if (int(p.a) != x || int(p.b) != z) continue;
        const float q = d * kCell * 0.45f, e = p.strength;
        const float nx = f.x - f.y + (q * p.vx - (f.x - f.y)) * e;
        const float nz = f.z - f.w + (q * p.vz - (f.z - f.w)) * e;
        f = {std::max(0.f, nx), std::max(0.f, -nx), std::max(0.f, nz), std::max(0.f, -nz)};
    }
    F4& out = flux_[s ^ 1][i];
    if (d <= 0 || x == 0 || z == 0 || x == FS - 1 || z == FS - 1) {
        out = {};
        return;
    }
    const float h = bed_[i] + d;
    const float dd = std::max(d, 0.02f);
    const float sp = (f.x + f.y + f.z + f.w) / (kCell * dd);
    const float rough = rough_[i];
    const float damp = 1.f / (1.f + kDt * (0.004f + 0.06f * std::max(0.f, 1.f - sp * 5.f) + rough * sp / std::pow(dd, 4.f / 3.f) +
                                         0.0015f / (d * d + 2e-4f)));
    F4 o{std::max(0.f, f.x * damp + kPipe * (h - lvl(x + 1, z, s))), std::max(0.f, f.y * damp + kPipe * (h - lvl(x - 1, z, s))),
         std::max(0.f, f.z * damp + kPipe * (h - lvl(x, z + 1, s))), std::max(0.f, f.w * damp + kPipe * (h - lvl(x, z - 1, s)))};
    const float sum = o.x + o.y + o.z + o.w;
    if (sum > 0) {
        const float k = std::min(1.f, (d * kArea) / (sum * kDt));
        o = {o.x * k, o.y * k, o.z * k, o.w * k};
    }
    out = o;
}

void WaterMirror::depth_pass(int x, int z) {
    const int s = cur_, t = cur_ ^ 1;  // state s in, flux t (new) in, state t out
    const size_t i = size_t(z) * kFine + x;
    const float d = depth_[s][i];
    const F4& f = flux_[t][i];
    const float outf = f.x + f.y + f.z + f.w;
    float inn = 0;
    if (x > 0) inn += flux_[t][i - 1].x;
    if (x < FS - 1) inn += flux_[t][i + 1].y;
    if (z > 0) inn += flux_[t][i - kFine].z;
    if (z < FS - 1) inn += flux_[t][i + kFine].w;
    float nd = d;
    const float b = bed_[i];
    if (d > 0 || inn > 0) {
        nd = d + kDt * (inn - outf) / kArea;
        if (x == 0 || z == 0 || x == FS - 1 || z == FS - 1) nd = 0;
        else if (out_level_[i] > kNone) nd = std::min(nd, std::max(0.f, out_level_[i] - b));
        else if (nd < kFilm) nd = std::max(0.f, nd - kSoak * kDt);
        if (nd < 1e-6f) nd = 0;
    }
    if (river_[i] > kNone) nd = std::max(0.f, river_[i] - b);
    depth_[t][i] = nd;
    wet_[t][i] = nd > kMinDepth ? 1.f : std::max(0.f, wet_[s][i] - kDry * kDt);
}

void WaterMirror::tick(std::span<const Push> pushes) {
    for (int step = 0; step < 2; ++step) {
        const std::span<const Push> p = step == 0 ? pushes.first(std::min<size_t>(pushes.size(), kMaxPush)) : std::span<const Push>{};
        for (int z = 0; z < FS; ++z)
            for (int x = 0; x < FS; ++x) flux_pass(x, z, p);
        for (int z = 0; z < FS; ++z)
            for (int x = 0; x < FS; ++x) depth_pass(x, z);
        cur_ ^= 1;
    }
    summary_pass();
}

void WaterMirror::vel(int x, int z, float& vx, float& vz) const {
    const int s = cur_;
    const size_t i = size_t(z) * kFine + x;
    const float d = std::max(depth_[s][i], 0.02f) * kCell;
    const F4& f = flux_[s][i];
    const float inL = x > 0 ? flux_[s][i - 1].x - f.y : 0.f;
    const float inR = x < FS - 1 ? f.x - flux_[s][i + 1].y : 0.f;
    const float inD = z > 0 ? flux_[s][i - kFine].z - f.w : 0.f;
    const float inU = z < FS - 1 ? f.z - flux_[s][i + kFine].w : 0.f;
    vx = (inL + inR) * 0.5f / d;
    vz = (inD + inU) * 0.5f / d;
}

float WaterMirror::fall(int x, int z) const {
    const int s = cur_;
    const size_t i = size_t(z) * kFine + x;
    const float hs = lvl(x, z, s);
    float fl = 0;
    const F4& f = flux_[s][i];
    if (x > 0) fl = std::max(fl, (bed_[i - 1] - hs) * flux_[s][i - 1].x);
    if (x < FS - 1) fl = std::max(fl, (bed_[i + 1] - hs) * flux_[s][i + 1].y);
    if (z > 0) fl = std::max(fl, (bed_[i - kFine] - hs) * flux_[s][i - kFine].z);
    if (z < FS - 1) fl = std::max(fl, (bed_[i + kFine] - hs) * flux_[s][i + kFine].w);
    float lip = 0;
    if (x < FS - 1) lip = std::max(lip, (hs - lvl(x + 1, z, s) - 0.2f) * f.x);
    if (x > 0) lip = std::max(lip, (hs - lvl(x - 1, z, s) - 0.2f) * f.y);
    if (z < FS - 1) lip = std::max(lip, (hs - lvl(x, z + 1, s) - 0.2f) * f.z);
    if (z > 0) lip = std::max(lip, (hs - lvl(x, z - 1, s) - 0.2f) * f.w);
    return std::max(fl, lip * 0.6f) * 2.f;
}

void WaterMirror::summary_pass() {
    for (int B = 0; B < int(kCoarse); ++B)
        for (int A = 0; A < int(kCoarse); ++A) {
            float ds = 0, fl = 0, vx = 0, vz = 0, w = 0;
            for (int k = 0; k < 4; ++k) {
                const int x = 2 * A + (k & 1), z = 2 * B + (k >> 1);
                const float d = depth_[cur_][size_t(z) * kFine + x];
                ds += d;
                if (d > kMinDepth) {
                    float ux, uz;
                    vel(x, z, ux, uz);
                    vx += ux * d;
                    vz += uz * d;
                    w += d;
                    fl = std::max(fl, fall(x, z));
                }
            }
            summary_[size_t(B) * kCoarse + A] = {ds * 0.25f, w > 0 ? vx / w : 0.f, w > 0 ? vz / w : 0.f, fl};
        }
}

void WaterMirror::update_wet() {
    for (int B = 0; B < int(kCoarse); ++B)
        for (int A = 0; A < int(kCoarse); ++A) {
            float w = 0;
            for (int k = 0; k < 4; ++k) w = std::max(w, wet_[cur_][size_t(2 * B + (k >> 1)) * kFine + 2 * A + (k & 1)]);
            wet_map_[size_t(B) * kCoarse + A] = uint8_t(std::lround(std::clamp(w, 0.f, 1.f) * 255.f));
        }
}

}  // namespace water
