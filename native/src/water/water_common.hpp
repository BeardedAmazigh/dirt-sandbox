// The browser's GPU water (src/gpu/waterGpu.ts) constants and its hand-over from the CPU water,
// shared by the CPU mirror (water_mirror.hpp) and the native GPU version (gpu/water_gpu.hpp).
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

namespace water {

/// Fine cells per side (one per terrain cell, 0.25 m) and coarse cells per side (the CPU water's 0.5 m).
constexpr uint32_t kFine = 2048, kCoarse = kFine / 2;
constexpr double kCellD = 0.25, kG = 9.81, kDtD = 1.0 / 60;  // two steps per 30 Hz tick
constexpr float kCell = float(kCellD), kDt = float(kDtD), kArea = float(kCellD * kCellD);
constexpr float kPipe = float(kDtD * kG * kCellD);  // as JS computes DT * G * FWC
constexpr float kNone = -1e9f, kMinDepth = 0.004f, kSoak = 0.0004f, kFilm = 0.015f;
constexpr float kDry = float(8.0 / 255);
constexpr uint32_t kMaxPush = 32;
constexpr double kHalf = kFine * kCellD / 2;

/// What the GPU water takes from the CPU water at start (coarse grid, row-major, z rows): its free
/// water, river inflow level and outflow level (kNone where there is none), roughness g·n², flows.
struct Coarse {
    std::vector<float> bed, depth, river, out_level, rough, fxp, fxn, fzp, fzn;
    Coarse() {
        const size_t n = size_t(kCoarse) * kCoarse;
        for (auto* v : {&bed, &depth, &rough, &fxp, &fxn, &fzp, &fzn}) v->assign(n, 0.f);
        river.assign(n, kNone);
        out_level.assign(n, kNone);
    }
};

/// Four floats (flux +x, -x, +z, -z; or a summary: depth, flow x, flow z, fall).
struct F4 {
    float x = 0, y = 0, z = 0, w = 0;
};

/// A machine dragging the water: fine cell (a, b), velocity (vx, vz), strength.
struct Push {
    float a, b, vx, vz, strength, pad[3];
};

/// Fine cell of a world position (x, z in metres, map centred on 0), or false off the inner map.
inline bool push_cell(double x, double z, float& a, float& b) {
    const int ia = int(std::floor((x + kHalf) / kCellD)), ib = int(std::floor((z + kHalf) / kCellD));
    if (ia < 1 || ib < 1 || ia >= int(kFine) - 1 || ib >= int(kFine) - 1) return false;
    a = float(ia);
    b = float(ib);
    return true;
}

}  // namespace water
