// JavaScript's arithmetic where it differs from C++'s, for bit-exact ports of the browser's code.
#pragma once

#include <cmath>
#include <cstdint>
#include <initializer_list>

namespace js {

/// Math.round: halves go up (towards +infinity), unlike std::round.
inline double round(double x) {
    const double r = std::floor(x);
    return x - r >= 0.5 ? r + 1 : r;
}

/// Math.hypot as V8 computes it (scaled, compensated sum), which can differ from std::hypot by an ulp.
inline double hypot(std::initializer_list<double> v) {
    double max = 0;
    for (double x : v) max = std::fmax(max, std::fabs(x));
    if (max == 0) return 0;
    double sum = 0, comp = 0;
    for (double x : v) {
        const double n = std::fabs(x) / max;
        const double summand = n * n - comp;
        const double pre = sum + summand;
        comp = (pre - sum) - summand;
        sum = pre;
    }
    return std::sqrt(sum) * max;
}

/// ToInt32 of a double that holds an integer (|x| < 2^63): its low 32 bits.
inline int32_t to_int32(double x) { return int32_t(uint32_t(uint64_t(int64_t(x)))); }

/// src/noise.ts hash2, with JavaScript's double products and int32 conversions.
inline double hash2(double x, double y) {
    const double a = double(to_int32(x)) * 374761393.0 + double(to_int32(y)) * 668265263.0;
    int32_t h = to_int32(a);
    h = to_int32(double(h ^ int32_t(uint32_t(h) >> 13)) * 1274126177.0);
    h = h ^ int32_t(uint32_t(h) >> 16);
    return double(uint32_t(h)) / 4294967295.0;
}

inline double clamp(double x, double lo, double hi) { return std::fmax(lo, std::fmin(hi, x)); }

}  // namespace js
