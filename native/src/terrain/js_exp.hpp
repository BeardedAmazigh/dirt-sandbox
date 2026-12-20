// Math.exp, Math.expm1, Math.tanh, Math.tan and Math.atan as V8 12.4 computes them (src/base/ieee754.cc, fdlibm
// 5.3), so the native machines (chassis.ts) give the browser game's bits on every compiler and CPU.
// Like js_trig.hpp, tan falls back to std::tan beyond 2^19 * pi/2, which nothing in the game passes.
//
// ====================================================
// Copyright (C) 1993, 2004 by Sun Microsystems, Inc. All rights reserved.
//
// Developed at SunPro, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.
// ====================================================
#pragma once

#include "terrain/js_trig.hpp"

#include <cmath>
#include <cstdint>

namespace js {
namespace fdlibm {

inline double with_low(double x, uint32_t lo) { return from_words(uint32_t(high(x)), lo); }
inline double with_high(double x, uint32_t hi) { return from_words(hi, low(x)); }

inline double kernel_tan(double x, double y, int iy) {
    static constexpr double T[] = {3.33333333333334091986e-01, 1.33333333333201242699e-01, 5.39682539762260521377e-02,
                                   2.18694882948595424599e-02, 8.86323982359930005737e-03, 3.59207910759131235356e-03,
                                   1.45620945432529025516e-03, 5.88041240820264096874e-04, 2.46463134818469906812e-04,
                                   7.81794442939557092300e-05, 7.14072491382608190305e-05, -1.85586374855275456654e-05,
                                   2.59073051863633712884e-05};
    constexpr double one = 1.0, pio4 = 7.85398163397448278999e-01, pio4lo = 3.06161699786838301793e-17;
    double z, r, v, w, s;
    const int32_t hx = high(x), ix = hx & 0x7fffffff;
    if (ix < 0x3e300000) {  // |x| < 2^-28
        if (int(x) == 0) {
            if (((uint32_t(ix) | low(x)) | uint32_t(iy + 1)) == 0) return one / std::fabs(x);
            if (iy == 1) return x;
            double a, t;
            z = w = x + y;
            z = with_low(z, 0);
            v = y - (z - x);
            t = a = -one / w;
            t = with_low(t, 0);
            s = one + t * z;
            return t + a * (s + t * v);
        }
    }
    if (ix >= 0x3fe59428) {  // |x| >= 0.6744
        if (hx < 0) { x = -x; y = -y; }
        z = pio4 - x;
        w = pio4lo - y;
        x = z + w;
        y = 0.0;
    }
    z = x * x;
    w = z * z;
    r = T[1] + w * (T[3] + w * (T[5] + w * (T[7] + w * (T[9] + w * T[11]))));
    v = z * (T[2] + w * (T[4] + w * (T[6] + w * (T[8] + w * (T[10] + w * T[12])))));
    s = z * x;
    r = y + z * (s * (r + v) + y);
    r += T[0] * s;
    w = x + r;
    if (ix >= 0x3fe59428) {
        v = iy;
        return (1 - ((hx >> 30) & 2)) * (v - 2.0 * (x - (w * w / (w + v) - r)));
    }
    if (iy == 1) return w;
    double a, t;
    z = w;
    z = with_low(z, 0);
    v = r - (z - x);
    t = a = -1.0 / w;
    t = with_low(t, 0);
    s = 1.0 + t * z;
    return t + a * (s + t * v);
}

}  // namespace fdlibm

inline double exp(double x) {
    using namespace fdlibm;
    constexpr double one = 1.0, halF[2] = {0.5, -0.5}, o_threshold = 7.09782712893383973096e+02,
                     u_threshold = -7.45133219101941108420e+02,
                     ln2HI[2] = {6.93147180369123816490e-01, -6.93147180369123816490e-01},
                     ln2LO[2] = {1.90821492927058770002e-10, -1.90821492927058770002e-10},
                     invln2 = 1.44269504088896338700e+00, P1 = 1.66666666666666019037e-01,
                     P2 = -2.77777777770155933842e-03, P3 = 6.61375632143793436117e-05,
                     P4 = -1.65339022054652515390e-06, P5 = 4.13813679705723846039e-08, E = 2.718281828459045;
    static volatile double huge = 1.0e+300, twom1000 = 9.33263618503218878990e-302, two1023 = 8.988465674311579539e307;
    double y, hi = 0.0, lo = 0.0, c, t, twopk;
    int32_t k = 0;
    uint32_t hx = uint32_t(high(x));
    const int32_t xsb = int32_t((hx >> 31) & 1);
    hx &= 0x7fffffff;
    if (hx >= 0x40862e42) {  // |x| >= 709.78...
        if (hx >= 0x7ff00000) {
            if (((hx & 0xfffff) | low(x)) != 0) return x + x;  // NaN
            return xsb == 0 ? x : 0.0;
        }
        if (x > o_threshold) return huge * huge;
        if (x < u_threshold) return twom1000 * twom1000;
    }
    if (hx > 0x3fd62e42) {      // |x| > 0.5 ln2
        if (hx < 0x3ff0a2b2) {  // and |x| < 1.5 ln2
            if (x == 1.0) return E;
            hi = x - ln2HI[xsb];
            lo = ln2LO[xsb];
            k = 1 - xsb - xsb;
        } else {
            k = static_cast<int>(invln2 * x + halF[xsb]);
            t = k;
            hi = x - t * ln2HI[0];
            lo = t * ln2LO[0];
        }
        x = hi - lo;
    } else if (hx < 0x3e300000) {  // |x| < 2^-28
        if (huge + x > one) return one + x;
    } else {
        k = 0;
    }
    t = x * x;
    if (k >= -1021) twopk = from_words(uint32_t(0x3ff00000 + static_cast<int32_t>(static_cast<uint32_t>(k) << 20)), 0);
    else twopk = from_words(0x3ff00000 + (static_cast<uint32_t>(k + 1000) << 20), 0);
    c = x - t * (P1 + t * (P2 + t * (P3 + t * (P4 + t * P5))));
    if (k == 0) return one - ((x * c) / (c - 2.0) - x);
    y = one - ((lo - (x * c) / (2.0 - c)) - hi);
    if (k >= -1021) {
        if (k == 1024) return y * 2.0 * two1023;
        return y * twopk;
    }
    return y * twopk * twom1000;
}

inline double expm1(double x) {
    using namespace fdlibm;
    constexpr double one = 1.0, tiny = 1.0e-300, o_threshold = 7.09782712893383973096e+02,
                     ln2_hi = 6.93147180369123816490e-01, ln2_lo = 1.90821492927058770002e-10,
                     invln2 = 1.44269504088896338700e+00, Q1 = -3.33333333333331316428e-02,
                     Q2 = 1.58730158725481460165e-03, Q3 = -7.93650757867487942473e-05,
                     Q4 = 4.00821782732936239552e-06, Q5 = -2.01099218183624371326e-07;
    static volatile double huge = 1.0e+300;
    double y, hi, lo, c = 0, t, e, hxs, hfx, r1, twopk;
    int32_t k;
    uint32_t hx = uint32_t(high(x));
    const uint32_t xsb = hx & 0x80000000;
    hx &= 0x7fffffff;
    if (hx >= 0x4043687a) {      // |x| >= 56 ln2
        if (hx >= 0x40862e42) {  // |x| >= 709.78...
            if (hx >= 0x7ff00000) {
                if (((hx & 0xfffff) | low(x)) != 0) return x + x;
                return xsb == 0 ? x : -1.0;
            }
            if (x > o_threshold) return huge * huge;
        }
        if (xsb != 0) {
            if (x + tiny < 0.0) return tiny - one;
        }
    }
    if (hx > 0x3fd62e42) {
        if (hx < 0x3ff0a2b2) {
            if (xsb == 0) { hi = x - ln2_hi; lo = ln2_lo; k = 1; }
            else { hi = x + ln2_hi; lo = -ln2_lo; k = -1; }
        } else {
            k = static_cast<int32_t>(invln2 * x + (xsb == 0 ? 0.5 : -0.5));
            t = k;
            hi = x - t * ln2_hi;
            lo = t * ln2_lo;
        }
        x = hi - lo;
        c = (hi - x) - lo;
    } else if (hx < 0x3c900000) {  // |x| < 2^-54
        t = huge + x;
        return x - (t - (huge + x));
    } else {
        k = 0;
    }
    hfx = 0.5 * x;
    hxs = x * hfx;
    r1 = one + hxs * (Q1 + hxs * (Q2 + hxs * (Q3 + hxs * (Q4 + hxs * Q5))));
    t = 3.0 - r1 * hfx;
    e = hxs * ((r1 - t) / (6.0 - x * t));
    if (k == 0) return x - (x * e - hxs);
    twopk = from_words(uint32_t(0x3ff00000 + static_cast<int32_t>(static_cast<uint32_t>(k) << 20)), 0);
    e = (x * (e - c) - c);
    e -= hxs;
    if (k == -1) return 0.5 * (x - e) - 0.5;
    if (k == 1) {
        if (x < -0.25) return -2.0 * (e - (x + 0.5));
        return one + 2.0 * (x - e);
    }
    if (k <= -2 || k > 56) {
        y = one - (e - x);
        if (k == 1024) y = y * 2.0 * 8.98846567431158e+307;
        else y = y * twopk;
        return y - one;
    }
    t = one;
    if (k < 20) {
        t = with_high(t, uint32_t(0x3ff00000 - (0x200000 >> k)));
        y = t - (e - x);
        y = y * twopk;
    } else {
        t = with_high(t, uint32_t((0x3ff - k) << 20));
        y = x - (e + t);
        y += one;
        y = y * twopk;
    }
    return y;
}

inline double tanh(double x) {
    using namespace fdlibm;
    static const volatile double tiny = 1.0e-300;
    constexpr double one = 1.0, two = 2.0, huge = 1.0e300;
    double t, z;
    const int32_t jx = high(x), ix = jx & 0x7fffffff;
    if (ix >= 0x7ff00000) return jx >= 0 ? one / x + one : one / x - one;
    if (ix < 0x40360000) {  // |x| < 22
        if (ix < 0x3e300000) {
            if (huge + x > one) return x;
        }
        if (ix >= 0x3ff00000) {
            t = js::expm1(two * std::fabs(x));
            z = one - two / (t + two);
        } else {
            t = js::expm1(-two * std::fabs(x));
            z = -t / (t + two);
        }
    } else {
        z = one - tiny;
    }
    return jx >= 0 ? z : -z;
}

/// Math.atan (fdlibm's, as js_trig.hpp's atan2 uses it).
inline double atan(double x) { return fdlibm::atan(x); }

inline double tan(double x) {
    using namespace fdlibm;
    double y[2];
    const int32_t ix = high(x) & 0x7fffffff;
    if (ix <= 0x3fe921fb) return kernel_tan(x, 0.0, 1);
    if (ix >= 0x7ff00000) return x - x;
    int32_t n = 0;
    if (!rem_pio2(x, y, n)) return std::tan(x);
    return kernel_tan(y[0], y[1], 1 - ((n & 1) << 1));
}

}  // namespace js
