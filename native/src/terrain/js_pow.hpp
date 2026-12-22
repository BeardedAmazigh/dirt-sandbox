// Math.pow computed as V8 computes it: a port of V8's ieee754::pow (fdlibm 5.3's e_pow.c, as V8 12 transcribed it), with
// JavaScript's rules for a NaN exponent and for +-1 to an infinite power. The C++ standard library's pow
// differs from it by an ulp here and there (and between MSVC and glibc), which shows in colours the
// browser derives with it (the machines' paint, sRGB conversions); this gives the browser's bits.
// Checked against node's Math.pow by tests/js_pow_tests.cpp (data from tests/reference/make_pow_reference.ts).
//
// ====================================================
// Copyright (C) 2004 by Sun Microsystems, Inc. All rights reserved.
//
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.
// ====================================================
#pragma once

#include "terrain/js_trig.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace js {
namespace fdlibm {

inline double set_low(double x, uint32_t lo) { return from_words(uint32_t(high(x)), lo); }
inline double set_high(double x, uint32_t hi) { return from_words(hi, low(x)); }

inline double pow(double x, double y) {
    constexpr double bp[] = {1.0, 1.5}, dp_h[] = {0.0, 5.84962487220764160156e-01}, dp_l[] = {0.0, 1.35003920212974897128e-08};
    constexpr double zero = 0.0, one = 1.0, two = 2.0, two53 = 9007199254740992.0, huge = 1.0e300, tiny = 1.0e-300;
    constexpr double L1 = 5.99999999999994648725e-01, L2 = 4.28571428578550184252e-01, L3 = 3.33333329818377432918e-01,
                     L4 = 2.72728123808534006489e-01, L5 = 2.30660745775561754067e-01, L6 = 2.06975017800338417784e-01;
    constexpr double P1 = 1.66666666666666019037e-01, P2 = -2.77777777770155933842e-03, P3 = 6.61375632143793436117e-05,
                     P4 = -1.65339022054652515390e-06, P5 = 4.13813679705723846039e-08;
    constexpr double lg2 = 6.93147180559945286227e-01, lg2_h = 6.93147182464599609375e-01, lg2_l = -1.90465429995776804525e-09;
    constexpr double ovt = 8.0085662595372944372e-17;
    constexpr double cp = 9.61796693925975554329e-01, cp_h = 9.61796700954437255859e-01, cp_l = -7.02846165095275826516e-09;
    constexpr double ivln2 = 1.44269504088896338700e+00, ivln2_h = 1.44269502162933349609e+00, ivln2_l = 1.92596299112661746887e-08;

    double z, ax, z_h, z_l, p_h, p_l, y1, t1, t2, r, s, t, u, v, w;
    int32_t i, j, k, yisint, n;
    const int32_t hx = high(x), hy = high(y);
    const uint32_t lx = low(x), ly = low(y);
    int32_t ix = hx & 0x7fffffff;
    const int32_t iy = hy & 0x7fffffff;

    if ((uint32_t(iy) | ly) == 0) return one;  // x**0 = 1
    if (ix > 0x7ff00000 || (ix == 0x7ff00000 && lx != 0) || iy > 0x7ff00000 || (iy == 0x7ff00000 && ly != 0)) return x + y;

    // yisint: 0 y is not an integer, 1 an odd integer, 2 an even one (only needed for x < 0)
    yisint = 0;
    if (hx < 0) {
        if (iy >= 0x43400000) yisint = 2;
        else if (iy >= 0x3ff00000) {
            k = (iy >> 20) - 0x3ff;
            if (k > 20) {
                const uint32_t jj = ly >> (52 - k);
                if ((jj << (52 - k)) == ly) yisint = 2 - int32_t(jj & 1);
            } else if (ly == 0) {
                j = iy >> (20 - k);
                if ((j << (20 - k)) == iy) yisint = 2 - (j & 1);
            }
        }
    }

    if (ly == 0) {
        if (iy == 0x7ff00000) {  // y is +-inf
            if (((ix - 0x3ff00000) | int32_t(lx)) == 0) return y - y;
            if (ix >= 0x3ff00000) return hy >= 0 ? y : zero;
            return hy < 0 ? -y : zero;
        }
        if (iy == 0x3ff00000) return hy < 0 ? one / x : x;  // y is +-1
        if (hy == 0x40000000) return x * x;                 // y is 2
        if (hy == 0x3fe00000 && hx >= 0) return std::sqrt(x);  // y is 0.5 (sqrt is correctly rounded everywhere)
    }

    ax = std::fabs(x);
    if (lx == 0 && (ix == 0x7ff00000 || ix == 0 || ix == 0x3ff00000)) {  // x is +-0, +-inf, +-1
        z = ax;
        if (hy < 0) z = one / z;
        if (hx < 0) {
            if (((ix - 0x3ff00000) | yisint) == 0) z = (z - z) / (z - z);
            else if (yisint == 1) z = -z;
        }
        return z;
    }

    n = hx < 0 ? 0 : 1;  // fdlibm: (hx >> 31) + 1
    if ((n | yisint) == 0) return (x - x) / (x - x);  // (x < 0)**(non-int) is NaN

    s = one;
    if ((n | (yisint - 1)) == 0) s = -one;  // (-ve)**(odd int)

    if (iy > 0x41e00000) {  // |y| > 2**31
        if (iy > 0x43f00000) {  // |y| > 2**64: must over- or underflow
            if (ix <= 0x3fefffff) return hy < 0 ? huge * huge : tiny * tiny;
            if (ix >= 0x3ff00000) return hy > 0 ? huge * huge : tiny * tiny;
        }
        if (ix < 0x3fefffff) return hy < 0 ? s * huge * huge : s * tiny * tiny;
        if (ix > 0x3ff00000) return hy > 0 ? s * huge * huge : s * tiny * tiny;
        // |1 - x| <= 2**-20: log(x) by x - x^2/2 + x^3/3 - x^4/4
        t = ax - one;
        w = (t * t) * (0.5 - t * (0.3333333333333333333333 - t * 0.25));
        u = ivln2_h * t;
        v = t * ivln2_l - w * ivln2;
        t1 = set_low(u + v, 0);
        t2 = v - (t1 - u);
    } else {
        double ss, s2, s_h, s_l, t_h, t_l;
        n = 0;
        if (ix < 0x00100000) {  // subnormal x
            ax *= two53;
            n -= 53;
            ix = high(ax);
        }
        n += (ix >> 20) - 0x3ff;
        j = ix & 0x000fffff;
        ix = j | 0x3ff00000;
        if (j <= 0x3988E) k = 0;       // |x| < sqrt(3/2)
        else if (j < 0xBB67A) k = 1;  // |x| < sqrt(3)
        else {
            k = 0;
            n += 1;
            ix -= 0x00100000;
        }
        ax = set_high(ax, uint32_t(ix));

        // ss = s_h + s_l = (x - 1) / (x + 1) or (x - 1.5) / (x + 1.5)
        u = ax - bp[k];
        v = one / (ax + bp[k]);
        ss = u * v;
        s_h = set_low(ss, 0);
        t_h = from_words(uint32_t(((ix >> 1) | 0x20000000) + 0x00080000 + (k << 18)), 0);
        t_l = ax - (t_h - bp[k]);
        s_l = v * ((u - s_h * t_h) - s_h * t_l);
        // log(ax)
        s2 = ss * ss;
        r = s2 * s2 * (L1 + s2 * (L2 + s2 * (L3 + s2 * (L4 + s2 * (L5 + s2 * L6)))));
        r += s_l * (s_h + ss);
        s2 = s_h * s_h;
        t_h = set_low(3.0 + s2 + r, 0);
        t_l = r - ((t_h - 3.0) - s2);
        u = s_h * t_h;
        v = s_l * t_h + t_l * ss;
        p_h = set_low(u + v, 0);
        p_l = v - (p_h - u);
        z_h = cp_h * p_h;
        z_l = cp_l * p_h + p_l * cp + dp_l[k];
        t = double(n);
        t1 = set_low(((z_h + z_l) + dp_h[k]) + t, 0);
        t2 = z_l - (((t1 - t) - dp_h[k]) - z_h);
    }

    // (y1 + y2) * (t1 + t2)
    y1 = set_low(y, 0);
    p_l = (y - y1) * t1 + y * t2;
    p_h = y1 * t1;
    z = p_l + p_h;
    j = high(z);
    i = int32_t(low(z));
    if (j >= 0x40900000) {  // z >= 1024
        if (((j - 0x40900000) | i) != 0) return s * huge * huge;
        if (p_l + ovt > z - p_h) return s * huge * huge;
    } else if ((j & 0x7fffffff) >= 0x4090cc00) {  // z <= -1075
        if (((uint32_t(j) - 0xc090cc00u) | uint32_t(i)) != 0) return s * tiny * tiny;
        if (p_l <= z - p_h) return s * tiny * tiny;
    }
    // 2**(p_h + p_l)
    i = j & 0x7fffffff;
    k = (i >> 20) - 0x3ff;
    n = 0;
    if (i > 0x3fe00000) {  // |z| > 0.5: n = [z + 0.5]
        n = j + (0x00100000 >> (k + 1));
        k = ((n & 0x7fffffff) >> 20) - 0x3ff;
        t = from_words(uint32_t(n & ~(0x000fffff >> k)), 0);
        n = ((n & 0x000fffff) | 0x00100000) >> (20 - k);
        if (j < 0) n = -n;
        p_h -= t;
    }
    t = set_low(p_l + p_h, 0);
    u = t * lg2_h;
    v = (p_l - (t - p_h)) * lg2 + t * lg2_l;
    z = u + v;
    w = v - (z - u);
    t = z * z;
    t1 = z - t * (P1 + t * (P2 + t * (P3 + t * (P4 + t * P5))));
    // V8's bracketing (fdlibm has (z * t1) / (t1 - two) - (w + z * w)); node computes this one.
    r = (z * t1) / ((t1 - two) - (w + z * w));
    z = one - (r - z);
    j = high(z);
    j += int32_t(uint32_t(n) << 20);
    if ((j >> 20) <= 0) z = std::scalbn(z, n);  // subnormal result
    else z = set_high(z, uint32_t(high(z) + int32_t(uint32_t(n) << 20)));
    return s * z;
}

}  // namespace fdlibm

/// Math.pow.
inline double pow(double x, double y) {
    if (std::isnan(y)) return std::numeric_limits<double>::quiet_NaN();
    if (std::isinf(y) && (x == 1 || x == -1)) return std::numeric_limits<double>::quiet_NaN();
    return fdlibm::pow(x, y);
}

}  // namespace js
