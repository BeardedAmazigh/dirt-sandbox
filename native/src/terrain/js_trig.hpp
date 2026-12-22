// sin, cos and atan2 computed the same way on every compiler and CPU: a port of fdlibm 5.3, the
// library V8 has long used for Math functions (V8's ieee754.cc). The C++ standard library's versions
// differ between MSVC and glibc by an ulp here and there; these do not, so map generation gives the
// same bits on Windows and Linux.
//
// Arguments beyond 2^19 * pi/2 (about 823,550) fall back to std::sin/std::cos: fdlibm's large-
// argument reduction is not ported, and nothing in the game passes such values.
//
// ====================================================
// Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//
// Developed at SunPro, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.
// ====================================================
#pragma once

#include <bit>
#include <cmath>
#include <cstdint>

namespace js {
namespace fdlibm {

inline int32_t high(double x) { return int32_t(std::bit_cast<uint64_t>(x) >> 32); }
inline uint32_t low(double x) { return uint32_t(std::bit_cast<uint64_t>(x)); }
inline double from_words(uint32_t hi, uint32_t lo) { return std::bit_cast<double>((uint64_t(hi) << 32) | lo); }

inline double kernel_sin(double x, double y, int iy) {
    constexpr double half = 5.00000000000000000000e-01, S1 = -1.66666666666666324348e-01,
                     S2 = 8.33333333332248946124e-03, S3 = -1.98412698298579493134e-04,
                     S4 = 2.75573137070700676789e-06, S5 = -2.50507602534068634195e-08,
                     S6 = 1.58969099521155010221e-10;
    const int32_t ix = high(x) & 0x7fffffff;
    if (ix < 0x3e400000 && int(x) == 0) return x;  // |x| < 2^-27
    const double z = x * x, v = z * x;
    const double r = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
    if (iy == 0) return x + v * (S1 + z * r);
    return x - ((z * (half * y - v * r) - y) - v * S1);
}

inline double kernel_cos(double x, double y) {
    constexpr double one = 1.0, C1 = 4.16666666666666019037e-02, C2 = -1.38888888888741095749e-03,
                     C3 = 2.48015872894767294178e-05, C4 = -2.75573143513906633035e-07,
                     C5 = 2.08757232129817482790e-09, C6 = -1.13596475577881948265e-11;
    const int32_t ix = high(x) & 0x7fffffff;
    if (ix < 0x3e400000 && int(x) == 0) return one;  // |x| < 2^-27
    const double z = x * x;
    const double r = z * (C1 + z * (C2 + z * (C3 + z * (C4 + z * (C5 + z * C6)))));
    if (ix < 0x3FD33333) return one - (0.5 * z - (z * r - x * y));  // |x| < 0.3
    const double qx = ix > 0x3fe90000 ? 0.28125 : from_words(uint32_t(ix - 0x00200000), 0);  // x/4
    const double hz = 0.5 * z - qx, a = one - qx;
    return a - (hz - (z * r - x * y));
}

/// x reduced by multiples of pi/2: returns n, and the remainder as y[0] + y[1]. false when |x| is
/// too large for this (medium-size) reduction.
inline bool rem_pio2(double x, double y[2], int32_t& n) {
    constexpr double half = 0.5, invpio2 = 6.36619772367581382433e-01, pio2_1 = 1.57079632673412561417e+00,
                     pio2_1t = 6.07710050650619224932e-11, pio2_2 = 6.07710050630396597660e-11,
                     pio2_2t = 2.02226624879595063154e-21, pio2_3 = 2.02226624871116645580e-21,
                     pio2_3t = 8.47842766036889956997e-32;
    static constexpr int32_t npio2_hw[32] = {
        0x3FF921FB, 0x400921FB, 0x4012D97C, 0x401921FB, 0x401F6A7A, 0x4022D97C, 0x4025FDBB, 0x402921FB,
        0x402C463A, 0x402F6A7A, 0x4031475C, 0x4032D97C, 0x40346B9C, 0x4035FDBB, 0x40378FDB, 0x403921FB,
        0x403AB41B, 0x403C463A, 0x403DD85A, 0x403F6A7A, 0x40407E4C, 0x4041475C, 0x4042106C, 0x4042D97C,
        0x4043A28C, 0x40446B9C, 0x404534AC, 0x4045FDBB, 0x4046C6CB, 0x40478FDB, 0x404858EB, 0x404921FB};
    const int32_t hx = high(x), ix = hx & 0x7fffffff;
    if (ix <= 0x3fe921fb) { y[0] = x; y[1] = 0; n = 0; return true; }
    if (ix < 0x4002d97c) {  // |x| < 3pi/4: n = +-1
        if (hx > 0) {
            double z = x - pio2_1;
            if (ix != 0x3ff921fb) { y[0] = z - pio2_1t; y[1] = (z - y[0]) - pio2_1t; }
            else { z -= pio2_2; y[0] = z - pio2_2t; y[1] = (z - y[0]) - pio2_2t; }
            n = 1;
        } else {
            double z = x + pio2_1;
            if (ix != 0x3ff921fb) { y[0] = z + pio2_1t; y[1] = (z - y[0]) + pio2_1t; }
            else { z += pio2_2; y[0] = z + pio2_2t; y[1] = (z - y[0]) + pio2_2t; }
            n = -1;
        }
        return true;
    }
    if (ix > 0x413921fb) return false;  // beyond 2^19 * pi/2
    double t = std::fabs(x);
    const int32_t k = int32_t(t * invpio2 + half);
    const double fn = double(k);
    double r = t - fn * pio2_1, w = fn * pio2_1t;
    if (k < 32 && ix != npio2_hw[k - 1]) {
        y[0] = r - w;
    } else {
        const int32_t j = ix >> 20;
        y[0] = r - w;
        int32_t i = j - ((high(y[0]) >> 20) & 0x7ff);
        if (i > 16) {  // second iteration, good to 118 bits
            t = r;
            w = fn * pio2_2;
            r = t - w;
            w = fn * pio2_2t - ((t - r) - w);
            y[0] = r - w;
            i = j - ((high(y[0]) >> 20) & 0x7ff);
            if (i > 49) {  // third iteration, 151 bits
                t = r;
                w = fn * pio2_3;
                r = t - w;
                w = fn * pio2_3t - ((t - r) - w);
                y[0] = r - w;
            }
        }
    }
    y[1] = (r - y[0]) - w;
    if (hx < 0) { y[0] = -y[0]; y[1] = -y[1]; n = -k; }
    else n = k;
    return true;
}

inline double atan(double x) {
    static constexpr double atanhi[] = {4.63647609000806093515e-01, 7.85398163397448278999e-01,
                                        9.82793723247329054082e-01, 1.57079632679489655800e+00};
    static constexpr double atanlo[] = {2.26987774529616870924e-17, 3.06161699786838301793e-17,
                                        1.39033110312309984516e-17, 6.12323399573676603587e-17};
    static constexpr double aT[] = {3.33333333333329318027e-01,  -1.99999999998764832476e-01,
                                    1.42857142725034663711e-01,  -1.11111104054623557880e-01,
                                    9.09088713343650656196e-02,  -7.69187620504482999495e-02,
                                    6.66107313738753120669e-02,  -5.83357013379057348645e-02,
                                    4.97687799461593236017e-02,  -3.65315727442169155270e-02,
                                    1.62858201153657823623e-02};
    constexpr double one = 1.0, huge = 1.0e300;
    const int32_t hx = high(x), ix = hx & 0x7fffffff;
    int id;
    if (ix >= 0x44100000) {  // |x| >= 2^66
        if (ix > 0x7ff00000 || (ix == 0x7ff00000 && low(x) != 0)) return x + x;  // NaN
        return hx > 0 ? atanhi[3] + atanlo[3] : -atanhi[3] - atanlo[3];
    }
    if (ix < 0x3fdc0000) {  // |x| < 0.4375
        if (ix < 0x3e200000 && huge + x > one) return x;  // |x| < 2^-29
        id = -1;
    } else {
        x = std::fabs(x);
        if (ix < 0x3ff30000) {      // |x| < 1.1875
            if (ix < 0x3fe60000) {  // 7/16 <= |x| < 11/16
                id = 0;
                x = (2.0 * x - one) / (2.0 + x);
            } else {  // 11/16 <= |x| < 19/16
                id = 1;
                x = (x - one) / (x + one);
            }
        } else if (ix < 0x40038000) {  // |x| < 2.4375
            id = 2;
            x = (x - 1.5) / (one + 1.5 * x);
        } else {  // 2.4375 <= |x| < 2^66
            id = 3;
            x = -1.0 / x;
        }
    }
    const double z = x * x, w = z * z;
    const double s1 = z * (aT[0] + w * (aT[2] + w * (aT[4] + w * (aT[6] + w * (aT[8] + w * aT[10])))));
    const double s2 = w * (aT[1] + w * (aT[3] + w * (aT[5] + w * (aT[7] + w * aT[9]))));
    if (id < 0) return x - x * (s1 + s2);
    const double r = atanhi[id] - ((x * (s1 + s2) - atanlo[id]) - x);
    return hx < 0 ? -r : r;
}

}  // namespace fdlibm

inline double sin(double x) {
    using namespace fdlibm;
    const int32_t ix = high(x) & 0x7fffffff;
    if (ix <= 0x3fe921fb) return kernel_sin(x, 0, 0);
    if (ix >= 0x7ff00000) return x - x;  // NaN or infinity
    double y[2];
    int32_t n;
    if (!rem_pio2(x, y, n)) return std::sin(x);
    switch (n & 3) {
        case 0: return kernel_sin(y[0], y[1], 1);
        case 1: return kernel_cos(y[0], y[1]);
        case 2: return -kernel_sin(y[0], y[1], 1);
        default: return -kernel_cos(y[0], y[1]);
    }
}

inline double cos(double x) {
    using namespace fdlibm;
    const int32_t ix = high(x) & 0x7fffffff;
    if (ix <= 0x3fe921fb) return kernel_cos(x, 0);
    if (ix >= 0x7ff00000) return x - x;
    double y[2];
    int32_t n;
    if (!rem_pio2(x, y, n)) return std::cos(x);
    switch (n & 3) {
        case 0: return kernel_cos(y[0], y[1]);
        case 1: return -kernel_sin(y[0], y[1], 1);
        case 2: return -kernel_cos(y[0], y[1]);
        default: return kernel_sin(y[0], y[1], 1);
    }
}

inline double atan2(double y, double x) {
    using namespace fdlibm;
    constexpr double tiny = 1.0e-300, zero = 0.0, pi_o_4 = 7.8539816339744827900E-01,
                     pi_o_2 = 1.5707963267948965580E+00, pi = 3.1415926535897931160E+00,
                     pi_lo = 1.2246467991473531772E-16;
    const int32_t hx = high(x), ix = hx & 0x7fffffff, hy = high(y), iy = hy & 0x7fffffff;
    const uint32_t lx = low(x), ly = low(y);
    if ((uint32_t(ix) | ((lx | (0u - lx)) >> 31)) > 0x7ff00000u ||
        (uint32_t(iy) | ((ly | (0u - ly)) >> 31)) > 0x7ff00000u)
        return x + y;  // NaN
    if (hx == 0x3ff00000 && lx == 0) return fdlibm::atan(y);  // x = 1
    int m = ((hy >> 31) & 1) | ((hx >> 30) & 2);              // 2 * sign(x) + sign(y)
    if ((uint32_t(iy) | ly) == 0) {                            // y = 0
        switch (m) {
            case 0:
            case 1: return y;
            case 2: return pi + tiny;
            default: return -pi - tiny;
        }
    }
    if ((uint32_t(ix) | lx) == 0) return hy < 0 ? -pi_o_2 - tiny : pi_o_2 + tiny;  // x = 0
    if (ix == 0x7ff00000) {                                                         // x is infinite
        if (iy == 0x7ff00000) {
            switch (m) {
                case 0: return pi_o_4 + tiny;
                case 1: return -pi_o_4 - tiny;
                case 2: return 3.0 * pi_o_4 + tiny;
                default: return -3.0 * pi_o_4 - tiny;
            }
        }
        switch (m) {
            case 0: return zero;
            case 1: return -zero;
            case 2: return pi + tiny;
            default: return -pi - tiny;
        }
    }
    if (iy == 0x7ff00000) return hy < 0 ? -pi_o_2 - tiny : pi_o_2 + tiny;  // y is infinite
    const int32_t k = (iy - ix) >> 20;
    double z;
    if (k > 60) {  // |y / x| > 2^60
        z = pi_o_2 + 0.5 * pi_lo;
        m &= 1;
    } else if (hx < 0 && k < -60) {
        z = 0.0;  // |y| / x < -2^60
    } else {
        z = fdlibm::atan(std::fabs(y / x));
    }
    switch (m) {
        case 0: return z;
        case 1: return -z;
        case 2: return pi - (z - pi_lo);
        default: return (z - pi_lo) - pi;
    }
}

/// Math.acos: fdlibm's __ieee754_acos.
inline double acos(double x) {
    using namespace fdlibm;
    constexpr double one = 1.0, pi = 3.14159265358979311600e+00, pio2_hi = 1.57079632679489655800e+00,
                     pio2_lo = 6.12323399573676603587e-17, pS0 = 1.66666666666666657415e-01,
                     pS1 = -3.25565818622400915405e-01, pS2 = 2.01212532134862925881e-01,
                     pS3 = -4.00555345006794114027e-02, pS4 = 7.91534994289814532176e-04,
                     pS5 = 3.47933107596021167570e-05, qS1 = -2.40339491173441421878e+00,
                     qS2 = 2.02094576023350569471e+00, qS3 = -6.88283971605453293030e-01,
                     qS4 = 7.70381505559019352791e-02;
    const int32_t hx = high(x), ix = hx & 0x7fffffff;
    if (ix >= 0x3ff00000) {  // |x| >= 1
        if (((uint32_t(ix) - 0x3ff00000u) | low(x)) == 0) return hx > 0 ? 0.0 : pi + 2.0 * pio2_lo;
        return (x - x) / (x - x);  // NaN
    }
    if (ix < 0x3fe00000) {  // |x| < 0.5
        if (ix <= 0x3c600000) return pio2_hi + pio2_lo;
        const double z = x * x;
        const double p = z * (pS0 + z * (pS1 + z * (pS2 + z * (pS3 + z * (pS4 + z * pS5)))));
        const double q = one + z * (qS1 + z * (qS2 + z * (qS3 + z * qS4)));
        const double r = p / q;
        return pio2_hi - (x - (pio2_lo - x * r));
    }
    if (hx < 0) {  // x < -0.5
        const double z = (one + x) * 0.5;
        const double p = z * (pS0 + z * (pS1 + z * (pS2 + z * (pS3 + z * (pS4 + z * pS5)))));
        const double q = one + z * (qS1 + z * (qS2 + z * (qS3 + z * qS4)));
        const double s = std::sqrt(z);
        const double r = p / q;
        const double w = r * s - pio2_lo;
        return pi - 2.0 * (s + w);
    }
    const double z = (one - x) * 0.5;  // x > 0.5
    const double s = std::sqrt(z);
    const double df = from_words(uint32_t(high(s)), 0);
    const double c = (z - df * df) / (s + df);
    const double p = z * (pS0 + z * (pS1 + z * (pS2 + z * (pS3 + z * (pS4 + z * pS5)))));
    const double q = one + z * (qS1 + z * (qS2 + z * (qS3 + z * qS4)));
    const double r = p / q;
    const double w = r * s + c;
    return 2.0 * (df + w);
}

}  // namespace js
