// The part of three.js's maths (0.187) that the browser's soil grains use (src/granular.ts), ported
// operation for operation so that the results are the same to the bit: Vector2, Vector3, Quaternion
// and Matrix4 in doubles, as JavaScript computes them, with V8's sine, cosine and arc cosine
// (terrain/js_trig.hpp). Only what the grains call is here. Build without FMA contraction.
#pragma once

#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <array>
#include <cmath>

namespace three {

/// Math.max / Math.min of two numbers: NaN wins, and +0 is above -0.
inline double jmax(double a, double b) {
    if (std::isnan(a) || std::isnan(b)) return NAN;
    if (a == b) return std::signbit(a) ? b : a;
    return a > b ? a : b;
}
inline double jmin(double a, double b) {
    if (std::isnan(a) || std::isnan(b)) return NAN;
    if (a == b) return std::signbit(a) ? a : b;
    return a < b ? a : b;
}
/// THREE.MathUtils.clamp.
inline double clamp(double v, double lo, double hi) { return jmax(lo, jmin(hi, v)); }
/// Math.sign.
inline double sign(double x) { return std::isnan(x) ? NAN : x > 0 ? 1.0 : x < 0 ? -1.0 : x; }

struct Vec2 {
    double x = 0, y = 0;
    Vec2& set(double a, double b) { x = a; y = b; return *this; }
    Vec2& add(const Vec2& v) { x += v.x; y += v.y; return *this; }
    Vec2& sub(const Vec2& v) { x -= v.x; y -= v.y; return *this; }
    Vec2& multiply_scalar(double s) { x *= s; y *= s; return *this; }
    Vec2& divide_scalar(double s) { return multiply_scalar(1 / s); }
    Vec2& add_scaled(const Vec2& v, double s) { x += v.x * s; y += v.y * s; return *this; }
    Vec2& negate() { x = -x; y = -y; return *this; }
    double dot(const Vec2& v) const { return x * v.x + y * v.y; }
    double length() const { return std::sqrt(x * x + y * y); }
    Vec2& normalize() { const double l = length(); return divide_scalar(l != 0 && !std::isnan(l) ? l : 1); }
    double distance_to(const Vec2& v) const {
        const double dx = x - v.x, dy = y - v.y;
        return std::sqrt(dx * dx + dy * dy);
    }
};

struct Quat;
struct Mat4;

struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3& set(double a, double b, double c) { x = a; y = b; z = c; return *this; }
    Vec3& sub(const Vec3& v) { x -= v.x; y -= v.y; z -= v.z; return *this; }
    Vec3& multiply_scalar(double s) { x *= s; y *= s; z *= s; return *this; }
    Vec3& divide_scalar(double s) { return multiply_scalar(1 / s); }
    double length() const { return std::sqrt(x * x + y * y + z * z); }
    Vec3& normalize() { const double l = length(); return divide_scalar(l != 0 && !std::isnan(l) ? l : 1); }
    Vec3& lerp_vectors(const Vec3& a, const Vec3& b, double t) {
        x = a.x + (b.x - a.x) * t;
        y = a.y + (b.y - a.y) * t;
        z = a.z + (b.z - a.z) * t;
        return *this;
    }
    inline Vec3& apply_matrix4(const Mat4& m);
    inline Vec3& transform_direction(const Mat4& m);
    inline Vec3& apply_quaternion(const Quat& q);
};

struct Quat {
    double x = 0, y = 0, z = 0, w = 1;
    double dot(const Quat& q) const { return x * q.x + y * q.y + z * q.z + w * q.w; }
    double length() const { return std::sqrt(x * x + y * y + z * z + w * w); }
    Quat& normalize() {
        double l = length();
        if (l == 0) { x = 0; y = 0; z = 0; w = 1; } else {
            l = 1 / l;
            x = x * l; y = y * l; z = z * l; w = w * l;
        }
        return *this;
    }
    Quat& invert() { x *= -1; y *= -1; z *= -1; return *this; }
    Quat& set_from_axis_angle(const Vec3& a, double angle) {
        const double half = angle / 2, s = js::sin(half);
        x = a.x * s; y = a.y * s; z = a.z * s; w = js::cos(half);
        return *this;
    }
    Quat& slerp(const Quat& qb, double t) {
        double bx = qb.x, by = qb.y, bz = qb.z, bw = qb.w;
        double d = dot(qb);
        if (d < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; d = -d; }
        double s = 1 - t;
        if (d < 0.9995) {
            const double theta = js::acos(d), sn = js::sin(theta);
            s = js::sin(s * theta) / sn;
            t = js::sin(t * theta) / sn;
            x = x * s + bx * t; y = y * s + by * t; z = z * s + bz * t; w = w * s + bw * t;
        } else {
            x = x * s + bx * t; y = y * s + by * t; z = z * s + bz * t; w = w * s + bw * t;
            normalize();
        }
        return *this;
    }
    Quat& slerp_quaternions(const Quat& a, const Quat& b, double t) { *this = a; return slerp(b, t); }
    inline Quat& set_from_rotation_matrix(const Mat4& m);
};

struct Mat4 {
    std::array<double, 16> e{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    Mat4& identity() { e = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; return *this; }
    Mat4& compose(const Vec3& p, const Quat& q, const Vec3& s) {
        const double x = q.x, y = q.y, z = q.z, w = q.w;
        const double x2 = x + x, y2 = y + y, z2 = z + z;
        const double xx = x * x2, xy = x * y2, xz = x * z2, yy = y * y2, yz = y * z2, zz = z * z2;
        const double wx = w * x2, wy = w * y2, wz = w * z2;
        e[0] = (1 - (yy + zz)) * s.x; e[1] = (xy + wz) * s.x; e[2] = (xz - wy) * s.x; e[3] = 0;
        e[4] = (xy - wz) * s.y; e[5] = (1 - (xx + zz)) * s.y; e[6] = (yz + wx) * s.y; e[7] = 0;
        e[8] = (xz + wy) * s.z; e[9] = (yz - wx) * s.z; e[10] = (1 - (xx + yy)) * s.z; e[11] = 0;
        e[12] = p.x; e[13] = p.y; e[14] = p.z; e[15] = 1;
        return *this;
    }
    double determinant_affine() const {
        const double n11 = e[0], n12 = e[4], n13 = e[8], n21 = e[1], n22 = e[5], n23 = e[9], n31 = e[2], n32 = e[6], n33 = e[10];
        return n11 * (n22 * n33 - n23 * n32) - n12 * (n21 * n33 - n23 * n31) + n13 * (n21 * n32 - n22 * n31);
    }
    void decompose(Vec3& p, Quat& q, Vec3& s) const {
        p.set(e[12], e[13], e[14]);
        const double det = determinant_affine();
        if (det == 0) { s.set(1, 1, 1); q = Quat{}; return; }
        double sx = Vec3{e[0], e[1], e[2]}.length();
        const double sy = Vec3{e[4], e[5], e[6]}.length(), sz = Vec3{e[8], e[9], e[10]}.length();
        if (det < 0) sx = -sx;
        Mat4 m = *this;
        const double ix = 1 / sx, iy = 1 / sy, iz = 1 / sz;
        m.e[0] *= ix; m.e[1] *= ix; m.e[2] *= ix;
        m.e[4] *= iy; m.e[5] *= iy; m.e[6] *= iy;
        m.e[8] *= iz; m.e[9] *= iz; m.e[10] *= iz;
        q.set_from_rotation_matrix(m);
        s.set(sx, sy, sz);
    }
    Mat4& invert() {
        const double n11 = e[0], n21 = e[1], n31 = e[2], n41 = e[3], n12 = e[4], n22 = e[5], n32 = e[6], n42 = e[7],
                     n13 = e[8], n23 = e[9], n33 = e[10], n43 = e[11], n14 = e[12], n24 = e[13], n34 = e[14], n44 = e[15];
        const double t1 = n11 * n22 - n21 * n12, t2 = n11 * n32 - n31 * n12, t3 = n11 * n42 - n41 * n12,
                     t4 = n21 * n32 - n31 * n22, t5 = n21 * n42 - n41 * n22, t6 = n31 * n42 - n41 * n32,
                     t7 = n13 * n24 - n23 * n14, t8 = n13 * n34 - n33 * n14, t9 = n13 * n44 - n43 * n14,
                     t10 = n23 * n34 - n33 * n24, t11 = n23 * n44 - n43 * n24, t12 = n33 * n44 - n43 * n34;
        const double det = t1 * t12 - t2 * t11 + t3 * t10 + t4 * t9 - t5 * t8 + t6 * t7;
        if (det == 0) { e.fill(0); return *this; }
        const double d = 1 / det;
        e[0] = (n22 * t12 - n32 * t11 + n42 * t10) * d;
        e[1] = (n31 * t11 - n21 * t12 - n41 * t10) * d;
        e[2] = (n24 * t6 - n34 * t5 + n44 * t4) * d;
        e[3] = (n33 * t5 - n23 * t6 - n43 * t4) * d;
        e[4] = (n32 * t9 - n12 * t12 - n42 * t8) * d;
        e[5] = (n11 * t12 - n31 * t9 + n41 * t8) * d;
        e[6] = (n34 * t3 - n14 * t6 - n44 * t2) * d;
        e[7] = (n13 * t6 - n33 * t3 + n43 * t2) * d;
        e[8] = (n12 * t11 - n22 * t9 + n42 * t7) * d;
        e[9] = (n21 * t9 - n11 * t11 - n41 * t7) * d;
        e[10] = (n14 * t5 - n24 * t3 + n44 * t1) * d;
        e[11] = (n23 * t3 - n13 * t5 - n43 * t1) * d;
        e[12] = (n22 * t8 - n12 * t10 - n32 * t7) * d;
        e[13] = (n11 * t10 - n21 * t8 + n31 * t7) * d;
        e[14] = (n24 * t2 - n14 * t4 - n34 * t1) * d;
        e[15] = (n13 * t4 - n23 * t2 + n33 * t1) * d;
        return *this;
    }
    Mat4 inverse() const { Mat4 m = *this; return m.invert(); }
    /// this = a · b
    Mat4& multiply_matrices(const Mat4& A, const Mat4& B) {
        const auto& a = A.e;
        const auto& b = B.e;
        const double a11 = a[0], a12 = a[4], a13 = a[8], a14 = a[12], a21 = a[1], a22 = a[5], a23 = a[9], a24 = a[13],
                     a31 = a[2], a32 = a[6], a33 = a[10], a34 = a[14], a41 = a[3], a42 = a[7], a43 = a[11], a44 = a[15];
        const double b11 = b[0], b12 = b[4], b13 = b[8], b14 = b[12], b21 = b[1], b22 = b[5], b23 = b[9], b24 = b[13],
                     b31 = b[2], b32 = b[6], b33 = b[10], b34 = b[14], b41 = b[3], b42 = b[7], b43 = b[11], b44 = b[15];
        std::array<double, 16> t;
        t[0] = a11 * b11 + a12 * b21 + a13 * b31 + a14 * b41;
        t[4] = a11 * b12 + a12 * b22 + a13 * b32 + a14 * b42;
        t[8] = a11 * b13 + a12 * b23 + a13 * b33 + a14 * b43;
        t[12] = a11 * b14 + a12 * b24 + a13 * b34 + a14 * b44;
        t[1] = a21 * b11 + a22 * b21 + a23 * b31 + a24 * b41;
        t[5] = a21 * b12 + a22 * b22 + a23 * b32 + a24 * b42;
        t[9] = a21 * b13 + a22 * b23 + a23 * b33 + a24 * b43;
        t[13] = a21 * b14 + a22 * b24 + a23 * b34 + a24 * b44;
        t[2] = a31 * b11 + a32 * b21 + a33 * b31 + a34 * b41;
        t[6] = a31 * b12 + a32 * b22 + a33 * b32 + a34 * b42;
        t[10] = a31 * b13 + a32 * b23 + a33 * b33 + a34 * b43;
        t[14] = a31 * b14 + a32 * b24 + a33 * b34 + a34 * b44;
        t[3] = a41 * b11 + a42 * b21 + a43 * b31 + a44 * b41;
        t[7] = a41 * b12 + a42 * b22 + a43 * b32 + a44 * b42;
        t[11] = a41 * b13 + a42 * b23 + a43 * b33 + a44 * b43;
        t[15] = a41 * b14 + a42 * b24 + a43 * b34 + a44 * b44;
        e = t;
        return *this;
    }
};

inline Vec3& Vec3::apply_matrix4(const Mat4& m) {
    const double px = x, py = y, pz = z;
    const auto& e = m.e;
    const double w = 1 / (e[3] * px + e[7] * py + e[11] * pz + e[15]);
    x = (e[0] * px + e[4] * py + e[8] * pz + e[12]) * w;
    y = (e[1] * px + e[5] * py + e[9] * pz + e[13]) * w;
    z = (e[2] * px + e[6] * py + e[10] * pz + e[14]) * w;
    return *this;
}
inline Vec3& Vec3::transform_direction(const Mat4& m) {
    const double px = x, py = y, pz = z;
    const auto& e = m.e;
    x = e[0] * px + e[4] * py + e[8] * pz;
    y = e[1] * px + e[5] * py + e[9] * pz;
    z = e[2] * px + e[6] * py + e[10] * pz;
    return normalize();
}
inline Vec3& Vec3::apply_quaternion(const Quat& q) {
    const double vx = x, vy = y, vz = z, qx = q.x, qy = q.y, qz = q.z, qw = q.w;
    const double tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
    x = vx + qw * tx + qy * tz - qz * ty;
    y = vy + qw * ty + qz * tx - qx * tz;
    z = vz + qw * tz + qx * ty - qy * tx;
    return *this;
}
inline Quat& Quat::set_from_rotation_matrix(const Mat4& m) {
    const auto& te = m.e;
    const double m11 = te[0], m12 = te[4], m13 = te[8], m21 = te[1], m22 = te[5], m23 = te[9], m31 = te[2], m32 = te[6],
                 m33 = te[10], trace = m11 + m22 + m33;
    if (trace > 0) {
        const double s = 0.5 / std::sqrt(trace + 1.0);
        w = 0.25 / s; x = (m32 - m23) * s; y = (m13 - m31) * s; z = (m21 - m12) * s;
    } else if (m11 > m22 && m11 > m33) {
        const double s = 2.0 * std::sqrt(1.0 + m11 - m22 - m33);
        w = (m32 - m23) / s; x = 0.25 * s; y = (m12 + m21) / s; z = (m13 + m31) / s;
    } else if (m22 > m33) {
        const double s = 2.0 * std::sqrt(1.0 + m22 - m11 - m33);
        w = (m13 - m31) / s; x = (m12 + m21) / s; y = 0.25 * s; z = (m23 + m32) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + m33 - m11 - m22);
        w = (m21 - m12) / s; x = (m13 + m31) / s; y = (m23 + m32) / s; z = 0.25 * s;
    }
    return *this;
}

}  // namespace three
