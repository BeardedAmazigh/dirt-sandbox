// A machine part's triangles as the browser's rig loaders build them (src/*Model.ts): three.js
// BufferGeometry operations on unshared triangles, ported to give the same float32 values, and the fleet's
// repaint (src/paint.ts). Build without FMA contraction.
#pragma once

#include "render/model_pack.hpp"
#include "sim/three_math.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_pow.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace machines {

using three::Mat4;
using three::Quat;
using three::Vec3;

/// Linear RGB, as THREE.Color keeps it.
struct Rgb {
    double r = 1, g = 1, b = 1;
    bool operator==(const Rgb&) const = default;
};

/// A non-indexed BufferGeometry: position, and colour and normal when present (3 floats a vertex each).
struct Geo {
    std::vector<float> position, colour, normal;
    uint32_t vertices() const { return uint32_t(position.size() / 3); }

    /// applyMatrix4: positions through the matrix; normals, if any, through its normal matrix.
    Geo& apply_matrix4(const Mat4& m) {
        for (size_t i = 0; i + 3 <= position.size(); i += 3) {
            Vec3 v{position[i], position[i + 1], position[i + 2]};
            v.apply_matrix4(m);
            position[i] = float(v.x);
            position[i + 1] = float(v.y);
            position[i + 2] = float(v.z);
        }
        if (!normal.empty()) {
            three::Mat3 nm;
            nm.get_normal_matrix(m);
            for (size_t i = 0; i + 3 <= normal.size(); i += 3) {
                Vec3 v{normal[i], normal[i + 1], normal[i + 2]};
                three::apply_normal_matrix(v, nm);
                normal[i] = float(v.x);
                normal[i + 1] = float(v.y);
                normal[i + 2] = float(v.z);
            }
        }
        return *this;
    }
    Geo& translate(double x, double y, double z) { return apply_matrix4(Mat4{}.make_translation(x, y, z)); }
    Geo& scale(double x, double y, double z) { return apply_matrix4(Mat4{}.make_scale(x, y, z)); }
    Geo& apply_quaternion(const Quat& q) { return apply_matrix4(Mat4{}.make_rotation_from_quaternion(q)); }
    Geo& rotate_x(double a) { return apply_matrix4(Mat4{}.make_rotation_x(a)); }
    Geo& rotate_y(double a) { return apply_matrix4(Mat4{}.make_rotation_y(a)); }
    Geo& rotate_z(double a) { return apply_matrix4(Mat4{}.make_rotation_z(a)); }
    /// computeVertexNormals, for unshared triangles.
    Geo& compute_vertex_normals() {
        render::face_normals(position, normal);
        return *this;
    }
};

/// THREE.Color('#rrggbb'): sRGB to linear with ColorManagement's SRGBToLinear, in V8's arithmetic.
inline double srgb_to_linear(double c) { return c < 0.04045 ? c * 0.0773993808 : js::pow(c * 0.9478672986 + 0.0521327014, 2.4); }
inline Rgb hex_colour(uint32_t hex) {
    return {srgb_to_linear(double((hex >> 16) & 255) / 255), srgb_to_linear(double((hex >> 8) & 255) / 255),
            srgb_to_linear(double(hex & 255) / 255)};
}

/// BoxGeometry(width, height, depth) with one segment a side, unshared (toNonIndexed): positions and its own
/// normals, faces in three.js's order (+x, -x, +y, -y, +z, -z).
inline Geo box_geometry(double width, double height, double depth) {
    Geo g;
    struct Plane {
        int u, v, w;
        double udir, vdir, pw, ph, pd;
    };
    const Plane planes[6] = {{2, 1, 0, -1, -1, depth, height, width},  {2, 1, 0, 1, -1, depth, height, -width},
                             {0, 2, 1, 1, 1, width, depth, height},    {0, 2, 1, 1, -1, width, depth, -height},
                             {0, 1, 2, 1, -1, width, height, depth},   {0, 1, 2, -1, -1, width, height, -depth}};
    for (const auto& pl : planes) {
        double vp[4][3], vn[4][3];
        int k = 0;
        for (int iy = 0; iy < 2; ++iy) {
            const double y = iy * (pl.ph / 1) - pl.ph / 2;
            for (int ix = 0; ix < 2; ++ix) {
                const double x = ix * (pl.pw / 1) - pl.pw / 2;
                double vec[3] = {0, 0, 0};
                vec[pl.u] = x * pl.udir;
                vec[pl.v] = y * pl.vdir;
                vec[pl.w] = pl.pd / 2;
                double nrm[3] = {0, 0, 0};
                nrm[pl.w] = pl.pd > 0 ? 1 : -1;
                for (int c = 0; c < 3; ++c) {
                    vp[k][c] = vec[c];
                    vn[k][c] = nrm[c];
                }
                ++k;
            }
        }
        // a = 0, b = 2, c = 3, d = 1: faces (a, b, d), (b, c, d)
        for (int idx : {0, 2, 1, 2, 3, 1})
            for (int c = 0; c < 3; ++c) {
                g.position.push_back(float(vp[idx][c]));
                g.normal.push_back(float(vn[idx][c]));
            }
    }
    return g;
}

/// CylinderGeometry(radiusTop, radiusBottom, height, radialSegments, heightSegments) with both caps, unshared
/// (toNonIndexed): positions and its own normals, in three.js's order (side, top cap, bottom cap).
inline Geo cylinder_geometry(double radius_top, double radius_bottom, double height, int radial, int rows = 1) {
    std::vector<double> v, n;
    std::vector<uint32_t> idx;
    uint32_t index = 0;
    const double half = height / 2, theta_length = 3.141592653589793 * 2;
    std::vector<std::vector<uint32_t>> rows_ix;
    const double slope = (radius_bottom - radius_top) / height;
    for (int y = 0; y <= rows; ++y) {
        std::vector<uint32_t> row;
        const double t = double(y) / rows;
        const double radius = t * (radius_bottom - radius_top) + radius_top;
        for (int x = 0; x <= radial; ++x) {
            const double theta = double(x) / radial * theta_length + 0;
            const double s = js::sin(theta), c = js::cos(theta);
            v.insert(v.end(), {radius * s, -t * height + half, radius * c});
            Vec3 nm{s, slope, c};
            nm.normalize();
            n.insert(n.end(), {nm.x, nm.y, nm.z});
            row.push_back(index++);
        }
        rows_ix.push_back(row);
    }
    for (int x = 0; x < radial; ++x)
        for (int y = 0; y < rows; ++y) {
            const uint32_t a = rows_ix[y][x], b = rows_ix[y + 1][x], c = rows_ix[y + 1][x + 1], d = rows_ix[y][x + 1];
            if (radius_top > 0 || y != 0) idx.insert(idx.end(), {a, b, d});
            if (radius_bottom > 0 || y != rows - 1) idx.insert(idx.end(), {b, c, d});
        }
    auto cap = [&](bool top) {
        const uint32_t centre_start = index;
        const double radius = top ? radius_top : radius_bottom, sign = top ? 1 : -1;
        for (int x = 1; x <= radial; ++x) {
            v.insert(v.end(), {0, half * sign, 0});
            n.insert(n.end(), {0, sign, 0});
            ++index;
        }
        const uint32_t centre_end = index;
        for (int x = 0; x <= radial; ++x) {
            const double theta = double(x) / radial * theta_length + 0;
            const double c = js::cos(theta), s = js::sin(theta);
            v.insert(v.end(), {radius * s, half * sign, radius * c});
            n.insert(n.end(), {0, sign, 0});
            ++index;
        }
        for (int x = 0; x < radial; ++x) {
            const uint32_t c = centre_start + uint32_t(x), i = centre_end + uint32_t(x);
            if (top) idx.insert(idx.end(), {i, i + 1, c});
            else idx.insert(idx.end(), {i + 1, i, c});
        }
    };
    if (radius_top > 0) cap(true);
    if (radius_bottom > 0) cap(false);
    Geo g;
    for (uint32_t i : idx)
        for (int k = 0; k < 3; ++k) {
            g.position.push_back(float(v[i * 3 + k]));
            g.normal.push_back(float(n[i * 3 + k]));
        }
    return g;
}

/// TorusGeometry(radius, tube, radialSegments, tubularSegments) positions, unshared (toNonIndexed); no normals.
inline Geo torus_positions(double radius, double tube, int radial, int tubular) {
    const double arc = 3.141592653589793 * 2, theta_length = 3.141592653589793 * 2;
    std::vector<double> v;
    for (int j = 0; j <= radial; ++j) {
        const double vv = 0 + (double(j) / radial) * theta_length;
        for (int i = 0; i <= tubular; ++i) {
            const double u = double(i) / tubular * arc;
            v.push_back((radius + tube * js::cos(vv)) * js::cos(u));
            v.push_back((radius + tube * js::cos(vv)) * js::sin(u));
            v.push_back(tube * js::sin(vv));
        }
    }
    Geo g;
    auto put = [&](int k) {
        for (int c = 0; c < 3; ++c) g.position.push_back(float(v[size_t(k) * 3 + size_t(c)]));
    };
    for (int j = 1; j <= radial; ++j)
        for (int i = 1; i <= tubular; ++i) {
            const int a = (tubular + 1) * j + i - 1, b = (tubular + 1) * (j - 1) + i - 1, c = (tubular + 1) * (j - 1) + i, d = (tubular + 1) * j + i;
            for (int k : {a, b, d, b, c, d}) put(k);
        }
    return g;
}

/// BufferGeometryUtils.toCreasedNormals (three r187) on an unshared geometry: each corner's normal is the mean
/// of the face normals around its (quantised) position within `crease` of its own face's.
inline Geo& creased_normals(Geo& g, double crease) {
    const std::vector<float>& p = g.position;
    const size_t vc = p.size() / 3, fc = vc / 3;
    const double crease_dot = js::cos(crease), mult = (1 + 1e-10) * 1e2;
    std::vector<double> fnrm(fc * 3);
    for (size_t f = 0; f < fc; ++f) {
        const size_t f9 = 9 * f;
        const double ax = p[f9], ay = p[f9 + 1], az = p[f9 + 2], bx = p[f9 + 3], by = p[f9 + 4], bz = p[f9 + 5], cx = p[f9 + 6], cy = p[f9 + 7],
                     cz = p[f9 + 8];
        const double v1x = cx - bx, v1y = cy - by, v1z = cz - bz, v2x = ax - bx, v2y = ay - by, v2z = az - bz;
        const double nx = v1y * v2z - v1z * v2y, ny = v1z * v2x - v1x * v2z, nz = v1x * v2y - v1y * v2x;
        const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
        const double inv = 1 / (l != 0 && !std::isnan(l) ? l : 1);
        fnrm[3 * f] = nx * inv;
        fnrm[3 * f + 1] = ny * inv;
        fnrm[3 * f + 2] = nz * inv;
    }
    std::vector<int32_t> ids(vc);
    std::vector<double> quant(vc * 3);
    size_t table_size = 1;
    while (table_size < vc * 2) table_size <<= 1;
    const uint32_t mask = uint32_t(table_size - 1);
    std::vector<int32_t> table(table_size, 0);
    int32_t unique = 0;
    auto imul = [](int32_t a, int32_t b) { return int32_t(uint32_t(a) * uint32_t(b)); };
    for (size_t i = 0; i < vc; ++i) {
        const double qx = std::trunc(p[3 * i] * mult), qy = std::trunc(p[3 * i + 1] * mult), qz = std::trunc(p[3 * i + 2] * mult);
        uint32_t slot = uint32_t(imul(js::to_int32(qx), 73856093) ^ imul(js::to_int32(qy), 19349663) ^ imul(js::to_int32(qz), 83492791)) & mask;
        while (true) {
            const int32_t id = table[slot];
            if (id == 0) {
                quant[3 * size_t(unique)] = qx;
                quant[3 * size_t(unique) + 1] = qy;
                quant[3 * size_t(unique) + 2] = qz;
                table[slot] = unique + 1;
                ids[i] = unique++;
                break;
            }
            const size_t q3 = 3 * size_t(id - 1);
            if (quant[q3] == qx && quant[q3 + 1] == qy && quant[q3 + 2] == qz) {
                ids[i] = id - 1;
                break;
            }
            slot = (slot + 1) & mask;
        }
    }
    std::vector<int32_t> offsets(size_t(unique) + 1, 0);
    for (size_t i = 0; i < vc; ++i) offsets[size_t(ids[i]) + 1]++;
    for (int32_t i = 0; i < unique; ++i) offsets[size_t(i) + 1] += offsets[size_t(i)];
    std::vector<int32_t> faces(vc);
    std::vector<int32_t> cursor(offsets.begin(), offsets.begin() + unique);
    for (size_t f = 0; f < fc; ++f)
        for (int n = 0; n < 3; ++n) faces[size_t(cursor[size_t(ids[3 * f + size_t(n)])]++)] = int32_t(f);
    g.normal.assign(vc * 3, 0.f);
    for (size_t f = 0; f < fc; ++f) {
        const double nx = fnrm[3 * f], ny = fnrm[3 * f + 1], nz = fnrm[3 * f + 2];
        for (int n = 0; n < 3; ++n) {
            const size_t i = 3 * f + size_t(n);
            const int32_t id = ids[i];
            double sx = 0, sy = 0, sz = 0;
            for (int32_t k = offsets[size_t(id)], end = offsets[size_t(id) + 1]; k < end; ++k) {
                const size_t o3 = 3 * size_t(faces[size_t(k)]);
                const double ox = fnrm[o3], oy = fnrm[o3 + 1], oz = fnrm[o3 + 2];
                if (nx * ox + ny * oy + nz * oz > crease_dot) {
                    sx += ox;
                    sy += oy;
                    sz += oz;
                }
            }
            const double l = std::sqrt(sx * sx + sy * sy + sz * sz);
            const double inv = 1 / (l != 0 && !std::isnan(l) ? l : 1);
            g.normal[3 * i] = float(sx * inv);
            g.normal[3 * i + 1] = float(sy * inv);
            g.normal[3 * i + 2] = float(sz * inv);
        }
    }
    return g;
}

/// computeBoundingBox: the least and greatest float position on each axis.
struct Box3 {
    Vec3 min{INFINITY, INFINITY, INFINITY}, max{-INFINITY, -INFINITY, -INFINITY};
};
inline Box3 bounding_box(const Geo& g) {
    Box3 b;
    for (size_t i = 0; i + 3 <= g.position.size(); i += 3) {
        b.min.x = std::min(b.min.x, double(g.position[i]));
        b.min.y = std::min(b.min.y, double(g.position[i + 1]));
        b.min.z = std::min(b.min.z, double(g.position[i + 2]));
        b.max.x = std::max(b.max.x, double(g.position[i]));
        b.max.y = std::max(b.max.y, double(g.position[i + 1]));
        b.max.z = std::max(b.max.z, double(g.position[i + 2]));
    }
    return b;
}

// ---------------------------------------------------------------- paint.ts
namespace paint {
constexpr double PAINT_H = 35, PAINT_S = 0.63, PAINT_V = 0.64;
constexpr double DIRT[3] = {0.37, 0.3, 0.22};
constexpr double GREY_MAX = 0.8, GREY_SAT = 0.45;

inline double to_s(double c) { return c <= 0.0031308 ? c * 12.92 : 1.055 * js::pow(c, 1 / 2.4) - 0.055; }
inline double to_l(double c) { return c <= 0.04045 ? c / 12.92 : js::pow((c + 0.055) / 1.055, 2.4); }
inline double clamp01(double x) { return three::jmin(1, three::jmax(0, x)); }

/// ToInt32.
inline int32_t to_int32(double d) {
    if (!std::isfinite(d)) return 0;
    const double t = std::trunc(d);
    const double m = std::fmod(t, 4294967296.0);
    return int32_t(uint32_t(int64_t(m < 0 ? m + 4294967296.0 : m)));
}
inline int32_t imul(int32_t a, int32_t b) { return int32_t(uint32_t(a) * uint32_t(b)); }

inline double hash(double x, double y, double z) {
    int32_t h = to_int32(x * 374761393 + y * 668265263 + z * 2147483647);
    h = imul(h ^ int32_t(uint32_t(h) >> 13), 1274126177);
    return double((h ^ int32_t(uint32_t(h) >> 16)) & 0xffff) / 0x7fff - 1;
}
inline double noise3(double x, double y, double z) {
    const double xi = std::floor(x), yi = std::floor(y), zi = std::floor(z);
    auto s = [](double t) { return t * t * (3 - 2 * t); };
    const double fx = s(x - xi), fy = s(y - yi), fz = s(z - zi);
    auto l = [](double a, double b, double t) { return a + (b - a) * t; };
    auto c = [&](double dx, double dy, double dz) { return hash(xi + dx, yi + dy, zi + dz); };
    return l(l(l(c(0, 0, 0), c(1, 0, 0), fx), l(c(0, 1, 0), c(1, 1, 0), fx), fy),
             l(l(c(0, 0, 1), c(1, 0, 1), fx), l(c(0, 1, 1), c(1, 1, 1), fx), fy), fz);
}
inline void hsv2rgb(double h, double s, double v, double o[3]) {
    auto f = [&](double n) {
        const double k = std::fmod(n + h / 60, 6);
        return v - v * s * three::jmax(0, three::jmin(three::jmin(k, 4 - k), 1));
    };
    o[0] = f(5);
    o[1] = f(3);
    o[2] = f(1);
}
}  // namespace paint

struct RepaintOptions {
    double hue0 = 0, hue1 = 0;  // paintHue
    double paint_sat = 0.35;
    double paint_v = 0.64;
    double grey_scale = 1;
    double ground_y = 0;
    double dirt_height = 1.0;
    Rgb tint{1, 1, 1};
    double target_h = paint::PAINT_H, target_s = paint::PAINT_S, target_v = paint::PAINT_V;
    double grey_tint[3] = {1, 1, 1};
};

/// repaint (paint.ts): the vertex colours (linear) replaced per face by the fleet's finish.
inline void repaint(Geo& g, const RepaintOptions& o) {
    using namespace paint;
    using three::jmax;
    using three::jmin;
    const size_t n = g.vertices();
    if (g.colour.size() != n * 3) g.colour.assign(n * 3, 1.f);  // no colour: white
    const double h0 = o.hue0, h1 = o.hue1, s_min = o.paint_sat, grey_k = o.grey_scale, dirt_h = o.dirt_height;
    double rgb[3];
    for (size_t i = 0; i + 2 < n; i += 3) {
        double r = 0, gg = 0, b = 0, x = 0, y = 0, z = 0;
        for (size_t k = 0; k < 3; ++k) {
            const size_t v = (i + k) * 3;
            r += g.colour[v] * o.tint.r;
            gg += g.colour[v + 1] * o.tint.g;
            b += g.colour[v + 2] * o.tint.b;
            x += g.position[v];
            y += g.position[v + 1];
            z += g.position[v + 2];
        }
        r = to_s(r / 3);
        gg = to_s(gg / 3);
        b = to_s(b / 3);
        x /= 3;
        y /= 3;
        z /= 3;
        const double mx = jmax(jmax(r, gg), b), mn = jmin(jmin(r, gg), b), s = mx > 0 ? (mx - mn) / mx : 0;
        double h = 0;
        if (mx - mn > 1e-6) {
            if (mx == r) h = std::fmod((gg - b) / (mx - mn), 6);
            else if (mx == gg) h = (b - r) / (mx - mn) + 2;
            else h = (r - gg) / (mx - mn) + 4;
            h = std::fmod(h * 60 + 360, 360);
        }
        const double grime = 1 + 0.09 * noise3(x * 1.3, y * 1.3, z * 1.3) + 0.04 * noise3(x * 5 + 17, y * 5, z * 5);
        if (s >= s_min && h >= h0 && h <= h1) {
            const double v = clamp01(o.target_v * js::pow(mx / o.paint_v, 0.8) * grime);
            const double ps = clamp01(o.target_s + 0.06 * noise3(x * 2 + 5, y * 2, z * 2) - 0.1 * jmax(0, v - o.target_v));
            hsv2rgb(o.target_h + 3 * noise3(x * 0.8, y * 0.8 + 9, z * 0.8), ps, v, rgb);
        } else {
            const double k = grey_k * grime;
            rgb[0] = r * k;
            rgb[1] = gg * k;
            rgb[2] = b * k;
            const double l = (rgb[0] + rgb[1] + rgb[2]) / 3;
            rgb[0] += (l * 1.08 - rgb[0]) * 0.15;
            rgb[1] += (l * 1.0 - rgb[1]) * 0.15;
            rgb[2] += (l * 0.86 - rgb[2]) * 0.15;
            for (int c = 0; c < 3; ++c) rgb[c] *= o.grey_tint[c];
            const double gm = jmax(jmax(rgb[0], rgb[1]), rgb[2]), gn = jmin(jmin(rgb[0], rgb[1]), rgb[2]);
            if (gm > 0) {
                const double gs = (gm - gn) / gm, sk = gs > GREY_SAT ? GREY_SAT / gs : 1, vk = gm > GREY_MAX ? GREY_MAX / gm : 1;
                for (int c = 0; c < 3; ++c) rgb[c] = (gm - (gm - rgb[c]) * sk) * vk;
            }
        }
        const double low = clamp01((o.ground_y + dirt_h - y) / dirt_h);
        const double dirt = clamp01(low * low * (0.55 + 0.35 * noise3(x * 2.2 + 3, y * 2.2, z * 2.2)));
        for (int c = 0; c < 3; ++c) rgb[c] = clamp01(rgb[c] + (DIRT[c] * (0.8 + 0.2 * grime) - rgb[c]) * dirt);
        const float lr = float(to_l(rgb[0])), lg = float(to_l(rgb[1])), lb = float(to_l(rgb[2]));
        for (size_t k = 0; k < 3; ++k) {
            const size_t v = (i + k) * 3;
            g.colour[v] = lr;
            g.colour[v + 1] = lg;
            g.colour[v + 2] = lb;
        }
    }
}

}  // namespace machines
