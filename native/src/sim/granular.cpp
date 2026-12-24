// See granular.hpp. Each function follows its namesake in src/granular.ts, statement for statement;
// float() marks every store the browser makes into a Float32Array.
#include "sim/granular.hpp"

#include "terrain/terrain.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

namespace sim {

using three::clamp;
using three::jmax;
using three::jmin;
using namespace grain;

namespace {
constexpr double INF = std::numeric_limits<double>::infinity();
inline double sq(double v) { return v * v; }  // V8's x ** 2 is x * x

std::vector<Vec2> convex_hull(std::vector<Vec2> p) {
    std::stable_sort(p.begin(), p.end(), [](const Vec2& a, const Vec2& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    auto cross = [](const Vec2& o, const Vec2& a, const Vec2& b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); };
    std::vector<Vec2> lower, upper;
    for (const auto& q : p) {
        while (lower.size() >= 2 && cross(lower[lower.size() - 2], lower[lower.size() - 1], q) <= 0) lower.pop_back();
        lower.push_back(q);
    }
    for (size_t i = p.size(); i-- > 0;) {
        const auto& q = p[i];
        while (upper.size() >= 2 && cross(upper[upper.size() - 2], upper[upper.size() - 1], q) <= 0) upper.pop_back();
        upper.push_back(q);
    }
    if (!upper.empty()) upper.pop_back();
    if (!lower.empty()) lower.pop_back();
    lower.insert(lower.end(), upper.begin(), upper.end());
    return lower;
}
}  // namespace

GrainParams grain::params() {
    return {MAX, R, CELL_S, GY, MU_S, MU_K, MU_GROUND, GPU_OMEGA, V_MAX, V_FRESH, DV_MAX, 0.998, PLATE, UNDER_FLOOR, ITERS};
}

// ---------------------------------------------------------------- BucketShape

BucketShape::BucketShape(const std::vector<double>& tris, bool open_, bool covered) : open(open_) {
    const size_t nv = tris.size() / 3;
    if (!nv) { half_w = 0; return; }  // a tool that holds no earth (the rock breaker's)
    double x0 = INF, x1 = -INF;
    for (size_t i = 0; i < nv; ++i) { x0 = jmin(x0, tris[i * 3]); x1 = jmax(x1, tris[i * 3]); }
    cx = (x0 + x1) / 2;
    half_w = (x1 - x0) / 2 - (open ? 0 : PLATE);
    std::vector<double> segs;
    for (const double f : {-0.3, -0.1, 0.1, 0.3}) {
        const double xs = cx + f * (x1 - x0);
        for (size_t t = 0; t + 2 < nv; t += 3) {
            double hits[4];
            int nh = 0;
            for (int e = 0; e < 3; ++e) {
                const double* A = &tris[(t + size_t(e)) * 3];
                const double* B = &tris[(t + size_t((e + 1) % 3)) * 3];
                const double da = A[0] - xs, db = B[0] - xs;
                if ((da < 0) != (db < 0)) {
                    const double u = da / (da - db);
                    if (nh < 4) { hits[nh] = A[1] + (B[1] - A[1]) * u; hits[nh + 1] = A[2] + (B[2] - A[2]) * u; }
                    nh += 2;
                }
            }
            if (nh == 4) segs.insert(segs.end(), hits, hits + 4);
        }
    }
    if (segs.size() < 40) return;
    double ya = INF, yb = -INF, za = INF, zb = -INF;
    for (size_t k = 0; k < segs.size(); k += 2) {
        ya = jmin(ya, segs[k]); yb = jmax(yb, segs[k]); za = jmin(za, segs[k + 1]); zb = jmax(zb, segs[k + 1]);
    }
    y0 = ya; y1 = yb; z0 = za; z1 = zb;
    const double pad = 0.6;
    gy0 = y0 - pad; gz0 = z0 - pad;
    gw = int(std::ceil((y1 - y0 + 2 * pad) / res)) + 1;
    gh = int(std::ceil((z1 - z0 + 2 * pad) / res)) + 1;
    const int W = gw, H = gh;
    std::vector<float> ny(size_t(W) * H, NAN), nz(size_t(W) * H, NAN);
    std::vector<Vec2> pts;
    for (size_t k = 0; k < segs.size(); k += 4) {
        const double ay = segs[k], az = segs[k + 1], by = segs[k + 2], bz = segs[k + 3];
        const double steps = jmax(1, std::ceil(js::hypot({by - ay, bz - az}) / (res * 0.5)));
        for (double q = 0; q <= steps; ++q) {
            const double y = ay + ((by - ay) * q) / steps, z = az + ((bz - az) * q) / steps;
            const int iy = int(js::round((y - gy0) / res)), iz = int(js::round((z - gz0) / res));
            const size_t c = size_t(iz) * W + size_t(iy);
            ny[c] = float(y); nz[c] = float(z);
            if (q == 0) pts.push_back({y, z});
        }
    }
    auto pass = [&](int iy, int iz, int dy, int dz) {
        const size_t c = size_t(iz) * W + size_t(iy), o = size_t(iz + dz) * W + size_t(iy + dy);
        if (std::isnan(ny[o])) return;
        const double y = gy0 + iy * res, z = gz0 + iz * res;
        const double dn = sq(ny[o] - y) + sq(nz[o] - z);
        if (std::isnan(ny[c]) || dn < sq(ny[c] - y) + sq(nz[c] - z)) { ny[c] = ny[o]; nz[c] = nz[o]; }
    };
    for (int rep = 0; rep < 2; ++rep) {
        for (int iz = 1; iz < H - 1; ++iz)
            for (int iy = 1; iy < W - 1; ++iy) { pass(iy, iz, -1, 0); pass(iy, iz, 0, -1); pass(iy, iz, -1, -1); pass(iy, iz, 1, -1); }
        for (int iz = H - 2; iz > 0; --iz)
            for (int iy = W - 2; iy > 0; --iy) { pass(iy, iz, 1, 0); pass(iy, iz, 0, 1); pass(iy, iz, 1, 1); pass(iy, iz, -1, 1); }
    }
    dist.assign(size_t(W) * H, 0.f);
    for (int iz = 0; iz < H; ++iz)
        for (int iy = 0; iy < W; ++iy) {
            const size_t c = size_t(iz) * W + size_t(iy);
            dist[c] = std::isnan(ny[c]) ? 1.f : float(js::hypot({ny[c] - (gy0 + iy * res), nz[c] - (gz0 + iz * res)}));
        }
    hull = convex_hull(pts);
    if (hull.size() < 2) return;
    int best = -1;
    double best_len = 0;
    for (size_t k = 0; k < hull.size(); ++k) {
        const double l = hull[k].distance_to(hull[(k + 1) % hull.size()]);
        if (l > best_len) { best_len = l; best = int(k); }
    }
    if (best < 0) return;
    mouth_edge = best;
    const Vec2 e0 = hull[size_t(best)], e1 = hull[(size_t(best) + 1) % hull.size()];
    Vec2 c;
    for (const auto& h : hull) c.add(h);
    c.divide_scalar(double(hull.size()));
    Vec2 d = e1;
    d.sub(e0).normalize();
    chord_n.set(-d.y, d.x);
    if (chord_n.dot(Vec2{e0}.sub(c)) < 0) chord_n.negate();
    chord_d = chord_n.dot(e0);
    hull_mask.assign(size_t(W) * H, 0);
    for (int iz = 0; iz < H; ++iz)
        for (int iy = 0; iy < W; ++iy)
            if (in_hull_exact(gy0 + iy * res, gz0 + iz * res)) hull_mask[size_t(iz) * W + size_t(iy)] = 1;
    build_cavity(e0, e1, covered);
    double cells = 0;
    for (const uint8_t v : cavity) cells += v;
    cavity_volume = cells * res * res * 2 * half_w;
    ok = true;
}

double BucketShape::dist_at(double y, double z) const {
    const double fy = (y - gy0) / res, fz = (z - gz0) / res;
    const double fiy = std::floor(fy), fiz = std::floor(fz);
    if (!(fiy >= 0 && fiz >= 0 && fiy < gw - 1 && fiz < gh - 1)) return 1;
    const int iy = int(fiy), iz = int(fiz);
    const int W = gw;
    const double ty = fy - iy, tz = fz - iz;
    const size_t c = size_t(iz) * W + size_t(iy);
    const auto& D = dist;
    return (D[c] * (1 - ty) + D[c + 1] * ty) * (1 - tz) + (D[c + W] * (1 - ty) + D[c + W + 1] * ty) * tz;
}

void BucketShape::build_cavity(const Vec2& e0, const Vec2& e1, bool covered) {
    const int W = gw, H = gh;
    const long WH = long(W) * H;
    std::vector<uint8_t> wall(size_t(WH), 0);
    for (long c = 0; c < WH; ++c)
        if (dist[size_t(c)] < res * 0.75) wall[size_t(c)] = 1;
    const double steps = std::ceil(e0.distance_to(e1) / (res * 0.3));
    for (double q = 0; q <= steps; ++q) {
        const double y = e0.x + ((e1.x - e0.x) * q) / steps, z = e0.y + ((e1.y - e0.y) * q) / steps;
        const long iy = long(js::round((y - gy0) / res)), iz = long(js::round((z - gz0) / res));
        for (const auto& [dy, dz] : {std::pair{0, 0}, {1, 0}, {0, 1}, {1, 1}}) {
            const long c = (iz + dz) * W + iy + dy;
            if (c >= 0 && c < WH && wall[size_t(c)] == 0) wall[size_t(c)] = 2;  // the mouth: a wall for the flood only
        }
    }
    for (long c = 0; c < WH; ++c)
        if (wall[size_t(c)] == 0 && !hull_mask[size_t(c)]) wall[size_t(c)] = 3;
    Vec2 mid = e0;
    mid.add(e1).multiply_scalar(0.5);
    long seed = -1;
    for (int k = 1; k < 80 && seed < 0; ++k) {
        Vec2 q = mid;
        q.add_scaled(chord_n, -k * res);
        const long iy = long(js::round((q.x - gy0) / res)), iz = long(js::round((q.y - gz0) / res));
        const long c = iz * W + iy;
        if (iy > 0 && iz > 0 && iy < W && iz < H && wall[size_t(c)] == 0 && dist[size_t(c)] > R) seed = c;
    }
    cavity.assign(size_t(WH), 0);
    if (seed < 0) return;
    std::vector<long> queue{seed};
    cavity[size_t(seed)] = 1;
    for (size_t qi = 0; qi < queue.size(); ++qi) {
        const long c = queue[qi], iy = c % W, iz = c / W;
        for (const auto& [dy, dz] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
            const long jy = iy + dy, jz = iz + dz;
            if (jy < 0 || jz < 0 || jy >= W || jz >= H) continue;
            const long j = jz * W + jy;
            if (cavity[size_t(j)] || wall[size_t(j)] == 1 || wall[size_t(j)] == 3) continue;
            cavity[size_t(j)] = 1;
            if (wall[size_t(j)] == 0) queue.push_back(j);
        }
    }
    if (covered) return;
    // Keep only what can see out of the mouth.
    for (long c = 0; c < WH; ++c) {
        if (!cavity[size_t(c)]) continue;
        double y = gy0 + double(c % W) * res, z = gz0 + double(c / W) * res;
        for (int k = 0; k < 200; ++k) {
            if (y * chord_n.x + z * chord_n.y - chord_d >= 0) break;
            y += chord_n.x * res; z += chord_n.y * res;
            const double iy = js::round((y - gy0) / res), iz = js::round((z - gz0) / res);
            if (iy < 0 || iz < 0 || iy >= W || iz >= H) break;
            if (wall[size_t(iz) * W + size_t(iy)] == 1) { cavity[size_t(c)] = 0; break; }
        }
    }
}

bool BucketShape::in_hull(double y, double z) const {
    const double iy = js::round((y - gy0) / res), iz = js::round((z - gz0) / res);
    if (!(iy >= 0 && iz >= 0 && iy < gw && iz < gh)) return false;
    return hull_mask[size_t(iz) * gw + size_t(iy)] == 1;
}
bool BucketShape::in_hull_exact(double y, double z) const {
    const auto& H = hull;
    for (size_t k = 0; k < H.size(); ++k) {
        const Vec2& a = H[k];
        const Vec2& b = H[(k + 1) % H.size()];
        if ((b.x - a.x) * (z - a.y) - (b.y - a.y) * (y - a.x) < -1e-9) return false;
    }
    return H.size() > 2;
}
bool BucketShape::inside(double y, double z) const {
    const double iy = js::round((y - gy0) / res), iz = js::round((z - gz0) / res);
    if (!(iy >= 0 && iz >= 0 && iy < gw && iz < gh)) return false;
    return cavity[size_t(iz) * gw + size_t(iy)] == 1;
}
bool BucketShape::free(double x, double y, double z) const {
    return inside(y, z) && std::fabs(x - cx) < half_w - R * 0.9 && dist_at(y, z) > R * 0.9;
}
bool BucketShape::in_solid(double x, double y, double z) const {
    return std::fabs(x - cx) < half_w + PLATE && in_hull(y, z);
}
bool BucketShape::clip(const Vec3& a, const Vec3& b, std::array<double, 2>& out) const {
    double t0 = -1e9, t1 = 1e9;
    const double w = half_w + PLATE;
    if (std::fabs(b.x) < 1e-9) {
        if (std::fabs(a.x - cx) > w) return false;
    } else {
        double ta = (cx - w - a.x) / b.x, tb = (cx + w - a.x) / b.x;
        if (ta > tb) std::swap(ta, tb);
        t0 = jmax(t0, ta); t1 = jmin(t1, tb);
    }
    const auto& H = hull;
    for (size_t k = 0; k < H.size(); ++k) {
        const Vec2& p = H[k];
        const Vec2& q = H[(k + 1) % H.size()];
        const double ex = q.x - p.x, ez = q.y - p.y;
        const double c0 = ex * (a.z - p.y) - ez * (a.y - p.x);
        const double c1 = ex * b.z - ez * b.y;
        if (std::fabs(c1) < 1e-12) {
            if (c0 < 0) return false;
            continue;
        }
        const double t = -c0 / c1;
        if (c1 > 0) t0 = jmax(t0, t); else t1 = jmin(t1, t);
    }
    if (t0 >= t1) return false;
    out[0] = t0; out[1] = t1;
    return true;
}
void BucketShape::push_clear(Vec3& p) const {
    const double Rc = R * 1.15;
    const double ax = std::fabs(p.x - cx);
    double sgn = three::sign(p.x - cx);
    if (sgn == 0 || std::isnan(sgn)) sgn = 1;
    const double side_out = half_w + PLATE - ax;
    Vec2 n;
    const double d = push_out(p.y, p.z, n);
    if (side_out < d) p.x = cx + sgn * (half_w + PLATE + Rc);
    else { p.y += n.x * (d + Rc); p.z += n.y * (d + Rc); }
}
double BucketShape::push_out(double y, double z, Vec2& out) const {
    const auto& H = hull;
    double best = INF;
    for (size_t k = 0; k < H.size(); ++k) {
        if (int(k) == mouth_edge) continue;
        const Vec2& p = H[k];
        const Vec2& q = H[(k + 1) % H.size()];
        const double ex = q.x - p.x, ez = q.y - p.y, l = js::hypot({ex, ez});
        if (l < 1e-6) continue;
        const double nx = ez / l, nz = -ex / l;
        const double d = -((y - p.x) * nx + (z - p.y) * nz);
        if (d < best) { best = d; out.set(nx, nz); }
    }
    return best;
}

// ---------------------------------------------------------------- Bucket

Bucket::Bucket(const Mat4& w, int id_, BucketShape s) : shape(std::move(s)), id(id_), world(w) {
    m0 = world;
    Vec3 scale;
    m0.decompose(pos0, q0, scale);
    m1 = m0; pos1 = pos0; q1 = q0;
    const BucketShape& S = shape;
    if (S.ok) {
        local_centre.set(S.cx, (S.y0 + S.y1) / 2, (S.z0 + S.z1) / 2);
        radius = js::hypot({S.half_w + PLATE, (S.y1 - S.y0) / 2, (S.z1 - S.z0) / 2}) + 0.5;
    }
}
void Bucket::steel_frame() {
    steel_ok = shape.ok;
    if (!steel_ok) return;
    steel_inv = world.inverse();
    const Vec3 o = steel_a.set(0, 0, 0).apply_matrix4(steel_inv);
    steel_b.set(0, 1, 0).apply_matrix4(steel_inv).sub(o);
}

// ---------------------------------------------------------------- Bed

Bed::Bed(const Mat4& w, const BedSpec& s) : spec(s), world(w) {
    nx = int(jmax(2, js::round((2 * s.half_w) / BED_CELL)));
    nz = int(jmax(2, js::round((s.z_front - s.z_tail) / BED_CELL)));
    cx = (2 * s.half_w) / nx; cz = (s.z_front - s.z_tail) / nz;
    h.assign(size_t(nx) * nz, 0.f);
    dh.assign(size_t(nx) * nz, 0.f);
    pour.assign(size_t(nx) + 2 * size_t(nz), 0.f);
    local_centre.set(0, (s.bottom_y + s.wall_top) / 2, (s.z_tail + s.z_front) / 2);
    radius = js::hypot({s.half_w + s.wall, (s.wall_top - s.bottom_y) / 2 + 2, (s.z_front - s.z_tail) / 2}) + 0.3;
    m0 = world;
    Vec3 scale;
    m0.decompose(pos0, q0, scale);
    m1 = m0; pos1 = pos0; q1 = q0;
}
double Bed::floor_at(double z) const {
    const auto& s = spec;
    if (z >= s.z_ramp) return s.floor_y;
    return s.floor_y + ((s.lip_y - s.floor_y) * (s.z_ramp - jmax(z, s.z_tail))) / (s.z_ramp - s.z_tail);
}
double Bed::depth_at(double x, double z) const {
    const auto& s = spec;
    const double fx = clamp((x + s.half_w) / cx - 0.5, 0, nx - 1);
    const double fz = clamp((z - s.z_tail) / cz - 0.5, 0, nz - 1);
    const int x0 = int(jmin(nx - 2, std::floor(fx))), z0 = int(jmin(nz - 2, std::floor(fz)));
    const double tx = fx - x0, tz = fz - z0;
    const auto& H = h;
    const size_t n = size_t(nx);
    return (H[size_t(z0) * n + size_t(x0)] * (1 - tx) + H[size_t(z0) * n + size_t(x0) + 1] * tx) * (1 - tz) +
           (H[size_t(z0 + 1) * n + size_t(x0)] * (1 - tx) + H[size_t(z0 + 1) * n + size_t(x0) + 1] * tx) * tz;
}
double Bed::volume() const {
    double v = 0;
    for (const float d : h) v += d;
    v *= cx * cz;
    for (const float p : pour) v += p;
    return v;
}
bool Bed::mass_centre(Vec3& out) const {
    const auto& s = spec;
    double m = 0, x = 0, y = 0, z = 0;
    for (int iz = 0; iz < nz; ++iz)
        for (int ix = 0; ix < nx; ++ix) {
            const double d = h[size_t(iz) * size_t(nx) + size_t(ix)];
            if (d <= 0) continue;
            const double c = s.z_tail + (iz + 0.5) * cz;
            m += d;
            x += d * (-s.half_w + (ix + 0.5) * cx);
            y += d * (floor_at(c) + d / 2);
            z += d * c;
        }
    if (m < 1e-6) return false;
    out.set(x / m, y / m, z / m);
    return true;
}
void Bed::deposit(double x, double z, double vol) {
    const auto& s = spec;
    const int ix = int(clamp(std::floor((x + s.half_w) / cx), 0, nx - 1));
    const int iz = int(clamp(std::floor((z - s.z_tail) / cz), 0, nz - 1));
    float& c = h[size_t(iz) * size_t(nx) + size_t(ix)];
    c = float(c + vol / (cx * cz));
}
void Bed::fill(double vol) {
    const double d = vol / (cx * cz * double(h.size()));
    for (float& v : h) v = float(v + d);
}
void Bed::relax(int passes) {
    const auto& s = spec;
    auto& H = h;
    auto& D = dh;
    const double area = cx * cz;
    Quat qi = q1;
    Vec3 up;
    up.set(0, 1, 0).apply_quaternion(qi.invert());
    const double c = jmax(0.25, up.y);
    auto e = [&](double x, double y, double z) { return up.x * x + up.y * y + up.z * z; };
    auto across = [&](double dx, double dy, double dz) {
        const double a = up.x * dx + up.y * dy + up.z * dz;
        return std::sqrt(jmax(1e-6, dx * dx + dy * dy + dz * dz - a * a));
    };
    auto xs = [&](int ix) { return -s.half_w + (ix + 0.5) * cx; };
    auto zs = [&](int iz) { return s.z_tail + (iz + 0.5) * cz; };
    for (int pass = 0; pass < passes; ++pass) {
        std::fill(D.begin(), D.end(), 0.f);
        auto flow = [&](size_t a, double xa, double za, size_t b, double xb, double zb) {
            const double ya = floor_at(za) + H[a], yb = floor_at(zb) + H[b];
            double E = e(xa, ya, za) - e(xb, yb, zb);
            const int sgn = E > 0 ? 1 : -1;
            E = std::fabs(E) - REPOSE * across(xb - xa, yb - ya, zb - za);
            if (E <= 0) return;
            const size_t from = sgn > 0 ? a : b, to = sgn > 0 ? b : a;
            const double d = jmin(H[from] * 0.25, (SLIDE * E) / (2 * c));
            if (d <= 1e-6) return;
            D[from] = float(D[from] - d);
            D[to] = float(D[to] + d);
        };
        for (int iz = 0; iz < nz; ++iz)
            for (int ix = 0; ix < nx; ++ix) {
                const size_t a = size_t(iz) * size_t(nx) + size_t(ix);
                if (ix + 1 < nx) flow(a, xs(ix), zs(iz), a + 1, xs(ix + 1), zs(iz));
                if (iz + 1 < nz) flow(a, xs(ix), zs(iz), a + size_t(nx), xs(ix), zs(iz + 1));
            }
        auto out = [&](size_t a, double xa, double za, double xl, double yl, double zl, size_t k) {
            const double ya = floor_at(za) + H[a];
            const double E = e(xa, ya, za) - e(xl, yl, zl) - REPOSE * 0.5 * across(xl - xa, yl - ya, zl - za);
            if (E <= 0) return;
            const double room = POUR_CAP - pour[k];
            const double d = jmin(jmin(H[a] * 0.25 + D[a] * 0.25, (SLIDE * E) / c), room / area);
            if (d <= 1e-6) return;
            D[a] = float(D[a] - d);
            pour[k] = float(pour[k] + d * area);
        };
        for (int ix = 0; ix < nx; ++ix) out(size_t(ix), xs(ix), zs(0), xs(ix), s.lip_y, s.z_tail, size_t(ix));
        for (int iz = 0; iz < nz; ++iz) {
            const size_t row = size_t(iz) * size_t(nx);
            out(row, xs(0), zs(iz), -s.half_w - s.wall, s.wall_top, zs(iz), size_t(nx + iz));
            out(row + size_t(nx) - 1, xs(nx - 1), zs(iz), s.half_w + s.wall, s.wall_top, zs(iz), size_t(nx + nz + iz));
        }
        for (size_t k = 0; k < H.size(); ++k) {
            if (D[k] == 0) continue;
            H[k] = float(jmax(0, double(H[k]) + double(D[k])));
        }
    }
}
void Bed::outlet(int k, double r, Vec3& pos, Vec3& dir) const {
    const auto& s = spec;
    if (k < nx) {
        pos.set(-s.half_w + (k + r) * cx, s.lip_y + 0.1, s.z_tail - 0.12);
        dir.set(0, 0, -1);
    } else {
        const bool left = k < nx + nz;
        const int iz = (k - nx) % nz;
        pos.set((left ? -1 : 1) * (s.half_w + s.wall + 0.12), s.wall_top + 0.1, s.z_tail + (iz + r) * cz);
        dir.set(left ? -1 : 1, 0, 0);
    }
}

// ---------------------------------------------------------------- GranularSim

namespace {
bool same_pose(const std::array<double, 16>& e, const std::array<double, 16>& r) {
    for (int k = 0; k < 12; ++k)
        if (std::fabs(e[size_t(k)] - r[size_t(k)]) > REST_TOL_ROT) return false;
    for (int k = 12; k < 15; ++k)
        if (std::fabs(e[size_t(k)] - r[size_t(k)]) > REST_TOL) return false;
    return true;
}
}  // namespace

template <class T>
GranularSim<T>::GranularSim(T& terrain, std::unique_ptr<GrainBackend> backend) : t_(terrain), gpu_(std::move(backend)) {
    x_.assign(MAX * 3, 0.f); p_.assign(MAX * 3, 0.f); v_.assign(MAX * 3, 0.f);
    still_.assign(MAX, 0.f); scores_.assign(MAX, 0.f); age_.assign(MAX, 0.f);
    rot_.assign(MAX * 4, 0.f); size_.assign(MAX, 0.f);
    in_b_.assign(MAX, 0); shield_.assign(MAX, 0); tint_.assign(MAX, 0);
    head_.assign(HASH, -1); next_.assign(MAX, -1); cell_.assign(MAX * 3, 0);
    bgrid_.resize(size_t(BGN) * BGN);
    step_data_.assign(1u << 14, 0.f);
    limit = std::min(gpu_->max(), 6000u);
}

template <class T>
Bucket& GranularSim<T>::attach_bucket(const Mat4& world, const std::vector<double>& tris, bool open, bool covered) {
    buckets_.push_back(std::make_unique<Bucket>(world, int(buckets_.size()) + 1, BucketShape(tris, open, covered)));
    shapes_dirty_ = true;
    return *buckets_.back();
}
template <class T>
Bed& GranularSim<T>::attach_bed(const Mat4& world, const BedSpec& spec) {
    beds_.push_back(std::make_unique<Bed>(world, spec));
    return *beds_.back();
}

template <class T>
double GranularSim<T>::volume() const {
    double v = n_ * VOL + carry_;
    double b = 0;
    for (const auto& bed : beds_) b = b + bed->volume();
    return v + b;
}

template <class T>
bool GranularSim<T>::spill(double x, double y, double z, double vx, double vy, double vz) {
    if (double(n_) >= double(limit) - 400) return false;
    add(x, y, z, vx, vy, vz);
    return true;
}

template <class T>
uint32_t GranularSim<T>::add(double x, double y, double z, double vx, double vy, double vz) {
    const uint32_t i = n_++;
    ++tally_.added;
    const size_t I = size_t(i) * 3;
    x_[I] = float(x); x_[I + 1] = float(y); x_[I + 2] = float(z);
    p_[I] = float(x); p_[I + 1] = float(y); p_[I + 2] = float(z);
    v_[I] = float(vx); v_[I + 1] = float(vy); v_[I + 2] = float(vz);
    still_[i] = 0; age_[i] = 0; in_b_[i] = 0; shield_[i] = 0;
    const double ax = r_() * 2 - 1, ay = r_() * 2 - 1, az = r_() * 2 - 1;
    Vec3 axis{ax, ay, az};
    const double angle = r_() * 6.28;
    Quat qq;
    qq.set_from_axis_angle(axis.normalize(), angle);
    rot_[size_t(i) * 4] = float(qq.x); rot_[size_t(i) * 4 + 1] = float(qq.y);
    rot_[size_t(i) * 4 + 2] = float(qq.z); rot_[size_t(i) * 4 + 3] = float(qq.w);
    size_[i] = float(R * (1.2 + r_() * 0.5));
    tint_[i] = uint8_t(std::floor(r_() * 5));
    ops_.insert(ops_.end(), {double(OP_ADD), double(i), 0, 0, x, y, z, 0, vx, vy, vz, 0});
    return i;
}

template <class T>
typename GranularSim<T>::Cut GranularSim<T>::excavate(Bucket& bk, bool commit) {
    Cut res;
    const BucketShape& S = bk.shape;
    T& Tr = t_;
    if (!S.ok) return res;
    const Mat4& M = bk.world;
    const Mat4 inv = M.inverse();
    bk.inv = inv;
    double wx0 = INF, wx1 = -INF, wz0 = INF, wz1 = -INF, wy0 = INF;
    const double w = S.half_w + PLATE;
    for (const double cx : {S.cx - w, S.cx + w})
        for (const double y : {S.y0, S.y1})
            for (const double z : {S.z0, S.z1}) {
                Vec3 c{cx, y, z};
                c.apply_matrix4(M);
                wx0 = jmin(wx0, c.x); wx1 = jmax(wx1, c.x); wz0 = jmin(wz0, c.z); wz1 = jmax(wz1, c.z);
                wy0 = jmin(wy0, c.y);
            }
    if (!Tr.in_bounds(wx0, wz0, 2) || !Tr.in_bounds(wx1, wz1, 2)) return res;
    if (wy0 > Tr.height_at((wx0 + wx1) / 2, (wz0 + wz1) / 2) + 2) {
        if (commit) { bk.carved.clear(); bk.rest_ver = -1; }
        return res;
    }
    const double ver = Tr.ground_version(wx0, wz0, wx1, wz1);
    if (bk.rest_ver == ver && same_pose(M.e, bk.rest_pose)) return res;
    const double cell_a = T::CELL * T::CELL;
    const int ix0 = int(std::ceil(Tr.to_grid(wx0))), ix1 = int(std::floor(Tr.to_grid(wx1)));
    const int iz0 = int(std::ceil(Tr.to_grid(wz0))), iz1 = int(std::floor(Tr.to_grid(wz1)));
    Vec3 b;
    b.set(0, 1, 0).apply_matrix4(inv).sub(Vec3{0, 0, 0}.apply_matrix4(inv));
    Vec3 a, lp;
    if (commit) build_grid();
    std::unordered_map<int64_t, double> carved;
    const double half = T::CELL * 0.5;
    bool full = false, active = false;
    double nx = 0, ny = 0, nz = 0;
    for (int iz = iz0; iz <= iz1; ++iz) {
        for (int ix = ix0; ix <= ix1; ++ix) {
            const double wx = ix * T::CELL - T::HALF, wz = iz * T::CELL - T::HALF;
            a.set(wx, 0, wz).apply_matrix4(inv);
            if (!S.clip(a, b, span_)) continue;
            const size_t i = Tr.index(ix, iz);
            const double h = Tr.height(i);
            const double lo = span_[0], hi = span_[1];
            carved[int64_t(i) * 2] = lo; carved[int64_t(i) * 2 + 1] = hi;
            const double floor = jmax(lo, Tr.rock(i));
            if (h <= floor + 0.004) continue;
            double depth, s0, s1;
            if (h <= hi + 0.02) { depth = h - floor; s0 = floor; s1 = h; } else {
                const auto p0 = bk.carved.find(int64_t(i) * 2), p1 = bk.carved.find(int64_t(i) * 2 + 1);
                depth = hi - floor;
                if (p0 != bk.carved.end() && p1 != bk.carved.end())
                    depth -= jmax(0, jmin(hi, p1->second) - jmax(floor, p0->second));
                s0 = floor; s1 = hi;
            }
            if (depth <= 0.002) continue;
            active = true;
            if (!commit) {
                int in_cav = 0;
                for (int q = 0; q < 6; ++q) {
                    const double y = s0 + (s1 - s0) * ((q + 0.5) / 6);
                    lp.set(wx, y, wz).apply_matrix4(inv);
                    if (S.free(lp.x, lp.y, lp.z)) ++in_cav;
                }
                const double vol = depth * cell_a;
                const double loose_share = jmin(Tr.loose(i), depth) / depth;
                res.cut += (vol * in_cav) / 6;
                res.pushed += ((vol * (6 - in_cav)) / 6) * (1 - 0.9 * loose_share);
                continue;
            }
            const double need = std::ceil((carry_ + depth * cell_a) / VOL) + 1;
            if (n_ + need > limit && !full) {
                bake_oldest(need + 150);
                build_grid();
                full = n_ + need > limit;
            }
            if (full) {
                const double vol = Tr.take(ix, iz, depth);
                if (vol <= 0) continue;
                res.native += Tr.last_native;
                nx += wx * Tr.last_native; ny += (s0 + s1) * 0.5 * Tr.last_native; nz += wz * Tr.last_native;
                res.pushed += vol;
                shove_aside(bk, wx, wz, vol, M, inv, b);
                continue;
            }
            const double vol = Tr.take(ix, iz, depth);
            if (vol <= 0) continue;
            res.native += Tr.last_native;
            nx += wx * Tr.last_native; ny += (s0 + s1) * 0.5 * Tr.last_native; nz += wz * Tr.last_native;
            carry_ += vol;
            const double k = std::floor(carry_ / VOL + 1e-9);
            if (k <= 0) continue;
            carry_ -= k * VOL;
            for (double g = 0; g < k; ++g) {
                double px = wx + (r_() * 2 - 1) * half;
                double pz = wz + (r_() * 2 - 1) * half;
                double py = s0 + (s1 - s0) * ((g + 0.5) / k);
                lp.set(px, py, pz).apply_matrix4(inv);
                if (S.in_solid(lp.x, lp.y, lp.z) && !S.free(lp.x, lp.y, lp.z)) {
                    S.push_clear(lp);
                    lp.apply_matrix4(M);
                    px = lp.x; py = lp.y; pz = lp.z;
                    res.pushed += VOL;
                } else res.cut += VOL;
                for (int tries = 0; tries < 6 && occupied(px, py, pz); ++tries) {
                    py += R * 1.6;
                    px += (r_() - 0.5) * 0.05;
                    pz += (r_() - 0.5) * 0.05;
                }
                insert(add(px, py, pz, 0, 0, 0));
            }
        }
    }
    if (commit) {
        bk.carved = std::move(carved);
        excavated += res.native;
        if (active) bk.rest_ver = -1;
        else { bk.rest_ver = Tr.ground_version(wx0, wz0, wx1, wz1); bk.rest_pose = M.e; }
        if (res.native > 0 && on_native_cut)
            on_native_cut(nx / res.native, ny / res.native, nz / res.native, res.native,
                          jmin(S.half_w, jmax(0.15, (wx1 - wx0) * 0.25)));
    }
    return res;
}

template <class T>
void GranularSim<T>::shove_aside(Bucket& bk, double wx, double wz, double vol, const Mat4& M, const Mat4& inv, const Vec3& b) {
    const BucketShape& S = bk.shape;
    Vec3 c{S.cx, (S.y0 + S.y1) / 2, (S.z0 + S.z1) / 2};
    c.apply_matrix4(M);
    double dx = wx - c.x, dz = wz - c.z, l = js::hypot({dx, dz});
    if (l < 1e-3) {
        Vec3 back{0, 0, -1};
        back.transform_direction(M);
        dx = back.x; dz = back.z;
        l = js::hypot({dx, dz});
        if (l == 0 || std::isnan(l)) l = 1;
    }
    dx /= l; dz /= l;
    double x = wx, z = wz;
    const double lim = T::HALF - 1.5;
    for (int s = 0; s < 16; ++s) {
        x += dx * 0.25; z += dz * 0.25;
        Vec3 p{x, 0, z};
        if (!S.clip(p.apply_matrix4(inv), b, steel_span_)) break;
    }
    for (int r = 1; r <= 4; ++r)
        for (const double side : {-0.3, 0.0, 0.3}) {
            const double px = x + dx * 0.25 * r - dz * side, pz = z + dz * 0.25 * r + dx * side;
            t_.deposit_at(jmax(-lim, jmin(lim, px)), jmax(-lim, jmin(lim, pz)), vol / 12);
        }
}

template <class T>
void GranularSim<T>::bake_oldest(double k) {
    for (auto& bk : buckets_) bk->steel_frame();
    uint32_t m = 0;
    for (uint32_t i = 0; i < n_; ++i)
        if (!in_b_[i]) scores_[m++] = float(still_[i] + age_[i] * 0.01);
    if (!m) return;
    std::sort(scores_.begin(), scores_.begin() + m);
    const double cut = scores_[size_t(jmax(0, double(m) - std::ceil(k * 1.3)))];
    std::vector<uint32_t> pick;
    for (uint32_t i = 0; i < n_ && double(pick.size()) < k; ++i) {
        if (in_b_[i] || still_[i] + age_[i] * 0.01 < cut) continue;
        if (!under_steel(i)) pick.push_back(i);
    }
    for (size_t q = pick.size(); q-- > 0;) bake(pick[q]);
}

template <class T>
bool GranularSim<T>::bucket_touches(Bucket& bk, double x, double z, double r, double y0, double y1) {
    bk.steel_frame();
    if (!bk.steel_ok) return false;
    const double pts[] = {0, 0, r, 0, -r, 0, 0, r, 0, -r, r * 0.7, r * 0.7, -r * 0.7, -r * 0.7, r * 0.7, -r * 0.7, -r * 0.7, r * 0.7};
    for (int k = 0; k < 18; k += 2) {
        bk.steel_a.set(x + pts[k], 0, z + pts[k + 1]).apply_matrix4(bk.steel_inv);
        if (bk.shape.clip(bk.steel_a, bk.steel_b, steel_span_) && steel_span_[1] > y0 && steel_span_[0] < y1) return true;
    }
    return false;
}

template <class T>
bool GranularSim<T>::under_steel(uint32_t i) {
    const size_t I = size_t(i) * 3;
    const double gx = x_[I], gz = x_[I + 2];
    for (auto& bk : buckets_) {
        if (!bk->steel_ok) continue;
        if (!bk->shape.clip(bk->steel_a.set(gx, 0, gz).apply_matrix4(bk->steel_inv), bk->steel_b, steel_span_)) continue;
        const double h = t_.height_at(gx, gz);
        if (h + 0.15 > steel_span_[0] && h < steel_span_[1] + 0.02) return true;
    }
    return false;
}

template <class T>
uint32_t GranularSim<T>::hash(int ix, int iy, int iz) const {
    const int32_t a = js::to_int32(double(ix) * 73856093.0), b = js::to_int32(double(iy) * 19349663.0),
                  c = js::to_int32(double(iz) * 83492791.0);
    return uint32_t(a ^ b ^ c) & (HASH - 1);
}
template <class T>
void GranularSim<T>::insert(uint32_t i) {
    const size_t I = size_t(i) * 3;
    const int cx = int(std::floor(x_[I] / CELL_S)), cy = int(std::floor(x_[I + 1] / CELL_S)), cz = int(std::floor(x_[I + 2] / CELL_S));
    cell_[I] = cx; cell_[I + 1] = cy; cell_[I + 2] = cz;
    const uint32_t h = hash(cx, cy, cz);
    next_[i] = head_[h];
    head_[h] = int32_t(i);
}
template <class T>
void GranularSim<T>::build_grid() {
    std::fill(head_.begin(), head_.end(), -1);
    for (uint32_t i = 0; i < n_; ++i) insert(i);
}
template <class T>
bool GranularSim<T>::occupied(double x, double y, double z) const {
    const double d2 = sq(R * 1.7);
    const int cx = int(std::floor(x / CELL_S)), cy = int(std::floor(y / CELL_S)), cz = int(std::floor(z / CELL_S));
    for (int a = -1; a <= 1; ++a)
        for (int b = -1; b <= 1; ++b)
            for (int c = -1; c <= 1; ++c)
                for (int32_t j = head_[hash(cx + a, cy + b, cz + c)]; j >= 0; j = next_[size_t(j)]) {
                    const size_t J = size_t(j) * 3;
                    const double dx = x_[J] - x, dy = x_[J + 1] - y, dz = x_[J + 2] - z;
                    if (dx * dx + dy * dy + dz * dz < d2) return true;
                }
    return false;
}

template <class T>
void GranularSim<T>::prefill(Bucket& bk, double volume) {
    const BucketShape& S = bk.shape;
    if (!S.ok) return;
    const double sp = 2 * R * 1.02;
    struct Cand { double y, z, h; };
    std::vector<Cand> cand;
    for (int iz = 0; iz < S.gh; ++iz)
        for (int iy = 0; iy < S.gw; ++iy) {
            const double y = S.gy0 + iy * S.res, z = S.gz0 + iz * S.res;
            if (!S.inside(y, z) || S.dist_at(y, z) < R * 1.05) continue;
            Vec3 p{S.cx, y, z};
            cand.push_back({y, z, p.apply_matrix4(bk.world).y});
        }
    std::stable_sort(cand.begin(), cand.end(), [](const Cand& a, const Cand& b) { return a.h < b.h; });
    std::vector<Vec2> taken;
    double added = 0;
    for (const auto& c : cand) {
        if (std::any_of(taken.begin(), taken.end(), [&](const Vec2& t) { return std::fabs(t.x - c.y) < sp && std::fabs(t.y - c.z) < sp; }))
            continue;
        taken.push_back({c.y, c.z});
        for (double x = S.cx - S.half_w + R; x <= S.cx + S.half_w - R + 1e-6; x += sp) {
            if (n_ >= limit || added + VOL > volume + 1e-9) return;
            Vec3 p{x, c.y, c.z};
            p.apply_matrix4(bk.world);
            const uint32_t i = add(p.x, p.y, p.z, 0, 0, 0);
            in_b_[i] = uint8_t(bk.id);
            added += VOL;
        }
    }
}

template <class T>
void GranularSim<T>::step(double dt) {
    step_dt_ = dt;
    auto both = [&](auto&& f) {
        for (auto& b : buckets_) f(*b);
        for (auto& b : beds_) f(*b);
    };
    both([](auto& b) {
        b.m1 = b.world;
        Vec3 scale;
        b.m1.decompose(b.pos1, b.q1, scale);
    });
    bool held = false;
    clock_ += dt;
    auto snap = gpu_->take_snapshot();
    fresh_ = snap.has_value();
    if (snap) apply_snapshot(*snap);
    const double ticks = js::round(1 + owed_ / dt);
    if (gpu_->busy() || !gpu_step(jmin(dt + owed_, MAX_STEP_T * dt), ticks > 1 ? int(jmin(MAX_SUB, ticks)) : SUBSTEPS)) {
        held = true;
        owed_ += dt;
    } else owed_ = 0;
    if (n_ > 0) settle(dt);
    else for (auto& bk : buckets_) bk->load = 0;
    for (auto& bed : beds_) { bed->relax(2); pour_bed(*bed, dt); }
    if (!held) both([](auto& b) { b.m0 = b.m1; b.pos0 = b.pos1; b.q0 = b.q1; });
}

template <class T>
void GranularSim<T>::resync() {
    auto one = [](auto& b) {
        Vec3 scale;
        b.m0 = b.m1 = b.ms = b.world;
        b.m0.decompose(b.pos0, b.q0, scale);
        b.pos1 = b.pos0;
        b.q1 = b.q0;
    };
    for (auto& b : buckets_) one(*b);
    for (auto& b : beds_) one(*b);
}

template <class T>
void GranularSim<T>::pack_shapes() {
    std::vector<double> parts;
    shape_off_.clear();
    for (auto& bk : buckets_) {
        const BucketShape& S = bk->shape;
        if (!S.ok) { shape_off_.push_back({0, 0}); continue; }
        const double field_off = double(parts.size());
        for (const float d : S.dist) parts.push_back(d);
        for (size_t c = 0; c < S.dist.size(); ++c) parts.push_back((S.cavity[c] ? 1 : 0) + (S.hull_mask[c] ? 2 : 0));
        const double hull_off = double(parts.size());
        for (const auto& h : S.hull) { parts.push_back(h.x); parts.push_back(h.y); }
        shape_off_.push_back({field_off, hull_off});
    }
    std::vector<float> f(parts.size());
    for (size_t k = 0; k < parts.size(); ++k) f[k] = float(parts[k]);
    gpu_->set_shapes(f);
    shapes_dirty_ = false;
}

template <class T>
void GranularSim<T>::write_pose(std::vector<float>& D, size_t o, const Mat4& mk, const Mat4& mk_prev, const Mat4& inv, const Vec3& c, double r) {
    for (size_t k = 0; k < 16; ++k) {
        D[o + k] = float(mk.e[k]);
        D[o + 16 + k] = float(mk_prev.e[k]);
        D[o + 32 + k] = float(inv.e[k]);
    }
    D[o + 48] = float(c.x); D[o + 49] = float(c.y); D[o + 50] = float(c.z); D[o + 51] = float(r);
}

template <class T>
bool GranularSim<T>::gpu_step(double dt, int SUB) {
    if (shapes_dirty_) pack_shapes();
    std::vector<Bucket*> bks;
    for (auto& b : buckets_)
        if (b->is_ok()) bks.push_back(b.get());
    const uint32_t nB = uint32_t(bks.size()), nBed = uint32_t(beds_.size());
    const uint32_t bk_off = 0, bed_off = uint32_t(SUB) * nB * REC, bed_h_off = bed_off + uint32_t(SUB) * nBed * REC;
    size_t heap_len = 0;
    for (auto& bed : beds_) heap_len += bed->h.size();
    const uint32_t ops_off = bed_h_off + uint32_t(heap_len), n_ops = uint32_t(ops_.size() / OP);
    const size_t len = ops_off + ops_.size();
    if (step_data_.size() < len) step_data_.assign(len * 2, 0.f);
    auto& D = step_data_;
    auto mover = [&](size_t k, auto&& f) {
        if (k < nB) f(*bks[k]); else f(*beds_[k - nB]);
    };
    const size_t nm = nB + nBed;
    for (size_t k = 0; k < nm; ++k) mover(k, [](auto& m) { m.mk_prev = m.m0; });
    const Vec3 one{1, 1, 1};
    for (int s = 1; s <= SUB; ++s) {
        const double f = double(s) / SUB;
        for (size_t k = 0; k < nm; ++k) {
            mover(k, [&](auto& m) {
                Vec3 pk;
                Quat qk;
                pk.lerp_vectors(m.pos0, m.pos1, f);
                qk.slerp_quaternions(m.q0, m.q1, f);
                m.mk.compose(pk, qk, one);
                m.inv = m.mk.inverse();
                m.centre = m.local_centre;
                m.centre.apply_matrix4(m.mk);
                const bool is_bed = k >= nB;
                const size_t o = is_bed ? bed_off + ((size_t(s) - 1) * nBed + (k - nB)) * REC : bk_off + ((size_t(s) - 1) * nB + k) * REC;
                write_pose(D, o, m.mk, m.mk_prev, m.inv, m.centre, m.radius);
                if constexpr (std::is_same_v<std::decay_t<decltype(m)>, Bucket>) {
                    const BucketShape& S = m.shape;
                    const auto& off = shape_off_[size_t(m.id) - 1];
                    D[o + 52] = float(S.cx); D[o + 53] = float(S.half_w); D[o + 54] = float(S.gy0); D[o + 55] = float(S.gz0);
                    D[o + 56] = float(S.res); D[o + 57] = float(S.gw); D[o + 58] = float(S.gh); D[o + 59] = S.open ? 1.f : 0.f;
                    D[o + 60] = float(S.y0); D[o + 61] = float(S.y1); D[o + 62] = float(S.z0); D[o + 63] = float(S.z1);
                    D[o + 64] = float(off[0]); D[o + 65] = float(off[1]); D[o + 66] = float(S.hull.size()); D[o + 67] = float(S.mouth_edge);
                } else {
                    const BedSpec& sp = m.spec;
                    D[o + 52] = float(sp.half_w); D[o + 53] = float(sp.z_tail); D[o + 54] = float(sp.z_ramp); D[o + 55] = float(sp.z_front);
                    D[o + 56] = float(sp.floor_y); D[o + 57] = float(sp.lip_y); D[o + 58] = float(sp.bottom_y); D[o + 59] = float(sp.wall_top);
                    D[o + 60] = float(sp.front_top); D[o + 61] = float(sp.wall); D[o + 62] = float(m.cx); D[o + 63] = float(m.cz);
                    D[o + 64] = 0; D[o + 65] = float(m.nx); D[o + 66] = float(m.nz); D[o + 67] = 0;
                }
                m.mk_prev = m.mk;
            });
        }
    }
    size_t ho = 0;
    for (size_t k = 0; k < beds_.size(); ++k) {
        const auto& bed = *beds_[k];
        std::copy(bed.h.begin(), bed.h.end(), D.begin() + bed_h_off + ho);
        for (int s = 0; s < SUB; ++s) D[bed_off + (size_t(s) * nBed + k) * REC + 64] = float(ho);
        ho += bed.h.size();
    }
    for (size_t k = 0; k < ops_.size(); ++k) D[ops_off + k] = float(ops_[k]);
    StepInput in;
    in.n = n_; in.h = dt / SUB; in.substeps = uint32_t(SUB); in.n_b = nB; in.n_bed = nBed; in.n_ops = n_ops;
    in.data = std::span<const float>(D.data(), len);
    in.bk_off = bk_off; in.bed_off = bed_off; in.bed_h_off = bed_h_off; in.ops_off = ops_off;
    const int64_t seq = gpu_->step(in);
    if (seq < 0) return false;
    if (!ops_.empty()) {
        Sent s{seq, std::vector<float>(ops_.size())};
        for (size_t k = 0; k < ops_.size(); ++k) s.ops[k] = float(ops_[k]);
        sent_.push_back(std::move(s));
    }
    ops_.clear();
    Pose p{seq, {}, clock_};
    for (auto& b : buckets_)
        for (double e : b->m1.e) p.m.push_back(float(e));
    for (auto& b : beds_)
        for (double e : b->m1.e) p.m.push_back(float(e));
    poses_.push_back(std::move(p));
    if (poses_.size() > 24) poses_.erase(poses_.begin());
    return true;
}

template <class T>
void GranularSim<T>::snap_poses() {
    const Pose* rec = nullptr;
    for (const auto& p : poses_)
        if (p.seq == snap_seq_) { rec = &p; break; }
    lag_t_ = rec ? clock_ - rec->clock : 0;
    size_t k = 0;
    auto one = [&](auto& b) {
        if (rec && rec->m.size() >= (k + 1) * 16)
            for (size_t j = 0; j < 16; ++j) b.ms.e[j] = rec->m[k * 16 + j];
        else b.ms = b.m1;
        ++k;
    };
    for (auto& b : buckets_) {
        one(*b);
        b->catch_up.multiply_matrices(b->m1, b->ms.inverse());
    }
    for (auto& b : beds_) one(*b);
    while (!poses_.empty() && poses_.front().seq < snap_seq_) poses_.erase(poses_.begin());
}

template <class T>
void GranularSim<T>::apply_snapshot(const Snapshot& s) {
    auto& x = x_;
    auto& v = v_;
    for (uint32_t i = 0; i < s.n; ++i) {
        const size_t I = size_t(i) * 3, J = size_t(i) * 4;
        x[I] = s.x[J]; x[I + 1] = s.x[J + 1]; x[I + 2] = s.x[J + 2];
        v[I] = s.v[J]; v[I + 1] = s.v[J + 1]; v[I + 2] = s.v[J + 2];
    }
    while (!sent_.empty() && sent_.front().seq <= s.seq) sent_.erase(sent_.begin());
    snap_seq_ = s.seq;
    auto replay = [&](const auto& o) {
        for (size_t k = 0; k + OP <= o.size(); k += OP) {
            const double t = o[k];
            const size_t i = size_t(o[k + 1]) * 3, j = size_t(o[k + 2]) * 3;
            if (t == OP_ADD) {
                x[i] = float(o[k + 4]); x[i + 1] = float(o[k + 5]); x[i + 2] = float(o[k + 6]);
                v[i] = float(o[k + 8]); v[i + 1] = float(o[k + 9]); v[i + 2] = float(o[k + 10]);
            } else if (t == OP_MOVE) {
                for (size_t c = 0; c < 3; ++c) { x[i + c] = x[j + c]; v[i + c] = v[j + c]; }
            } else if (t == OP_SETV) {
                v[i] = float(o[k + 8]); v[i + 1] = float(o[k + 9]); v[i + 2] = float(o[k + 10]);
            } else if (t == OP_SPILL) {
                const double h = js::hypot({v[i], v[i + 2]});
                const double cap = o[k + 8];
                if (h > cap) { v[i] = float(v[i] * (cap / h)); v[i + 2] = float(v[i + 2] * (cap / h)); }
                if (v[i + 1] > 0) v[i + 1] = 0;
            }
        }
    };
    for (const auto& b : sent_) replay(b.ops);
    replay(ops_);
}

template <class T>
void GranularSim<T>::pour_bed(Bed& bed, double dt) {
    Vec3 pos, dir, prev;
    int budget = 24;
    for (size_t k = 0; k < bed.pour.size() && budget > 0; ++k) {
        while (bed.pour[k] >= VOL && budget > 0 && n_ < limit) {
            bed.outlet(int(k), r_(), pos, dir);
            pos.y += r_() * 0.08;
            prev = pos;
            prev.apply_matrix4(bed.m0);
            pos.apply_matrix4(bed.m1);
            dir.transform_direction(bed.m1);
            add(pos.x, pos.y, pos.z, (pos.x - prev.x) / dt + dir.x * 0.9, (pos.y - prev.y) / dt + dir.y * 0.9 - 0.3,
                (pos.z - prev.z) / dt + dir.z * 0.9);
            bed.pour[k] = float(bed.pour[k] - VOL);
            bed.poured += VOL;
            --budget;
        }
    }
}

template <class T>
void GranularSim<T>::bucket_grid() {
    for (const int c : bgrid_used_) bgrid_[size_t(c)].clear();
    bgrid_used_.clear();
    const double h = T::HALF;
    auto cell = [&](double v) { return int(jmax(0, jmin(BGN - 1, std::floor((v + h) / BG)))); };
    for (auto& bk : buckets_) {
        if (!bk->shape.ok) continue;
        const double r = bk->radius + 0.8;
        const double x0 = jmin(bk->centre.x, bk->centre_now.x) - r, x1 = jmax(bk->centre.x, bk->centre_now.x) + r;
        const double z0 = jmin(bk->centre.z, bk->centre_now.z) - r, z1 = jmax(bk->centre.z, bk->centre_now.z) + r;
        for (int cz = cell(z0); cz <= cell(z1); ++cz)
            for (int cx = cell(x0); cx <= cell(x1); ++cx) {
                const int c = cz * BGN + cx;
                auto& l = bgrid_[size_t(c)];
                if (l.empty()) bgrid_used_.push_back(c);
                l.push_back(bk.get());
            }
    }
}

template <class T>
void GranularSim<T>::settle(double dt) {
    T& Tr = t_;
    snap_poses();
    for (auto& bk : buckets_) {
        bk->inv = bk->ms.inverse();
        bk->steel_frame();
        bk->load = 0; bk->dragged = 0;
        bk->centre = bk->local_centre; bk->centre.apply_matrix4(bk->ms);
        bk->inv_now = bk->m1.inverse();
        bk->centre_now = bk->local_centre; bk->centre_now.apply_matrix4(bk->m1);
    }
    for (auto& bed : beds_) {
        bed->inv = bed->ms.inverse();
        bed->centre = bed->local_centre; bed->centre.apply_matrix4(bed->ms);
    }
    bucket_grid();
    const double gh = T::HALF;
    const double young = lag_t_ + 1.5 * dt;
    for (uint32_t i = n_; i-- > 0;) {
        const size_t I = size_t(i) * 3;
        age_[i] = float(age_[i] + dt);
        const bool now = age_[i] < young;
        bool near = false;
        const int was = in_b_[i];
        in_b_[i] = 0;
        const int gcx = int(jmax(0, jmin(BGN - 1, std::floor((x_[I] + gh) / BG))));
        const int gcz = int(jmax(0, jmin(BGN - 1, std::floor((x_[I + 2] + gh) / BG))));
        for (Bucket* bk : bgrid_[size_t(gcz * BGN + gcx)]) {
            const BucketShape& S = bk->shape;
            const Vec3& c = now ? bk->centre_now : bk->centre;
            const double d2 = sq(x_[I] - c.x) + sq(x_[I + 1] - c.y) + sq(x_[I + 2] - c.z);
            if (d2 < sq(bk->radius + 0.8) && sq(v_[I]) + sq(v_[I + 2]) > 0.09) bk->dragged += VOL;
            if (d2 > bk->radius * bk->radius) continue;
            Vec3 loc{x_[I], x_[I + 1], x_[I + 2]};
            loc.apply_matrix4(now ? bk->inv_now : bk->inv);
            const double ax = std::fabs(loc.x - S.cx);
            if (!in_b_[i] && ax < S.half_w + 0.05) {
                const double bey = S.beyond(loc.y, loc.z);
                if (S.inside(loc.y, loc.z) || (bey > 0 && bey < 0.35 && S.over_cavity(loc.y, loc.z))) {
                    in_b_[i] = uint8_t(bk->id);
                    bk->load += VOL;
                }
            }
            if (ax < S.half_w + PLATE + 0.3 && loc.y > S.y0 - 0.3 && loc.y < S.y1 + 0.3 && loc.z > S.z0 - 0.3 && loc.z < S.z1 + 0.3) near = true;
        }
        if (now) continue;
        if (was && !in_b_[i]) leave_bucket(i, *buckets_[size_t(was) - 1]);
        if (!fresh_ || age_[i] < 0.1) continue;
        if (!in_b_[i] && !beds_.empty() && into_bed(i, dt)) continue;
        const double vx = v_[I], vy = v_[I + 1], vz = v_[I + 2];
        const double speed = js::hypot({vx, vy, vz});
        still_[i] = speed < 0.25 ? float(still_[i] + dt) : 0.f;
        const double gx = x_[I], gz = x_[I + 2];
        if (!Tr.in_bounds(gx, gz, 1)) { bake(i); continue; }
        const double hgt = Tr.height_at(gx, gz);
        const bool touching = x_[I + 1] - R - hgt < 0.03;
        if (in_b_[i]) continue;
        if ((touching && still_[i] > (near ? 0.25 : 0.12)) || (!near && still_[i] > 1.5) || age_[i] > 40 || x_[I + 1] < hgt - 0.5) {
            if (near && x_[I + 1] >= hgt - 0.5 && under_steel(i)) continue;
            bake(i);
        }
    }
}

template <class T>
void GranularSim<T>::leave_bucket(uint32_t i, Bucket& bk) {
    Vec3 mouth = bk.opening_local();
    mouth.apply_quaternion(bk.q1);
    if (mouth.y > 0.5) return;
    const size_t I = size_t(i) * 3;
    const double h = js::hypot({v_[I], v_[I + 2]});
    if (h > SPILL_SLIDE) { v_[I] = float(v_[I] * (SPILL_SLIDE / h)); v_[I + 2] = float(v_[I + 2] * (SPILL_SLIDE / h)); }
    if (v_[I + 1] > 0) v_[I + 1] = 0;
    ops_.insert(ops_.end(), {double(OP_SPILL), double(i), 0, 0, 0, 0, 0, 0, SPILL_SLIDE, 0, 0, 0});
}

template <class T>
bool GranularSim<T>::into_bed(uint32_t i, double dt) {
    const size_t I = size_t(i) * 3;
    for (auto& bp : beds_) {
        Bed& bed = *bp;
        const BedSpec& s = bed.spec;
        const double ex = x_[I] - bed.centre.x, ey = x_[I + 1] - bed.centre.y, ez = x_[I + 2] - bed.centre.z;
        if (ex * ex + ey * ey + ez * ez > bed.radius * bed.radius) continue;
        Vec3 loc{x_[I], x_[I + 1], x_[I + 2]};
        loc.apply_matrix4(bed.inv);
        if (std::fabs(loc.x) >= s.half_w || loc.z <= s.z_tail || loc.z >= s.z_front) continue;
        if (loc.y < s.bottom_y - UNDER_FLOOR) continue;
        const double surf = bed.floor_at(loc.z) + bed.depth_at(loc.x, loc.z) + R;
        if (loc.y > surf + 0.08) { still_[i] = 0; return true; }
        Vec3 prev = loc;
        prev.apply_matrix4(bed.m0);
        const double vx = v_[I] - (x_[I] - prev.x) / dt, vy = v_[I + 1] - (x_[I + 1] - prev.y) / dt, vz = v_[I + 2] - (x_[I + 2] - prev.z) / dt;
        still_[i] = js::hypot({vx, vy, vz}) < 0.35 ? float(still_[i] + dt) : 0.f;
        if (still_[i] > 0.15) {
            bed.deposit(loc.x, loc.z, VOL);
            ++tally_.bedded;
            remove_at(i);
        }
        return true;
    }
    return false;
}

template <class T>
void GranularSim<T>::bake(uint32_t i) {
    const size_t I = size_t(i) * 3;
    const double lim = T::HALF - 1.5;
    const double gx = jmax(-lim, jmin(lim, double(x_[I]))), gz = jmax(-lim, jmin(lim, double(x_[I + 2])));
    t_.deposit_at(gx, gz, VOL);
    if (r_() < 0.12) {
        const double s = size_[i] * (0.8 + r_() * 0.6);
        clods.push_back({gx, gz, s, tint_[i]});
    }
    ++tally_.baked;
    remove_at(i);
}

template <class T>
void GranularSim<T>::remove_at(uint32_t i) {
    const uint32_t last = --n_;
    if (i == last) return;
    ops_.insert(ops_.end(), {double(OP_MOVE), double(i), double(last), 0, 0, 0, 0, 0, 0, 0, 0, 0});
    for (size_t c = 0; c < 3; ++c) {
        x_[i * 3 + c] = x_[last * 3 + c]; p_[i * 3 + c] = p_[last * 3 + c]; v_[i * 3 + c] = v_[last * 3 + c];
        cell_[i * 3 + c] = cell_[last * 3 + c];
    }
    for (size_t c = 0; c < 4; ++c) rot_[i * 4 + c] = rot_[last * 4 + c];
    still_[i] = still_[last]; age_[i] = age_[last]; in_b_[i] = in_b_[last]; shield_[i] = shield_[last];
    size_[i] = size_[last]; tint_[i] = tint_[last];
}

template class GranularSim<terrain::Terrain>;
template class GranularSim<terrain::CompactTerrain>;

}  // namespace sim
