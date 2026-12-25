// Rock as solid geometry (the native game's own): convex polyhedra that planes cut in two, and a rock made of several of them
// stuck together, as the rock breaker leaves it (breaking.hpp). Cutting loses nothing: the parts' volumes add up to the whole's.
#pragma once

#include "sim/three_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <utility>
#include <vector>

namespace scenery {

namespace solid {
using V = three::Vec3;
inline V add(const V& a, const V& b, double s = 1) { return {a.x + b.x * s, a.y + b.y * s, a.z + b.z * s}; }
inline V sub(const V& a, const V& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V mul(const V& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(const V& a, const V& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V cross(const V& a, const V& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double len(const V& a) { return std::sqrt(dot(a, a)); }
inline V unit(const V& a) { const double l = len(a); return l > 1e-300 ? mul(a, 1 / l) : V{0, 1, 0}; }

/// The points x with n · x <= d.
struct Plane { V n; double d = 0; };
struct Face {
    std::vector<uint16_t> v;  // counter-clockwise from outside
    bool fresh = false;       // where it broke
};

/// A convex solid.
struct Poly {
    std::vector<V> v;
    std::vector<Face> f;

    bool empty() const { return f.size() < 4; }
    Plane plane(const Face& k) const {
        V n{0, 0, 0}, mid{0, 0, 0};  // (Newell: all of its corners count)
        const V o = v[k.v[0]];
        for (size_t i = 0; i < k.v.size(); ++i) {
            const V a = sub(v[k.v[i]], o), b = sub(v[k.v[(i + 1) % k.v.size()]], o);
            n = add(n, cross(a, b));
            mid = add(mid, a, 1.0 / double(k.v.size()));
        }
        n = unit(n);
        return {n, dot(n, add(o, mid))};
    }
    double volume() const { return moments().first; }
    /// Volume, and the centre of it.
    std::pair<double, V> moments() const {
        if (v.empty()) return {0, {0, 0, 0}};
        const V o = v[0];
        double six = 0;
        V c{0, 0, 0};
        for (const auto& k : f)
            for (size_t i = 1; i + 1 < k.v.size(); ++i) {
                const V a = sub(v[k.v[0]], o), b = sub(v[k.v[i]], o), e = sub(v[k.v[i + 1]], o);
                const double t = dot(a, cross(b, e));
                six += t;
                c = add(c, add(add(a, b), e), t);
            }
        if (!(six > 1e-15)) return {0, o};
        return {six / 6, add(o, c, 1 / (4 * six))};
    }
    /// How far outside p is (m): below 0 inside. (Short of the true distance off an edge or a corner.)
    double outside(const V& p, V* normal = nullptr) const {
        double most = -1e300;
        for (const auto& k : f) {
            const Plane q = plane(k);
            const double d = dot(q.n, p) - q.d;
            if (d > most) { most = d; if (normal) *normal = q.n; }
        }
        return most;
    }
};

/// The parts of `p` under the plane and over it (either may be empty).
inline std::pair<Poly, Poly> cut(const Poly& p, const Plane& at, bool fresh = true) {
    constexpr double EPS = 1e-7;
    std::vector<double> d(p.v.size());
    std::vector<int8_t> side(p.v.size());
    bool under = false, over = false;
    for (size_t i = 0; i < p.v.size(); ++i) {
        d[i] = dot(at.n, p.v[i]) - at.d;
        side[i] = d[i] > EPS ? 1 : d[i] < -EPS ? -1 : 0;
        under |= side[i] < 0;
        over |= side[i] > 0;
    }
    if (!over) return {p, {}};
    if (!under) return {{}, p};
    auto half = [&](int keep) {
        Poly out;
        std::vector<int> to(p.v.size(), -1);
        std::map<std::pair<uint16_t, uint16_t>, uint16_t> on;  // where an edge meets the plane
        std::vector<uint16_t> rim;
        auto whole = [&](uint16_t i) {
            if (to[i] < 0) {
                to[i] = int(out.v.size());
                out.v.push_back(p.v[i]);
                if (side[i] == 0) rim.push_back(uint16_t(to[i]));
            }
            return uint16_t(to[i]);
        };
        for (const auto& k : p.f) {
            Face g;
            g.fresh = k.fresh;
            bool any = false;
            for (size_t i = 0; i < k.v.size(); ++i) {
                const uint16_t a = k.v[i], b = k.v[(i + 1) % k.v.size()];
                if (side[a] * keep >= 0) { g.v.push_back(whole(a)); any |= side[a] != 0; }
                if (side[a] * side[b] < 0) {
                    const auto key = std::minmax(a, b);
                    auto it = on.find(key);
                    if (it == on.end()) {
                        const uint16_t lo = key.first, hi = key.second;
                        const double t = d[lo] / (d[lo] - d[hi]);
                        out.v.push_back(add(p.v[lo], sub(p.v[hi], p.v[lo]), t));
                        it = on.emplace(key, uint16_t(out.v.size() - 1)).first;
                        rim.push_back(it->second);
                    }
                    g.v.push_back(it->second);
                }
            }
            if (any && g.v.size() >= 3) out.f.push_back(std::move(g));
        }
        if (rim.size() >= 3) {
            // The new face: the rim in order round its middle.
            V mid{0, 0, 0};
            for (uint16_t i : rim) mid = add(mid, out.v[i], 1.0 / double(rim.size()));
            const V n = mul(at.n, double(-keep));  // outward: up for the part under the plane
            V u = unit(cross(std::fabs(n.x) < 0.7 ? V{1, 0, 0} : V{0, 1, 0}, n));
            const V w = cross(n, u);
            std::vector<std::pair<double, uint16_t>> round;
            for (uint16_t i : rim) { const V r = sub(out.v[i], mid); round.push_back({std::atan2(dot(r, w), dot(r, u)), i}); }
            std::sort(round.begin(), round.end());
            Face cap;
            cap.fresh = fresh;
            for (const auto& r : round) cap.v.push_back(r.second);
            out.f.push_back(std::move(cap));
        }
        if (out.f.size() < 4) return Poly{};
        return out;
    };
    return {half(-1), half(1)};
}

/// The convex hull of these points (3 floats each, times `scale`).
inline Poly hull(const std::vector<float>& pos, double scale = 1, size_t faces = 44) {
    std::vector<V> pts;
    double reach = 0;
    for (size_t i = 0; i + 3 <= pos.size(); i += 3) {
        const V p{pos[i] * scale, pos[i + 1] * scale, pos[i + 2] * scale};
        bool seen = false;
        for (const V& q : pts) if (len(sub(p, q)) < 1e-4 * scale) { seen = true; break; }
        if (!seen) { pts.push_back(p); reach = std::max(reach, len(p)); }
    }
    if (pts.size() < 4) return {};
    const double EPS = 1e-6 * reach;
    // A tetrahedron, then point by point: the faces a point sees give way to new ones up to it.
    size_t a = 0, b = 0, c = 0, e = 0;
    double most = 0;
    for (size_t i = 0; i < pts.size(); ++i) if (const double l = len(sub(pts[i], pts[a])); l > most) { most = l; b = i; }
    most = 0;
    for (size_t i = 0; i < pts.size(); ++i) if (const double l = len(cross(sub(pts[b], pts[a]), sub(pts[i], pts[a]))); l > most) { most = l; c = i; }
    const V n0 = cross(sub(pts[b], pts[a]), sub(pts[c], pts[a]));
    most = 0;
    for (size_t i = 0; i < pts.size(); ++i) if (const double l = std::fabs(dot(n0, sub(pts[i], pts[a]))); l > most) { most = l; e = i; }
    if (!(most > 0)) return {};
    if (dot(n0, sub(pts[e], pts[a])) > 0) std::swap(b, c);
    struct Tri { size_t v[3]; Plane p; };
    std::vector<Tri> tris;
    auto tri = [&](size_t i, size_t j, size_t k) {
        const V n = unit(cross(sub(pts[j], pts[i]), sub(pts[k], pts[i])));
        tris.push_back({{i, j, k}, {n, dot(n, pts[i])}});
    };
    tri(a, b, c); tri(a, e, b); tri(b, e, c); tri(c, e, a);
    for (size_t i = 0; i < pts.size(); ++i) {
        std::map<std::pair<size_t, size_t>, int> edges;
        std::vector<Tri> keep;
        for (const auto& t : tris) {
            if (dot(t.p.n, pts[i]) - t.p.d > EPS) for (int k = 0; k < 3; ++k) edges[{t.v[k], t.v[(k + 1) % 3]}] = 1;
            else keep.push_back(t);
        }
        if (edges.empty()) continue;
        tris = std::move(keep);
        for (const auto& [g, one] : edges) if (!edges.count({g.second, g.first})) tri(g.first, g.second, i);
    }
    // A box cut by each of its planes once: faces of several triangles come out whole. A rock of very many small faces keeps the
    // main ones, about as many as `faces`; then it is made as big as it was.
    double exact = 0, area = 0;
    for (const auto& t : tris) {
        const V s = cross(sub(pts[t.v[1]], pts[t.v[0]]), sub(pts[t.v[2]], pts[t.v[0]]));
        exact += dot(pts[t.v[0]], s) / 6;
        area += len(s);
    }
    std::vector<std::pair<double, Plane>> planes;  // the biggest first
    for (const auto& t : tris) {
        const double big = len(cross(sub(pts[t.v[1]], pts[t.v[0]]), sub(pts[t.v[2]], pts[t.v[0]]))) / area;
        bool seen = false;
        for (auto& q : planes) if (dot(q.second.n, t.p.n) > 1 - 1e-7 && std::fabs(q.second.d - t.p.d) < 1e-4 * reach) { q.first += big; seen = true; break; }
        if (!seen) planes.push_back({big, t.p});
    }
    std::stable_sort(planes.begin(), planes.end(), [](const auto& x, const auto& y) { return x.first > y.first; });
    Poly out;
    for (double apart = 1 - 1e-7;; apart -= 0.01) {
        std::vector<Plane> cuts;
        for (const auto& [big, q] : planes) {
            bool seen = false;
            for (const auto& k : cuts) if (dot(k.n, q.n) > apart) { seen = true; break; }
            if (!seen || (apart > 0.9999)) cuts.push_back(q);
        }
        if (cuts.size() > faces && apart > 0.7) continue;
        const double B = reach * 2;
        out = {};
        for (int k = 0; k < 8; ++k) out.v.push_back({k & 1 ? B : -B, k & 2 ? B : -B, k & 4 ? B : -B});
        for (const auto& q : {std::array<uint16_t, 4>{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}})
            out.f.push_back({{q.begin(), q.end()}, false});
        for (const auto& q : cuts) out = cut(out, q, false).first;
        break;
    }
    const double grow = std::cbrt(exact / out.volume());
    for (auto& p : out.v) p = mul(p, grow);
    return out;
}

/// The area two flat faces, one against the other, share.
inline double shared(const Poly& a, const Face& fa, const Poly& b, const Face& fb) {
    const Plane p = a.plane(fa), q = b.plane(fb);
    if (dot(p.n, q.n) > -0.9995 || std::fabs(p.d + q.d) > 2e-3) return 0;
    std::vector<V> poly;
    for (uint16_t i : fa.v) poly.push_back(a.v[i]);
    for (size_t i = 0; i < fb.v.size() && !poly.empty(); ++i) {
        const V u = b.v[fb.v[i]], w = b.v[fb.v[(i + 1) % fb.v.size()]];
        const V n = unit(cross(sub(w, u), q.n));  // out of fb over this edge
        const double d = dot(n, u);
        std::vector<V> next;
        for (size_t k = 0; k < poly.size(); ++k) {
            const V x = poly[k], y = poly[(k + 1) % poly.size()];
            const double dx = dot(n, x) - d, dy = dot(n, y) - d;
            if (dx <= 0) next.push_back(x);
            if ((dx < 0 && dy > 0) || (dx > 0 && dy < 0)) next.push_back(add(x, sub(y, x), dx / (dx - dy)));
        }
        poly = std::move(next);
    }
    V s{0, 0, 0};
    for (size_t k = 1; k + 1 < poly.size(); ++k) s = add(s, cross(sub(poly[k], poly[0]), sub(poly[k + 1], poly[0])));
    return len(s) / 2;
}
}  // namespace solid

/// A rock as the breaker left it: convex cells, face to face, in its body's frame (m).
struct RockSolid {
    std::vector<solid::Poly> cells;
    double volume = 0, reach = 0;  // its farthest corner

    void measure() {
        volume = reach = 0;
        for (const auto& c : cells) {
            volume += c.volume();
            for (const auto& p : c.v) reach = std::max(reach, solid::len(p));
        }
    }
    solid::V centre() const {
        solid::V c{0, 0, 0};
        double all = 0;
        for (const auto& k : cells) { const auto [vol, at] = k.moments(); c = solid::add(c, at, vol); all += vol; }
        return all > 0 ? solid::mul(c, 1 / all) : c;
    }
    void move(const solid::V& by) {
        for (auto& c : cells) for (auto& p : c.v) p = solid::add(p, by);
    }
    double outside(const solid::V& p, solid::V* normal = nullptr) const {
        double least = 1e300;
        for (const auto& c : cells) {
            solid::V n;
            const double d = c.outside(p, &n);
            if (d < least) { least = d; if (normal) *normal = n; }
        }
        return least;
    }
    /// Its cells in groups that hold together.
    std::vector<std::vector<solid::Poly>> pieces() const {
        std::vector<int> group(cells.size(), -1);
        struct Box { solid::V lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9}; };
        std::vector<Box> box(cells.size());
        for (size_t i = 0; i < cells.size(); ++i)
            for (const auto& p : cells[i].v) {
                box[i].lo = {std::min(box[i].lo.x, p.x), std::min(box[i].lo.y, p.y), std::min(box[i].lo.z, p.z)};
                box[i].hi = {std::max(box[i].hi.x, p.x), std::max(box[i].hi.y, p.y), std::max(box[i].hi.z, p.z)};
            }
        auto apart = [&](size_t a, size_t b) {
            constexpr double E = 3e-3;
            const Box &p = box[a], &q = box[b];
            return p.lo.x > q.hi.x + E || q.lo.x > p.hi.x + E || p.lo.y > q.hi.y + E || q.lo.y > p.hi.y + E || p.lo.z > q.hi.z + E || q.lo.z > p.hi.z + E;
        };
        std::vector<std::vector<solid::Poly>> out;
        for (size_t s = 0; s < cells.size(); ++s) {
            if (group[s] >= 0) continue;
            std::vector<size_t> todo{s};
            group[s] = int(out.size());
            out.emplace_back();
            while (!todo.empty()) {
                const size_t a = todo.back();
                todo.pop_back();
                out.back().push_back(cells[a]);
                for (size_t b = 0; b < cells.size(); ++b) {
                    if (group[b] >= 0 || apart(a, b)) continue;
                    double area = 0;
                    for (const auto& fa : cells[a].f) for (const auto& fb : cells[b].f) area += solid::shared(cells[a], fa, cells[b], fb);
                    if (area < 2e-3) continue;
                    group[b] = group[s];
                    todo.push_back(b);
                }
            }
        }
        return out;
    }

    // ---- as bytes (the multiplayer's messages, the saved games): corners to 1/32767 of its reach.
    template <class Writer>
    void write(Writer& w) const {
        w.f32(float(reach));
        w.u8(uint8_t(cells.size()));
        for (const auto& c : cells) {
            w.u8(uint8_t(c.v.size()));
            for (const auto& p : c.v)
                for (const double x : {p.x, p.y, p.z}) w.u16(uint16_t(int(std::lround(std::clamp(x / reach, -1.0, 1.0) * 32767)) + 32768));
            w.u8(uint8_t(c.f.size()));
            for (const auto& f : c.f) {
                w.u8(uint8_t(f.v.size() | (f.fresh ? 128 : 0)));
                for (const uint16_t i : f.v) w.u8(uint8_t(i));
            }
        }
    }
    /// None when the bytes are no rock's.
    template <class Reader>
    static std::shared_ptr<RockSolid> read(Reader& r) {
        auto s = std::make_shared<RockSolid>();
        const double reach = r.f32();
        const int n = r.u8();
        if (!r.ok() || !(reach > 0.001 && reach < 20) || !n) return nullptr;
        for (int k = 0; k < n; ++k) {
            solid::Poly c;
            c.v.resize(r.u8());
            for (auto& p : c.v)
                for (double* x : {&p.x, &p.y, &p.z}) *x = (int(r.u16()) - 32768) / 32767.0 * reach;
            c.f.resize(r.u8());
            for (auto& f : c.f) {
                const uint8_t h = r.u8();
                f.fresh = h & 128;
                f.v.resize(h & 127);
                if (f.v.size() < 3) return nullptr;
                for (auto& i : f.v) { i = r.u8(); if (i >= c.v.size()) return nullptr; }
            }
            if (!r.ok() || c.empty()) return nullptr;
            s->cells.push_back(std::move(c));
        }
        s->measure();
        if (!(s->volume > 1e-7)) return nullptr;
        return s;
    }
};

}  // namespace scenery
