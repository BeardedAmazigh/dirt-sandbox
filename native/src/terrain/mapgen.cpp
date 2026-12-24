// Port of src/mapgen.ts and src/noise.ts, and of the map build in src/terrain.ts (Terrain constructor).
// Expressions keep the browser's order of operations: with doubles and no FMA (/fp:precise,
// -ffp-contract=off) every result is the browser's. Float32Array storage is kept as float.
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <atomic>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>

#include "core/jobs.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

namespace mapgen {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double PI = 3.141592653589793;  // Math.PI

// Math.max / Math.min, signed zeros included (+0 is the larger), as the browser computes them.
inline double jmax(double a, double b) {
    if (a != a || b != b) return std::numeric_limits<double>::quiet_NaN();
    if (a == b) return (a == 0 && std::signbit(a)) ? b : a;
    return a > b ? a : b;
}
inline double jmin(double a, double b) {
    if (a != a || b != b) return std::numeric_limits<double>::quiet_NaN();
    if (a == b) return (a == 0 && !std::signbit(a)) ? b : a;
    return a < b ? a : b;
}
// THREE.MathUtils
inline double smooth(double x, double lo, double hi) {
    if (x <= lo) return 0;
    if (x >= hi) return 1;
    x = (x - lo) / (hi - lo);
    return x * x * (3 - 2 * x);
}
inline double clamp(double v, double lo, double hi) { return jmax(lo, jmin(hi, v)); }
inline double lerp(double x, double y, double t) { return (1 - t) * x + t * y; }
inline double hypot2(double a, double b) { return js::hypot({a, b}); }

/// 1 on ridges, 0 in valleys: sharp crests for mountains.
double ridged(double x, double z, int oct) {
    double sum = 0, amp = 1, freq = 1, norm = 0;
    for (int i = 0; i < oct; i++) {
        const double n = 1 - std::fabs(fbm(x * freq + i * 17.3, z * freq - i * 9.1, 1));
        sum += n * n * amp;
        norm += amp;
        amp *= 0.5;
        freq *= 2.03;
    }
    return sum / norm;
}

// ---------------------------------------------------------------- river

constexpr int R_X0 = -900, R_X1 = 900, R_STEP = 4;
constexpr int R_COUNT = (R_X1 - R_X0) / R_STEP + 1;
std::array<float, R_COUNT> riverZ{}, riverW{};

double centreZ(double x) { return 78 + 22 * js::sin(x * 0.0125 + 1.0) + 14 * fbm(x * 0.008 + 5, 2.5, 3); }
double riverHalfWidth(double x) { return 5 + 1.6 * fbm(x * 0.02, 7.7, 2); }
constexpr double RIVER_DEPTH = 1.1;

double landform(double x, double z);
double landBase(double x, double z);

/// riverAt without the first-use check (used while the tables are being built).
RiverInfo riverAt(double x, double z) {
    const double f = clamp((x - R_X0) / R_STEP, 0, R_COUNT - 1.001);
    const int i = int(std::floor(f));
    const double t = f - i;
    const double z0 = riverZ[size_t(i)], z1 = riverZ[size_t(i + 1)];
    const double zc = z0 + (z1 - z0) * t;
    const double slope = (z1 - z0) / R_STEP;
    RiverInfo r;
    r.sd = (z - zc) / std::sqrt(1 + slope * slope);
    r.half_w = riverHalfWidth(x);
    const double w0 = riverW[size_t(i)], w1 = riverW[size_t(i + 1)];
    r.level = w0 + (w1 - w0) * t;
    return r;
}

// ---------------------------------------------------------------- quarry

struct Quarry { double t, h, full; };
Quarry quarry(double x, double z) {
    const double span = smooth(x, -75, -45) * (1 - smooth(x, 35, 65));
    const double back = 1 - smooth(-z, 95, 125);
    if (span * back <= 0 || z > -20) return {0, 0, 0};
    const double edge = -34 + fbm(x * 0.05, 11.0, 3) * 5;
    const double t = clamp((edge - z) / 2.0, 0, 1);
    const double h = (7.5 + fbm(x * 0.03, z * 0.03, 2) * 1.5) * span * back;
    return {t, t * h, span * back};
}

// ---------------------------------------------------------------- lake, heath, old forest

constexpr double LAKE_X = -168, LAKE_Z = -150, LAKE_R = 42, LAKE_DEPTH = 3.2;
double lakeLevel = 0;

// The highland lake (the game's map, not the browser's; docs/NATIVE_MISSION.md): the land round the lake is
// lifted by HL_LIFT where lakeD < HL_FULL, easing back to the browser's ground by HL_END, so the lake's level
// (taken from the shore, as before) stands above the river. A rim HL_RIM above the level, between lakeD
// HL_RIM0 and HL_RIM1, keeps it in its basin until a canal is cut.
bool gHighland = false;
std::atomic<bool> gMapUsed{false};
double HL_LIFT = 6.0, HL_FULL = 1.9, HL_END = 3.2, HL_RIM = 0.8, HL_RIM0 = 1.2, HL_RIM1 = 2.3, HL_WALL = 10;
double lakeD(double x, double z);
double highlandLift(double x, double z) {
    return HL_LIFT * (1 - smooth(lakeD(x, z), HL_FULL, HL_END));
}

double lakeD(double x, double z) {
    const double dx = x - LAKE_X, dz = z - LAKE_Z;
    const double a = js::atan2(dz, dx);
    const double wob = 1 + 0.16 * js::sin(a * 3 + 0.7) + 0.08 * js::sin(a * 5 - 1.3) +
                       0.12 * fbm(js::cos(a) * 1.5 + 4, js::sin(a) * 1.5, 2);
    return hypot2(dx, dz) / (LAKE_R * wob);
}

double computeLakeSurface() {
    double m = kInf;
    for (int k = 0; k < 64; k++) {
        const double a = (k / 64.0) * PI * 2;
        for (const double f : {1.05, 1.25}) {
            double lo = 0, hi = LAKE_R * 3;
            for (int it = 0; it < 20; it++) {
                const double mid = (lo + hi) / 2;
                if (lakeD(LAKE_X + js::cos(a) * mid, LAKE_Z + js::sin(a) * mid) < f) lo = mid;
                else hi = mid;
            }
            m = jmin(m, landBase(LAKE_X + js::cos(a) * lo, LAKE_Z + js::sin(a) * lo));
        }
    }
    return m - 0.5;
}

constexpr double HEATH_X = -150, HEATH_Z = 168, HEATH_R = 62;
constexpr double OLDWOOD_X = -200, OLDWOOD_Z = 10, OLDWOOD_R = 70;

double edgeDist(double x, double z) {
    return jmax(std::fabs(x), std::fabs(z)) + fbm(x * 0.01 + 3, z * 0.01 - 2, 3) * 18;
}

double landform(double x, double z) {
    double h = landBase(x, z);
    const double hz = heath_at(x, z);
    if (hz > 0) h += hz * (1.6 * ridged(x * 0.03 + 2, z * 0.012 - 5, 2) + 0.6 * fbm(x * 0.05, z * 0.05, 2) - 0.7);
    const double L = lakeD(x, z);
    if (L < 1.8) {
        const double lv = lakeLevel;
        const double t = L < 1 ? lv - LAKE_DEPTH * (1 - L * L) - 0.15 : lv - 0.15 + (L - 1) * LAKE_R * 0.09;
        h = jmin(h, t);
    }
    // The game's: the bowl round the lake climbs ever steeper to the mountains instead of ending in a sheer cut.
    else if (gHighland && L < 3) h = jmin(h, lakeLevel - 0.15 + (L - 1) * LAKE_R * 0.09 + (L - 1.8) * LAKE_R * (0.7 + (L - 1.8) * 2.2));
    if (gHighland && L > HL_RIM0 - 0.1 && L < HL_RIM1 + 0.3) {
        const double k = smooth(L, HL_RIM0 - 0.1, HL_RIM0 + 0.1) * (1 - smooth(L, HL_RIM1 - 0.1, HL_RIM1 + 0.3));
        const double dzn = (z - LAKE_Z) / jmax(1e-9, hypot2(x - LAKE_X, z - LAKE_Z));  // 1 facing the river (south)
        const double rim = lakeLevel + HL_RIM + HL_WALL * (1 - smooth(dzn, 0.25, 0.7));
        if (rim > h) h += (rim - h) * k;
    }
    return h;
}

double landBase(double x, double z) {
    const double r = hypot2(x - 4, z - 6);
    const double v = smooth(std::fabs(z - centreZ(x)), 22, 95);
    double h = fbm(x * 0.012 + 3.1, z * 0.012 - 7.3, 4) * 3.0 * (0.35 + 0.65 * v);
    h += fbm(x * 0.0055 - 4, z * 0.0055 + 8, 3) * 9 * smooth(r, 45, 110) * v;
    h += (1 - v) * (-0.006 * x - 0.4);
    const double m = hypot2(x - 118, z + 112);
    const double massif = (1 - smooth(m, 25, 95)) * (24 + 30 * ridged(x * 0.012, z * 0.012, 4));
    h += massif * smooth(r, 60, 110);
    const double w = hypot2((x + 120) * 0.7, z + 30);
    h += (1 - smooth(w, 10, 60)) * (10 + 12 * ridged(x * 0.015 + 4, z * 0.015, 3));
    const double e = smooth(edgeDist(x, z), 200, 262);
    if (e > 0) {
        const double gapK = smooth(std::fabs(z - centreZ(x)), 22, 120);
        h += e * (38 + 42 * ridged(x * 0.007 + 1, z * 0.007 - 3, 5)) * gapK;
    }
    if (gHighland) h += highlandLift(x, z);
    return h;
}

// ---------------------------------------------------------------- roads, yards, fields

constexpr double ROAD_KNOTS[][2] = {{-64, -66}, {-61, -44}, {-52, -20}, {-40, -2},  {-31, 14},  {-28, 40},
                                    {-23, 66},  {-17, 92},  {-12, 112}, {0, 125},   {40, 130},  {80, 124},
                                    {120, 120}, {160, 112}, {200, 104}, {260, 100}, {330, 98}};
constexpr int NKNOTS = int(std::size(ROAD_KNOTS));
constexpr double ROAD_BLEND = 7;

std::vector<Pad> PADS = {{-50, 30, 16, 12, 0, Pad::Yard}, {62, 145, 20, 11, 0, Pad::Farm}};
const std::vector<Field> FIELDS = {{-8, 136, 36, 160, Field::Corn},
                                   {92, 128, 136, 154, Field::Wheat},
                                   {150, 132, 192, 158, Field::Corn},
                                   {20, 170, 64, 192, Field::Wheat},
                                   {96, 166, 140, 190, Field::Corn}};

std::vector<RoadPoint> roadPts;
constexpr int RG = 2, RG_HALF = 340, RGN = (2 * RG_HALF) / RG + 1;
std::vector<float> roadDist, roadY;

double padDist(const Pad& p, double x, double z) {
    const double dx = jmax(0, std::fabs(x - p.cx) - p.hx), dz = jmax(0, std::fabs(z - p.cz) - p.hz);
    return hypot2(dx, dz);
}

double buildUp(double x, double z, double b) {
    for (const Pad& p : PADS) {
        const double d = padDist(p, x, z);
        if (d < 9) b = lerp(b, p.y, 1 - smooth(d, 0, 9));
    }
    const RoadInfo r = road_at(x, z);
    if (r.d < ROAD_HALF + ROAD_BLEND) {
        const double crown = r.y + 0.12 - jmin(r.d, ROAD_HALF) * 0.03;
        b = lerp(b, crown, 1 - smooth(r.d, ROAD_HALF, ROAD_HALF + ROAD_BLEND));
    }
    return b;
}

// The tables, built once in the browser's order of first use: the river (which needs the lake
// level), the pads, then the road (its grade follows the river and the land).
void initRiver() {
    for (int i = 0; i < R_COUNT; i++) riverZ[size_t(i)] = float(centreZ(R_X0 + i * R_STEP));
    std::array<float, R_COUNT> g{}, s{};
    for (int i = 0; i < R_COUNT; i++) g[size_t(i)] = float(landform(R_X0 + i * R_STEP, riverZ[size_t(i)]));
    constexpr int K = 4;
    for (int i = 0; i < R_COUNT; i++) {
        double m = kInf;
        for (int k = -K; k <= K; k++) m = jmin(m, g[size_t(std::clamp(i + k, 0, R_COUNT - 1))]);
        s[size_t(i)] = float(m);
    }
    const int i0 = int(js::round((-MAP_HALF - 40 - R_X0) / R_STEP));
    double level = kInf;
    for (int i = 0; i < R_COUNT; i++) {
        if (i < i0) { riverW[size_t(i)] = float(s[size_t(i)] - 0.7); continue; }
        level = jmin(level, s[size_t(i)] - 0.7);
        riverW[size_t(i)] = float(level);
    }
}

void initPads() {
    if (gHighland) PADS.push_back({HangarSite::CX, HangarSite::CZ, HangarSite::HX, HangarSite::HZ, 0, Pad::Hangar});
    for (Pad& p : PADS) {
        double s = 0;
        int n = 0;
        for (double z = -p.hz; z <= p.hz; z += 4)
            for (double x = -p.hx; x <= p.hx; x += 4) { s += landform(p.cx + x, p.cz + z); n++; }
        p.y = s / n + (p.kind == Pad::Hangar ? 0.4 : 0.1);
    }
}

void buildRoadPath() {
    std::vector<RoadPoint> pts;
    const auto& K = ROAD_KNOTS;
    for (int i = 0; i < NKNOTS - 1; i++) {
        const double* p0 = K[std::max(0, i - 1)];
        const double* p1 = K[i];
        const double* p2 = K[i + 1];
        const double* p3 = K[std::min(NKNOTS - 1, i + 2)];
        const double len = hypot2(p2[0] - p1[0], p2[1] - p1[1]);
        const int steps = int(std::ceil(len));
        for (int s = 0; s < steps; s++) {
            const double t = double(s) / steps, t2 = t * t, t3 = t2 * t;
            auto cr = [&](double a, double b, double c, double d) {
                return 0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3);
            };
            pts.push_back({cr(p0[0], p1[0], p2[0], p3[0]), cr(p0[1], p1[1], p2[1], p3[1]), 0, 0, 0, 0});
        }
    }
    pts.push_back({K[NKNOTS - 1][0], K[NKNOTS - 1][1], 0, 0, 0, 0});
    const int np = int(pts.size());
    std::vector<double> raw(static_cast<size_t>(np));
    for (int i = 0; i < np; i++) raw[size_t(i)] = landform(pts[size_t(i)].x, pts[size_t(i)].z) + quarry(pts[size_t(i)].x, pts[size_t(i)].z).h;
    double s = 0;
    for (int i = 0; i < np; i++) {
        const RoadPoint& a = pts[size_t(std::max(0, i - 1))];
        const RoadPoint& b = pts[size_t(std::min(np - 1, i + 1))];
        double l = hypot2(b.x - a.x, b.z - a.z);
        if (l == 0) l = 1;  // `|| 1`
        RoadPoint& p = pts[size_t(i)];
        p.dx = (b.x - a.x) / l;
        p.dz = (b.z - a.z) / l;
        if (i > 0) s += hypot2(p.x - pts[size_t(i - 1)].x, p.z - pts[size_t(i - 1)].z);
        p.s = s;
        double sum = 0;
        int n = 0;
        for (int k = -18; k <= 18; k++) {
            const int j = i + k;
            if (j >= 0 && j < np) { sum += raw[size_t(j)]; n++; }
        }
        p.y = sum / n;
    }
    for (RoadPoint& p : pts) {
        const RiverInfo r = riverAt(p.x, p.z);
        const double near = 1 - smooth(std::fabs(r.sd), r.half_w + 6, r.half_w + 26);
        if (near > 0) p.y = lerp(p.y, r.level + 1.3, near);
    }
    roadPts = std::move(pts);
}

void initRoadGrid() {
    roadDist.assign(size_t(RGN) * RGN, 1e9f);
    roadY.assign(size_t(RGN) * RGN, 0.f);
    const double R = ROAD_HALF + ROAD_BLEND + 4;
    const int rc = int(std::ceil(R / RG));
    for (const RoadPoint& p : roadPts) {
        const int gx = int(js::round((p.x + RG_HALF) / RG)), gz = int(js::round((p.z + RG_HALF) / RG));
        for (int dz = -rc; dz <= rc; dz++)
            for (int dx = -rc; dx <= rc; dx++) {
                const int ix = gx + dx, iz = gz + dz;
                if (ix < 0 || iz < 0 || ix >= RGN || iz >= RGN) continue;
                const double x = double(ix * RG - RG_HALF), z = double(iz * RG - RG_HALF);
                const double ex = x - p.x, ez = z - p.z;
                const double along = ex * p.dx + ez * p.dz;
                if (std::fabs(along) > 0.75) continue;
                const double d = std::fabs(ex * -p.dz + ez * p.dx);
                const size_t k = size_t(iz) * RGN + size_t(ix);
                if (d < roadDist[k]) { roadDist[k] = float(d); roadY[k] = float(p.y); }
            }
    }
}

std::once_flag ready;

}  // namespace

// ---------------------------------------------------------------- noise.ts

double value_noise(double x, double y) {
    const double xi = std::floor(x), yi = std::floor(y);
    const double xf = x - xi, yf = y - yi;
    const double a = js::hash2(xi, yi), b = js::hash2(xi + 1, yi);
    const double c = js::hash2(xi, yi + 1), d = js::hash2(xi + 1, yi + 1);
    const double u = xf * xf * (3 - 2 * xf), v = yf * yf * (3 - 2 * yf);
    return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}

double fbm(double x, double y, int octaves) {
    double sum = 0, amp = 1, freq = 1, norm = 0;
    for (int i = 0; i < octaves; i++) {
        sum += (value_noise(x * freq, y * freq) * 2 - 1) * amp;
        norm += amp;
        amp *= 0.5;
        freq *= 2;
    }
    return sum / norm;
}

// ---------------------------------------------------------------- mapgen.ts

void use_highland(bool on) {
    if (gMapUsed.load() && on != gHighland) throw std::logic_error("mapgen::use_highland after the map was first used");
    gHighland = on;
}
bool highland() { return gHighland; }
void tune_highland(double lift, double full, double end, double rim, double rim0, double rim1, double wall) {
    if (gMapUsed.load()) throw std::logic_error("mapgen::tune_highland after the map was first used");
    HL_LIFT = lift; HL_FULL = full; HL_END = end; HL_RIM = rim; HL_RIM0 = rim0; HL_RIM1 = rim1; HL_WALL = wall;
}

void init() {
    std::call_once(ready, [] {
        gMapUsed = true;
        lakeLevel = computeLakeSurface();
        initRiver();
        initPads();
        buildRoadPath();
        initRoadGrid();
    });
}

RiverInfo river_at(double x, double z) {
    init();
    return riverAt(x, z);
}

double water_at(double x, double z) {
    const RiverInfo r = river_at(x, z);
    if (std::fabs(r.sd) < r.half_w + 2.5) return r.level;
    if (lakeD(x, z) < 1.25) return lakeLevel;
    return -kInf;
}

std::vector<RiverPoint> river_path(double x0, double x1, double step) {
    init();
    std::vector<RiverPoint> pts;
    for (double x = x0; x <= x1 + 1e-6; x += step) {
        const double z = centreZ(x), z2 = centreZ(x + 0.5);
        const double l = hypot2(0.5, z2 - z);
        const RiverInfo r = river_at(x, z);
        pts.push_back({x, z, r.level, r.half_w, 0.5 / l, (z2 - z) / l});
    }
    return pts;
}

LakeInfo lake_at(double x, double z) {
    init();
    return {lakeLevel, lakeD(x, z)};
}

double heath_at(double x, double z) {
    const double d = hypot2((x - HEATH_X) * 0.85, z - HEATH_Z) + fbm(x * 0.02 + 30, z * 0.02 - 8, 3) * 22;
    return 1 - smooth(d, HEATH_R * 0.55, HEATH_R);
}

double old_forest_at(double x, double z) {
    const double d = hypot2(x - OLDWOOD_X, (z - OLDWOOD_Z) * 0.8) + fbm(x * 0.015 - 12, z * 0.015 + 3, 3) * 25;
    return 1 - smooth(d, OLDWOOD_R * 0.5, OLDWOOD_R);
}

double outcrop(double x, double z) {
    const double o = clamp((fbm(x * 0.028 + 50, z * 0.028 - 20, 3) - 0.42) / 0.5, 0, 1);
    return o * smooth(hypot2(x - 4, z - 6), 40, 70);
}

double land_at(double x, double z) {
    init();
    return landform(x, z) + outcrop(x, z) * 2.5;
}

// ---------------------------------------------------------------- the waterfall (the game's map)

const std::vector<FallPoint>& waterfall() {
    static const std::vector<FallPoint> P = [] {
        const double pool = lakeLevel + 0.05;
        return std::vector<FallPoint>{{-169, pool + 25, -248.5, 1.2}, {-169.4, pool + 24.6, -247, 1.3},  {-171.2, pool + 11.2, -240.5, 1.7}, {-172.5, pool + 10.95, -238, 2.1},
                                      {-176, pool + 10.85, -232, 1.7}, {-181, pool + 10.7, -226, 1.6},    {-185.5, pool + 10.55, -220, 1.8},  {-186, pool + 10.4, -214, 2.0},
                                      {-185.2, pool + 10.2, -210.6, 2.2}, {-185, pool + 9.7, -209.6, 2.3}, {-185, pool, -207.6, 2.6}};
    }();
    return P;
}
namespace {
/// Distance to the fall's course and the water's height there (y), its half width (w); `d` 1e9 when far from it.
struct NearFall { double d = 1e9, y = 0, w = 0; };
NearFall near_fall(double x, double z) {
    NearFall r;
    if (x < -205 || x > -150 || z > -185) return r;
    const auto& P = waterfall();
    for (size_t k = 0; k + 1 < P.size(); ++k) {
        const FallPoint &a = P[k], &b = P[k + 1];
        const double ex = b.x - a.x, ez = b.z - a.z;
        const double t = clamp(((x - a.x) * ex + (z - a.z) * ez) / (ex * ex + ez * ez), 0, 1);
        const double d = hypot2(x - a.x - ex * t, z - a.z - ez * t);
        if (d < r.d) r = {d, a.y + (b.y - a.y) * t, a.half_w + (b.half_w - a.half_w) * t};
    }
    return r;
}
/// The ground under and round the fall: the stream's bed, the two faces, the cove at its foot.
double fall_ground(double x, double z, double b) {
    const NearFall f = near_fall(x, z);
    const FallPoint& foot = waterfall().back();
    if (f.d < 9) {
        const double in = smooth(f.d, f.w * 0.55, f.w + 1.0);
        const double bed = f.y - 0.45 + in * 0.95 + jmax(0, f.d - f.w - 1) * 0.12;
        b += (bed - b) * (1 - smooth(f.d, f.w + 1.2, 8.5));
    }
    // The cove: a pool under the fall, open to the lake, below the terrace's edge.
    if (z > foot.z - 0.6 && z < foot.z + 26 && std::fabs(x - foot.x) < 11) {
        const double across = std::fabs(x - foot.x), out = z - foot.z;
        const double floor_ = lakeLevel - 1.5 + smooth(across, 2.5, 7.5) * 1.3;
        const double k = (1 - smooth(across, 5.5, 8.5 + out * 0.1)) * smooth(out, -0.6, 0.5) * (1 - smooth(out, 16, 26));
        if (floor_ < b) b += (floor_ - b) * k;
    }
    return b;
}
}  // namespace

double finish_surface(double x, double z, double land) {
    init();
    double b = land + fbm(x * 0.06, z * 0.06, 3) * 0.35 + quarry(x, z).h;
    b = buildUp(x, z, b);
    const RiverInfo r = river_at(x, z);
    const double d = std::fabs(r.sd), W = r.half_w, wl = r.level;
    if (d < W + 60) {
        const double bankTop = wl + 0.45;
        const double P = d < W + 3.5 ? wl - RIVER_DEPTH + (RIVER_DEPTH + 0.45) * smooth(d, 0.15 * W, W + 3.5)
                                     : bankTop + (d - W - 3.5) * 0.42;
        const double levee = bankTop - jmax(0, d - W - 3.5) * 0.3;
        b = jmin(jmax(b, levee), P);
    }
    if (gHighland) b = fall_ground(x, z, b);
    return b;
}

double surface_at(double x, double z) { return finish_surface(x, z, land_at(x, z)); }

double soil_noise(double x, double z) { return fbm(x * 0.05 + 40, z * 0.05, 3); }

double soil_depth_at(double x, double z, double surf, double slope, double outc, double noise) {
    const Quarry q = quarry(x, z);
    if (q.t > 0 && q.t < 1 && q.full > 0.5) return 0;
    if (q.t >= 1 && q.full > 0.5) return 0.35;
    double s = 2.6 + noise * 0.8;
    s -= jmax(0, slope - 0.7) * 4.5;
    s -= jmax(0, surf - 30) * 0.05;
    s += noise * jmin(1, slope) * 1.2;
    s -= outc * 6;
    return clamp(s, 0, 3.4);
}

bool fertile(double x, double z, double surf, double slope) {
    if (slope > (surf > 14 ? 0.95 : 0.6)) return false;
    if (developed(x, z, 4)) return false;
    const RiverInfo r = river_at(x, z);
    if (std::fabs(r.sd) < r.half_w + 3) return false;
    if (lakeD(x, z) < 1.12) return false;
    if (outcrop(x, z) > 0.2) return false;
    const Quarry q = quarry(x, z);
    if (q.t > 0 && q.t < 1 && q.full > 0.3) return false;
    return surf < 70;
}

const std::vector<RoadPoint>& road_path() {
    init();
    return roadPts;
}

RoadInfo road_at(double x, double z) {
    init();
    const double fx = (x + RG_HALF) / RG, fz = (z + RG_HALF) / RG;
    const double flx = std::floor(fx), flz = std::floor(fz);
    if (flx < 0 || flz < 0 || flx >= RGN - 1 || flz >= RGN - 1) return {1e9, 0};
    const int ix = int(flx), iz = int(flz);
    const double tx = fx - ix, tz = fz - iz;
    const size_t k = size_t(iz) * RGN + size_t(ix);
    const size_t ks[4] = {k, k + 1, k + RGN, k + RGN + 1};
    const double ws[4] = {(1 - tx) * (1 - tz), tx * (1 - tz), (1 - tx) * tz, tx * tz};
    double d = 0, y = 0, wsum = 0;
    bool far = false;
    for (int j = 0; j < 4; j++) {
        if (roadDist[ks[j]] > 1e8) { far = true; continue; }
        d += roadDist[ks[j]] * ws[j];
        y += roadY[ks[j]] * ws[j];
        wsum += ws[j];
    }
    if (wsum < 1e-6) return {1e9, 0};
    return {d / wsum + (far ? 2 : 0), y / wsum};
}

const Pad* pad_at(double x, double z, double margin) {
    init();
    for (const Pad& p : PADS)
        if (padDist(p, x, z) <= margin) return &p;
    return nullptr;
}

const Field* field_at(double x, double z, double margin) {
    for (const Field& f : FIELDS)
        if (x > f.x0 - margin && x < f.x1 + margin && z > f.z0 - margin && z < f.z1 + margin) return &f;
    return nullptr;
}

bool developed(double x, double z, double margin) {
    return road_at(x, z).d < ROAD_HALF + 2.5 + margin || pad_at(x, z, 2 + margin) || field_at(x, z, 1.5 + margin);
}

const std::vector<Pad>& pads() {
    init();
    return PADS;
}
const std::vector<Field>& fields() { return FIELDS; }

// ---------------------------------------------------------------- the Terrain constructor's map

// ---------------------------------------------------------------- hard rock (the game's map)

namespace {
// How much of a rock the ground is here: bare rock above ROCK_BARE, buried the deeper the further below it. Steep ground
// makes most of it, and broad and fine noise decide where, so that cliffs and slopes are part rock, part earth; ridges
// (outcrop), the quarry's walls and high ground add to it. None on made ground, by the river, in the lake, or in the
// country between the lake and the river, where the canal goes.
constexpr double ROCK_BARE = 0.8;
double rockness(double x, double z, double surf, double slope, double outc) {
    const double steep = smooth(slope, 0.4, 1.05);
    double k = steep * 0.79 + outc * 0.75 + smooth(surf, 22, 55) * 0.16;
    const Quarry q = quarry(x, z);
    if (q.t > 0 && q.t < 1) k += 0.45 * q.full;
    k += (fbm(x * 0.021 + 71, z * 0.021 - 33, 3) * 0.85 + fbm(x * 0.085 - 12, z * 0.085 + 47, 3) * 0.4) * (0.3 + 0.7 * steep);
    const NearFall fall = near_fall(x, z);
    const bool by_fall = fall.d < 14 && z < waterfall().back().z + 6;
    if (by_fall) k += 1.1 * (1 - smooth(fall.d, fall.w + 2, 14));
    if (k < 0.2) return k;
    const RiverInfo r = river_at(x, z);
    k -= 1 - smooth(std::fabs(r.sd) - r.half_w, 4, 9);
    const double L = lakeD(x, z);
    if (!by_fall) k -= 1 - smooth(L, 1.04, 1.16);
    // The canal's country: the lake's side facing the river, down to it.
    if (z > LAKE_Z && z < centreZ(x)) k -= 1.2 * (1 - smooth(std::fabs(x - LAKE_X - 12), 62, 80));
    const double road = road_at(x, z).d;
    if (road < ROAD_HALF + 8) k -= 1 - smooth(road, ROAD_HALF + 2, ROAD_HALF + 8);
    if (developed(x, z, 3)) k -= 1;
    return k;
}
// Broken into blocks and ledges: what bare rock adds to the smooth surface (m), about -1.5 to 1.5.
// The ridge of hard rock all round the lake, some metres out from its shore: whatever way the players take their canal, it
// crosses it, and only the rock breaker opens it. On the river's side it stands out of the ground in outcrops, one of them on
// the suggested way, and lies under a little earth between them; under the high ground it goes on unseen, its top always over
// the lake's level. How deep its top lies under the ground (negative: how far it stands out of it); far away, very deep.
double ridge_depth(double x, double z, double surf) {
    const double L = lakeD(x, z);
    double deep = 1e9;
    if (L > 1.2 && L < 2.4) {
        const double high = surf - lakeLevel;
        const double line = 1.72 + 0.1 * fbm(x * 0.045 + 13, z * 0.045 - 29, 2);
        const double off = std::fabs(L - line) * hypot2(x - LAKE_X, z - LAKE_Z) / L;  // metres from its crest
        const double half = 1.7 + 1.2 * fbm(x * 0.11 - 5, z * 0.11 + 17, 2);
        const double beside = jmax(0, off - jmax(1.2, half));
        // The outcrops: where the noise says, and on the suggested way (docs/NATIVE_MISSION.md).
        const double way = 1 - smooth(hypot2(x + 107, z + 101), 4, 8);
        const double out = smooth(jmax(way, 0.5 + 1.7 * fbm(x * 0.075 + 41, z * 0.075 + 3, 2)), 0.45, 0.8) * (1 - smooth(high, 4, 6.5));
        const double cover = jmax(0.5 + 0.35 * fbm(x * 0.2, z * 0.2 + 9, 2), high - 2.6);
        deep = cover - out * (cover + 1.1) + beside * (1.9 + out * 0.8);
    }
    // Two lone outcrops farther on, that a canal can also go round.
    if (surf < lakeLevel + 4)
        for (const auto [cx, cz, r] : {std::array{-91.5, -86.0, 4.2}, std::array{-73.0, -62.0, 3.6}}) {
            const double d = hypot2(x - cx, z - cz) + 1.6 * fbm(x * 0.2 + cx, z * 0.2, 2);
            const double top = 1.5 + 0.9 * fbm(x * 0.35 - 7, z * 0.35 + cz, 2);  // a broad, uneven block
            deep = jmin(deep, jmax((d - r) * 2.1, -top));
        }
    if (deep < 3 && road_at(x, z).d < ROAD_HALF + 5) deep = jmax(deep, 3);
    return deep;
}
double crags(double x, double z, double surf) {
    double up = 0;
    for (const auto [size, high, seed] : {std::array{5.2, 0.95, 53.0}, std::array{2.3, 0.4, 17.0}, std::array{1.05, 0.14, 91.0}}) {
        const double gx = (x * 0.92 + z * 0.39 + fbm(x * 0.23, z * 0.23 + seed, 2) * 0.9) / size,
                     gz = (z * 0.92 - x * 0.39 + fbm(x * 0.21 + 31, z * 0.21 - seed, 2) * 0.9) / size;
        const double cx = std::floor(gx), cz = std::floor(gz);
        double d1 = 9, d2 = 9, v = 0;
        for (int b = -1; b <= 1; ++b)
            for (int a = -1; a <= 1; ++a) {
                const double hx = cx + a, hz = cz + b;
                const double px = hx + 0.15 + 0.7 * js::hash2(hx + seed, hz), pz = hz + 0.15 + 0.7 * js::hash2(hx, hz - seed);
                const double d = hypot2(px - gx, pz - gz);
                if (d < d1) { d2 = d1; d1 = d; v = js::hash2(hx * 3 + seed, hz * 5); }
                else if (d < d2) d2 = d;
            }
        up += high * ((v - 0.5) * 2 - 0.5 * (1 - smooth(d2 - d1, 0, 0.16)));
    }
    // Ledges, uneven from place to place.
    const double step = 2.3, at = (surf + up * 0.8 + x * 0.16 - z * 0.09 + fbm(x * 0.06, z * 0.06 + 7, 2) * 3) / step, f = at - std::floor(at);
    return up + (smooth(f, 0.25, 0.75) - f) * step * 0.6;
}
}  // namespace

terrain::Fields build_map(core::Jobs* jobs) {
    init();
    constexpr int N = 2048, V = N + 1, C = 4, NC = N / C + 1;
    constexpr double CELL = 0.25, HALF = N * CELL / 2;
    constexpr double DIGGABLE_DEPTH = 120;
    terrain::Fields f(V);
    std::vector<float> land(size_t(NC) * NC), outc(land.size()), noise(land.size()), sandC(land.size());
    auto rows = [&](uint32_t n, auto&& row) {
        if (jobs) jobs->parallel_for(n, row);
        else for (uint32_t i = 0; i < n; ++i) row(i);
    };
    rows(NC, [&](uint32_t cz) {
        for (int cx = 0; cx < NC; cx++) {
            const double x = cx * C * CELL - HALF, z = int(cz) * C * CELL - HALF;
            const size_t k = size_t(cz) * NC + size_t(cx);
            land[k] = float(land_at(x, z));
            outc[k] = float(outcrop(x, z));
            noise[k] = float(soil_noise(x, z));
            const LakeInfo L = lake_at(x, z);
            sandC[k] = float(jmax(heath_at(x, z), 1 - smooth(L.d, 1.08, 1.32)));
        }
    });
    auto lerpC = [&](const std::vector<float>& a, int ix, int iz) {
        const double gx = jmin(ix / double(C), NC - 1.0001), gz = jmin(iz / double(C), NC - 1.0001);
        const double x0 = std::floor(gx), z0 = std::floor(gz), fx = gx - x0, fz = gz - z0;
        const size_t k = size_t(z0) * NC + size_t(x0);
        return (a[k] * (1 - fx) + a[k + 1] * fx) * (1 - fz) + (a[k + NC] * (1 - fx) + a[k + NC + 1] * fx) * fz;
    };
    std::vector<float> surf(size_t(V) * V);
    rows(V, [&](uint32_t uz) {
        const int iz = int(uz);
        for (int ix = 0; ix < V; ix++) {
            const double x = ix * CELL - HALF, z = iz * CELL - HALF;
            const size_t i = size_t(iz) * V + size_t(ix);
            surf[i] = float(finish_surface(x, z, lerpC(land, ix, iz)));
            f.sand[i] = uint8_t(js::round(255 * lerpC(sandC, ix, iz)));
            f.water[i] = float(water_at(x, z));
            const RoadInfo road = road_at(x, z);
            if (road.d < ROAD_HALF + 1.2) {
                f.paved[i] = 1;
                uint8_t k = uint8_t(js::round(255 * (1 - smooth(road.d, ROAD_HALF - 0.6, ROAD_HALF + 1.2))));
                const bool rut = std::fabs(road.d - 1.15) < 0.32;
                if (rut && k > 250) k = uint8_t(254 - js::round(js::hash2(ix, iz) * 2));
                f.paved_k[i] = k;
            } else {
                const Pad* pad = pad_at(x, z, 0.8);
                const Field* fl = field_at(x, z);
                if (pad) {
                    f.paved[i] = pad->kind == Pad::Yard ? 2 : pad->kind == Pad::Farm ? 3 : PAVED_ASPHALT;
                    f.paved_k[i] = 255;
                } else if (fl && std::fabs(river_at(x, z).sd) > 12) {
                    f.paved[i] = fl->crop == Field::Corn ? 4 : 5;
                    f.paved_k[i] = 255;
                }
            }
        }
    });
    rows(V, [&](uint32_t uz) {
        const int iz = int(uz);
        for (int ix = 0; ix < V; ix++) {
            const size_t i = size_t(iz) * V + size_t(ix);
            const int xl = std::max(0, ix - 4), xr = std::min(N, ix + 4), zd = std::max(0, iz - 4), zu = std::min(N, iz + 4);
            const double slope =
                hypot2(double(surf[size_t(iz) * V + size_t(xr)]) - surf[size_t(iz) * V + size_t(xl)],
                       double(surf[size_t(zu) * V + size_t(ix)]) - surf[size_t(zd) * V + size_t(ix)]) /
                (8 * CELL);
            const double d = soil_depth_at(ix * CELL - HALF, iz * CELL - HALF, surf[i], slope,
                                           lerpC(outc, ix, iz), lerpC(noise, ix, iz));
            f.bed[i] = float(surf[i] - d);
            if (gHighland) {
                const double x = ix * CELL - HALF, z = iz * CELL - HALF;
                const double over = rockness(x, z, surf[i], slope, lerpC(outc, ix, iz)) - ROCK_BARE;
                const double edge = smooth(HALF - jmax(std::fabs(x), std::fabs(z)), 1, 5);
                if (over > 0) {
                    const NearFall fall = near_fall(x, z);  // its bed is worn smooth
                    const double top = surf[i] + crags(x, z, surf[i]) * smooth(over, 0, 0.16) * edge * smooth(fall.d, fall.w, fall.w + 2.5);
                    f.bed[i] = f.rock[i] = float(top);
                    f.soil[i] = 0;
                    continue;
                }
                const double ridge = ridge_depth(x, z, surf[i]);
                if (ridge < 0.03) {
                    f.bed[i] = f.rock[i] = float(surf[i] - ridge + 0.55 * crags(x, z, surf[i]) * smooth(-ridge, 0, 0.7));
                    f.soil[i] = 0;
                    continue;
                }
                // Beside bare rock it goes on under the earth, ever deeper.
                const double depth = jmin(ridge, jmin(DIGGABLE_DEPTH, -over * 30 + over * over * 260));
                f.rock[i] = float(surf[i] - depth);
                f.soil[i] = float(depth);
                continue;
            }
            const double deep = d >= 0.05 ? DIGGABLE_DEPTH : 0;
            f.rock[i] = float(surf[i] - d - deep);
            f.soil[i] = float(d + deep);
        }
    });
    return f;
}

}  // namespace mapgen
