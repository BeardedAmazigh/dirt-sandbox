// The soil grains' game side: the browser's src/granular.ts ported line for line (BucketShape,
// Bucket, Bed, GranularSim), so that a scene gives the same grains, loads, heaps and ground to the bit
// (tests/grains_tests.cpp checks it against the browser's own GranularSim).
//
// GranularSim turns earth the buckets' steel overlaps into grains (excavate), packs each step for the
// solver (a GrainBackend: sim/thread_grains.hpp runs dirt_core's slabs on the job pool), takes its
// results back a step later with the edits made since replayed on them, judges which grains are in
// which bucket, and merges grains at rest back into the ground or into a tipping body's heap.
//
// Not ported: drawing (the instance matrices, the heap's mesh; Phase 6 draws from the arrays here),
// and the browser's fallback solver on the game's own thread (for browsers without worker threads or
// WebGPU; the native solver always has threads). Arithmetic is in doubles over float arrays, as
// JavaScript does; build without FMA contraction.
#pragma once

#include "sim/grain_backend.hpp"
#include "sim/three_math.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

namespace sim {

using three::Mat4;
using three::Quat;
using three::Vec2;
using three::Vec3;

namespace grain {
inline constexpr double R = 0.08;
/// (2 R)^3 as V8's Math.pow gives it.
inline const double VOL = std::bit_cast<double>(uint64_t(0x3f70c6f7a0b5ed8eull));
inline constexpr uint32_t MAX = 32768, CPU_LIMIT = 3400, PER_THREAD = 3000;
inline constexpr double MU_S = 0.85, MU_K = 0.55, MU_GROUND = 0.9;
inline constexpr int SUBSTEPS = 2, ITERS = 4;
inline constexpr double MAX_STEP_T = 6, V_MAX = 6, V_FRESH = 2, DV_MAX = 0.5, SPILL_SLIDE = 0.5, PLATE = 0.06, GY = -9.81;
inline constexpr uint32_t HASH = 1u << 16;
inline constexpr double PAIR_MARGIN = 0.03;
inline constexpr double CELL_S = 2 * R + PAIR_MARGIN;
inline constexpr double GPU_OMEGA = 1.5;
inline constexpr double BED_CELL = 0.2;
/// tan(34°) as V8 computes it, and the share of an over-steep step that slides per pass.
inline const double REPOSE = std::bit_cast<double>(uint64_t(0x3fe59592e296c626ull));
inline constexpr double SLIDE = 0.22, POUR_CAP = 0.25, UNDER_FLOOR = 0.7;
inline constexpr double BG = 8;
inline constexpr int BGN = 70;
inline constexpr double REST_TOL = 5e-4, REST_TOL_ROT = 2e-4;

/// The browser's rng (src/noise.ts): mulberry32.
class Rng {
public:
    explicit Rng(uint32_t seed) : a_(seed) {}
    double operator()() {
        a_ += 0x6d2b79f5u;
        uint32_t t = a_;
        t = (t ^ (t >> 15)) * (t | 1u);
        t ^= t + (t ^ (t >> 7)) * (t | 61u);
        return double(t ^ (t >> 14)) / 4294967296.0;
    }

private:
    uint32_t a_;
};

GrainParams params();
}  // namespace grain

/// The bucket as a collider for grains: its cross-section measured from the mesh.
class BucketShape {
public:
    double cx = 0, half_w = 0.5;
    double gy0 = 0, gz0 = 0;
    int gw = 0, gh = 0;
    double res = 0.025;
    std::vector<float> dist;
    std::vector<Vec2> hull;
    std::vector<uint8_t> cavity, hull_mask;
    double cavity_volume = 0;
    Vec2 chord_n;
    double chord_d = 0;
    int mouth_edge = 0;
    bool ok = false, open = false;
    double y0 = 0, y1 = 0, z0 = 0, z1 = 0;

    /// From the bucket's triangles (x, y, z per vertex, three vertices a triangle) in its own frame. `covered`: what lies
    /// under a plate reaching over the mouth is in the bucket too (its triangles are then the plain shell, no hinges).
    BucketShape(const std::vector<double>& tris, bool open, bool covered = false);
    double dist_at(double y, double z) const;
    bool in_hull(double y, double z) const;
    bool inside(double y, double z) const;
    double beyond(double y, double z) const { return y * chord_n.x + z * chord_n.y - chord_d; }
    bool over_cavity(double y, double z) const {
        const double b = beyond(y, z) + 0.03;
        return inside(y - chord_n.x * b, z - chord_n.y * b);
    }
    bool free(double x, double y, double z) const;
    bool in_solid(double x, double y, double z) const;
    bool clip(const Vec3& a, const Vec3& b, std::array<double, 2>& out) const;
    void push_clear(Vec3& p) const;
    double push_out(double y, double z, Vec2& out) const;

private:
    bool in_hull_exact(double y, double z) const;
    void build_cavity(const Vec2& e0, const Vec2& e1, bool covered);
};

class GranularSimBase;

/// One machine's bucket, as the grains see it. `world` is its object's world matrix (the browser's
/// obj.matrixWorld): the machine sets it each step before excavating and stepping.
class Bucket {
public:
    BucketShape shape;
    double load = 0, dragged = 0;
    const int id;
    Mat4 world;
    Mat4 m0, m1;
    Vec3 pos0, pos1;
    Quat q0, q1;
    Mat4 mk, mk_prev, inv, ms, inv_now, catch_up;
    Vec3 centre_now, centre, local_centre;
    double radius = 0;
    std::unordered_map<int64_t, double> carved;
    std::array<double, 16> rest_pose{};
    double rest_ver = -1;
    Mat4 steel_inv;
    Vec3 steel_b, steel_a;
    bool steel_ok = false;

    Bucket(const Mat4& world, int id, BucketShape shape);
    bool is_ok() const { return shape.ok; }
    double volume() const { return shape.cavity_volume; }
    Vec3 opening_local() const { return {0, shape.chord_n.x, shape.chord_n.y}; }
    /// hullPoints: the shell's outline at both side plates (bucket frame), for a convex hull collider;
    /// empty when the shape has none.
    std::vector<float> hull_points() const {
        const BucketShape& S = shape;
        if (!S.ok || S.hull.size() < 3) return {};
        const double w = S.half_w + grain::PLATE;
        std::vector<float> out;
        for (double x : {S.cx - w, S.cx + w})
            for (const Vec2& h : S.hull) {
                out.push_back(float(x));
                out.push_back(float(h.x));
                out.push_back(float(h.y));
            }
        return out;
    }
    void steel_frame();
};

/// The load space of a tipping body, in its object's frame: x across, z along (the open tail
/// towards -z), y up from the hinge.
struct BedSpec {
    double half_w, z_tail, z_ramp, z_front, floor_y, lip_y, bottom_y, wall_top, front_top, wall;
};

/// Earth carried in a tipping body: a heap (depth per cell) that keeps to its angle of repose and
/// pours out over the lip or walls as grains.
class Bed {
public:
    const BedSpec spec;
    int nx, nz;
    double cx, cz;
    std::vector<float> h, dh, pour;
    double poured = 0;
    Mat4 world;
    Mat4 m0, m1, mk, mk_prev, inv, ms;
    Vec3 pos0, pos1;
    Quat q0, q1;
    Vec3 centre, local_centre;
    double radius;

    Bed(const Mat4& world, const BedSpec& spec);
    double floor_at(double z) const;
    double depth_at(double x, double z) const;
    double volume() const;
    /// Centre of the heap's mass in the bed's frame (massCentre); false when empty.
    bool mass_centre(Vec3& out) const;
    void deposit(double x, double z, double vol);
    void fill(double vol);
    void relax(int passes = 2);
    void outlet(int k, double r, Vec3& pos, Vec3& dir) const;
};

/// A clod left on the ground where a grain merged into it (drawn by the renderer).
struct ClodEvent {
    double x, z, scale;
    int tint;
};

template <class Terrain>
class GranularSim {
public:
    GranularSim(Terrain& terrain, std::unique_ptr<GrainBackend> backend);

    uint32_t count() const { return n_; }
    /// Every grain's fate, counted (for the correctness suite; changes nothing): grains in play are always
    /// added - baked - bedded.
    struct Tally { uint64_t added = 0, baked = 0, bedded = 0; };
    const Tally& tally() const { return tally_; }
    /// Most grains in play at once.
    uint32_t limit = grain::MAX;
    double excavated = 0;
    /// Told of the native soil each cut takes out: where (by volume), how much, how widely it spreads.
    std::function<void(double, double, double, double, double)> on_native_cut;
    /// Clods made since the last take (the renderer takes them).
    std::vector<ClodEvent> clods;

    Bucket& attach_bucket(const Mat4& world, const std::vector<double>& tris, bool open = false, bool covered = false);
    Bed& attach_bed(const Mat4& world, const BedSpec& spec);
    Bucket& bucket(size_t k) { return *buckets_[k]; }
    Bed& bed(size_t k) { return *beds_[k]; }

    /// The buckets and beds taken as standing still where they are now (a saved game's machines put in their places:
    /// moved there by a step, their tools would sweep the grains on the way).
    void resync();
    /// A saved game's grain: as spill, up to the limit itself.
    bool restore(double x, double y, double z, double vx, double vy, double vz) {
        if (n_ >= limit) return false;
        add(x, y, z, vx, vy, vz);
        return true;
    }
    bool spill(double x, double y, double z, double vx, double vy, double vz);
    struct Cut { double cut = 0, pushed = 0, native = 0; };
    Cut excavate(Bucket& bk, bool commit = true);
    bool bucket_touches(Bucket& bk, double x, double z, double r, double y0, double y1);
    void prefill(Bucket& bk, double volume);
    void step(double dt);

    double volume() const;
    double carry() const { return carry_; }
    /// Grain arrays (3 floats a grain for x and v): read only.
    const std::vector<float>& positions() const { return x_; }
    const std::vector<float>& velocities() const { return v_; }
    const std::vector<float>& still() const { return still_; }
    const std::vector<float>& age() const { return age_; }
    const std::vector<uint8_t>& in_bucket() const { return in_b_; }
    const std::vector<float>& rotations() const { return rot_; }
    const std::vector<float>& sizes() const { return size_; }
    const std::vector<uint8_t>& tints() const { return tint_; }
    double lag_time() const { return lag_t_; }
    GrainBackend& backend() { return *gpu_; }

private:
    uint32_t add(double x, double y, double z, double vx, double vy, double vz);
    void shove_aside(Bucket& bk, double wx, double wz, double vol, const Mat4& M, const Mat4& inv, const Vec3& b);
    void bake_oldest(double k);
    bool under_steel(uint32_t i);
    uint32_t hash(int ix, int iy, int iz) const;
    void insert(uint32_t i);
    void build_grid();
    bool occupied(double x, double y, double z) const;
    void pack_shapes();
    void write_pose(std::vector<float>& D, size_t o, const Mat4& mk, const Mat4& mk_prev, const Mat4& inv, const Vec3& c, double r);
    bool gpu_step(double dt, int sub);
    void snap_poses();
    void apply_snapshot(const Snapshot& s);
    void pour_bed(Bed& bed, double dt);
    void bucket_grid();
    void settle(double dt);
    void leave_bucket(uint32_t i, Bucket& bk);
    bool into_bed(uint32_t i, double dt);
    void bake(uint32_t i);
    void remove_at(uint32_t i);

    Terrain& t_;
    std::unique_ptr<GrainBackend> gpu_;
    uint32_t n_ = 0;
    Tally tally_;
    std::vector<float> x_, p_, v_, still_, scores_, age_, rot_, size_;
    std::vector<uint8_t> in_b_, shield_, tint_;
    grain::Rng r_{29};
    std::vector<int32_t> head_, next_, cell_;
    std::vector<std::unique_ptr<Bucket>> buckets_;
    std::vector<std::unique_ptr<Bed>> beds_;
    std::array<double, 2> span_{}, steel_span_{};
    double carry_ = 0;
    std::vector<double> ops_;
    struct Sent { int64_t seq; std::vector<float> ops; };
    std::vector<Sent> sent_;
    bool shapes_dirty_ = true;
    std::vector<float> step_data_;
    bool fresh_ = true;
    double owed_ = 0;
    struct Pose { int64_t seq; std::vector<float> m; double clock; };
    std::vector<Pose> poses_;
    double lag_t_ = 0, clock_ = 0, step_dt_ = 1.0 / 60;
    int64_t snap_seq_ = 0;
    std::vector<std::array<double, 2>> shape_off_;
    std::vector<std::vector<Bucket*>> bgrid_;
    std::vector<int> bgrid_used_;
};

}  // namespace sim
