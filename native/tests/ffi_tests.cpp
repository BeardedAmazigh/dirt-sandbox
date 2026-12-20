// Tests of the C++ ↔ Rust boundary (dirt_ffi): ABI, errors, panics, threads, views, and that the
// native libraries compute what the browser game computes, using reference data recorded from the
// browser's own code (tests/reference/make_reference.ts): Rapier 0.21 and the TypeScript grain solver.
// Portable: runs on Windows and Linux. Usage: dirt_ffi_tests <data dir>
#include "ffi/dirt.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <numbers>
#include <string>
#include <thread>
#include <vector>

namespace {
int failures = 0, checks = 0;
std::string data_dir;
#define CHECK(c, ...)                                                                                    \
    do {                                                                                                 \
        ++checks;                                                                                        \
        if (!(c)) {                                                                                      \
            ++failures;                                                                                  \
            std::printf("  FAIL %s:%d: %s %s\n", __FILE__, __LINE__, #c, std::format("" __VA_ARGS__).c_str()); \
        }                                                                                                \
    } while (0)
template <class T>
T must(dirt::Result<T> r, const char* what) {
    if (!r) {
        std::printf("  FATAL %s: %s (%s)\n", what, r.error().message.c_str(), dirt::status_name(r.error().status));
        std::exit(2);
    }
    if constexpr (!std::is_void_v<T>) return std::move(*r);
}
#define MUST(e) must(e, #e)

struct Reader {
    std::vector<float> v;
    size_t at = 0;
    explicit Reader(const std::string& name) {
        std::ifstream f(std::filesystem::path(data_dir) / name, std::ios::binary);
        if (!f) { std::printf("  FATAL cannot read %s/%s\n", data_dir.c_str(), name.c_str()); std::exit(2); }
        f.seekg(0, std::ios::end);
        v.resize(size_t(f.tellg()) / 4);
        f.seekg(0);
        f.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * 4));
    }
    float f() { return v.at(at++); }
    uint32_t u() { return uint32_t(f()); }
    void into(float* out, size_t n) { std::copy_n(v.begin() + ptrdiff_t(at), n, out); at += n; }
    bool done() const { return at == v.size(); }
};
bool same_bits(float a, float b) { return std::bit_cast<uint32_t>(a) == std::bit_cast<uint32_t>(b) || (std::isnan(a) && std::isnan(b)); }

const DirtBodyDesc kDynamic{DIRT_BODY_DYNAMIC, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};

// ---------------------------------------------------------------- the boundary itself

void test_abi() {
    CHECK(dirt::check_abi().has_value());
    CHECK(dirt::versions().find("rapier3d 0.36.0") != std::string_view::npos, "{}", dirt::versions());
}

void test_errors() {
    // Null and out-of-range arguments come back as statuses with a message, never as a crash.
    CHECK(dirt_physics_new(nullptr, 1 / 60.f, nullptr) == DIRT_ERR_NULL);
    CHECK(dirt::last_error(DIRT_ERR_NULL).message.size() > 0);
    auto bad_dt = dirt::Physics::create({0, -9.81f, 0}, 0.f);
    CHECK(!bad_dt && bad_dt.error().status == DIRT_ERR_INVALID, "{}", bad_dt ? "" : bad_dt.error().message);
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    DirtBodyDesc d = kDynamic;
    d.kind = 7;  // not a body kind: must be refused, not read as a Rust enum
    CHECK(!w.add_body(d) && dirt::last_error(DIRT_ERR_INVALID).message.find("kind") != std::string::npos);
    d = kDynamic;
    d.rotation[3] = 2;  // not a unit quaternion
    CHECK(!w.add_body(d));
    d = kDynamic;
    d.position[1] = NAN;
    CHECK(!w.add_body(d));
    auto b = MUST(w.add_body(kDynamic));
    DirtColliderDesc c{DIRT_SHAPE_BALL, {-1, 0, 0}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, 0, 0, 0, 0, nullptr, 0, 0};
    CHECK(!w.add_collider(b, c));  // negative radius
    c.half[0] = 0.5f;
    CHECK(!w.add_collider(0xdeadbeefull, c) && dirt::last_error(DIRT_ERR_NOT_FOUND).status == DIRT_ERR_NOT_FOUND);
    MUST(w.add_collider(b, c));
    MUST(w.remove_body(b));
    float pose[7];
    auto r = w.read_poses(std::span(&b, 1), pose);  // a removed body's handle names nothing
    CHECK(!r && r.error().status == DIRT_ERR_NOT_FOUND);
    auto b2 = MUST(w.add_body(kDynamic));
    CHECK(b2 != b, "a new body must not reuse a removed body's handle");
    CHECK(dirt_slab_view(nullptr, DIRT_SLAB_X, nullptr, nullptr) == DIRT_ERR_NULL);
    // Errors are per thread: another thread's error does not overwrite this one.
    DirtPhysics* none = nullptr;
    CHECK(dirt_physics_new(nullptr, 1, &none) == DIRT_ERR_NULL && none == nullptr);
    std::thread([] { const float g[3] = {0, 0, 0}; DirtPhysics* p = nullptr; dirt_physics_new(g, -1, &p); }).join();
    CHECK(dirt::last_error(DIRT_ERR_NULL).message.find("gravity") != std::string::npos);
}

void test_vehicle_calls() {
    // ABI 4: what a wheeled machine needs (chassis.ts): a hull with a given mass, massless tyre
    // cylinders in their own groups, rays that skip the machine itself and pass a groups filter,
    // impulses at points, colliders moved on their body, a collider's mass changed.
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    DirtColliderDesc ground{DIRT_SHAPE_CUBOID, {20, 0.5f, 20}, {0, -0.5f, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, 0, 0, 0, 0, nullptr, 0, 0};
    ground.has_groups = 1;
    ground.groups = (1u << 16) | 0xffff;  // terrain
    DirtBodyDesc fixed = kDynamic;
    fixed.kind = DIRT_BODY_FIXED;
    auto g = MUST(w.add_body(fixed));
    auto gc = MUST(w.add_collider(g, ground));
    DirtBodyDesc car = kDynamic;
    car.position[1] = 2;
    car.can_sleep = 0;
    auto b = MUST(w.add_body(car));
    const float hull[] = {-1, 0, -2, 1, 0, -2, -1, 0, 2, 1, 0, 2, -1, 1, -2, 1, 1, -2, -1, 1, 2, 1, 1, 2};
    DirtColliderDesc h{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.35f, 0, DIRT_MASS_GIVEN, 2300, 1,
                       (2u << 16) | 0x4f, hull, 8, 0};
    MUST(w.add_collider(b, h));
    h.npoints = 2;  // two points make no hull
    CHECK(!w.add_collider(b, h));
    h.npoints = 8;
    h.mass_mode = 5;
    CHECK(!w.add_collider(b, h));
    DirtColliderDesc tyre{DIRT_SHAPE_CYLINDER, {0.15f, 0.35f, 0}, {0.8f, 0, 1.5f}, {0, 0, 0.70710677f, 0.70710677f}, 0, 0.8f, 0, 0, 0, 0, 0, nullptr, 0, 0};
    tyre.has_groups = 1;
    tyre.groups = (2u << 16) | (8 | 2);
    auto tc = MUST(w.add_collider(b, tyre));
    const float t2[3] = {0.7f, 0, 1.4f}, q0[4] = {0, 0, 0, 0}, q1[4] = {0, 0.3826834f, 0, 0.9238795f};
    MUST(w.set_collider_local(tc, t2, q0));  // a zero quaternion is ignored
    MUST(w.set_collider_local(tc, nullptr, q1));
    CHECK(!w.set_collider_local(0xdeadbeefull, t2, nullptr));
    MUST(w.step());  // colliders join the query tree in a step (as in the browser)
    // Down from 5 m over the car: unfiltered, it hits the car's roof (at y 3); excluding the car, the
    // ground (5 m); filtered to props only, nothing.
    const float rays[] = {0, 5, 0, 0, -1, 0, 10, 0, 5, 0, 0, -1, 0, 10, 0, 5, 0, 0, -1, 0, 10};
    float toi[3];
    DirtCollider hit[3];
    MUST(w.cast_rays_filtered(std::span(rays, 7), true, std::nullopt, DIRT_NONE, std::span(toi, 1), std::span(hit, 1)));
    CHECK(std::abs(toi[0] - 2) < 0.01f && hit[0] != gc, "{}", toi[0]);
    MUST(w.cast_rays_filtered(rays, true, (2u << 16) | (1 | 8 | 64), b, toi, hit));
    CHECK(std::abs(toi[0] - 5) < 1e-4f && hit[0] == gc, "{}", toi[0]);
    MUST(w.cast_rays_filtered(std::span(rays, 7), true, (2u << 16) | 8, DIRT_NONE, std::span(toi, 1)));
    CHECK(toi[0] == -1.0f);
    // An impulse of 2300 N·s up through the centre lifts the 2.3 t car at 1 m/s; the tyre adds nothing.
    const float imp[6] = {0, 2300, 0, 0, 2.5f, 0};
    float v0[6], v[6];
    MUST(w.read_velocities(std::span(&b, 1), v0));
    MUST(w.apply_impulses(std::span(&b, 1), imp, true));
    MUST(w.read_velocities(std::span(&b, 1), v));
    CHECK(std::abs(v[1] - v0[1] - 1) < 1e-3f && std::abs(v[0]) < 1e-6f, "vy {} -> {}", v0[1], v[1]);
    MUST(w.set_collider_mass(tc, 2300));  // now the car weighs twice as much
    MUST(w.step());
    MUST(w.apply_impulses(std::span(&b, 1), imp, true));
    float v2[6];
    MUST(w.read_velocities(std::span(&b, 1), v2));
    CHECK(std::abs((v2[1] - v[1] + 9.81f / 60) - 0.5f) < 0.02f, "after doubling the mass: {} -> {}", v[1], v2[1]);
    CHECK(!w.set_collider_mass(tc, NAN));
    // Mass properties: the hull's 2.3 t plus the tyre's 2.3 t, the centre of mass between them.
    const auto mp = MUST(w.read_mass_props(b));
    CHECK(std::abs(mp[0] - 4600) < 0.01f && mp[2] > 0 && mp[2] < 0.5f, "mass {} com y {}", mp[0], mp[2]);
    CHECK(mp[4] > 0 && mp[5] > 0 && mp[6] > 0);
    CHECK(!w.read_mass_props(0xdeadbeefull));
    // ABI 6: velocities set as given (setLinvel, setAngvel), read back to the bit; NaN and unknown bodies refused.
    const float sv[6] = {0.25f, -1.5f, 3.0f, 0.125f, -0.5f, 0.75f};
    MUST(w.set_velocities(std::span(&b, 1), sv, true));
    float rv[6];
    MUST(w.read_velocities(std::span(&b, 1), rv));
    CHECK(std::memcmp(sv, rv, sizeof sv) == 0, "set {} read {}", sv[1], rv[1]);
    const float bad_v[6] = {NAN, 0, 0, 0, 0, 0};
    CHECK(!w.set_velocities(std::span(&b, 1), bad_v, true));
    const DirtBody nob = 0xdeadbeefull;
    CHECK(!w.set_velocities(std::span(&nob, 1), sv, true));
    CHECK(!w.set_velocities(std::span(&b, 1), std::span(sv, 5), true));
    // ABI 7: velocity at a point (linvel + angvel × (p − world com)) and the inverse mass and inertia.
    float com[3];
    MUST(w.read_world_com(std::span(&b, 1), com));
    const float pts[6] = {com[0], com[1], com[2], com[0] + 1, com[1], com[2]};
    float pv[6];
    MUST(w.velocity_at_points(b, pts, pv));
    CHECK(std::memcmp(pv, sv, 3 * sizeof(float)) == 0, "at the com {} {} {}", pv[0], pv[1], pv[2]);
    // angvel × (1, 0, 0) = (0, az, -ay): (0, 0.75, 0.5)
    CHECK(std::abs(pv[3] - 0.25f) < 1e-6f && std::abs(pv[4] - (-1.5f + 0.75f)) < 1e-5f && std::abs(pv[5] - (3.0f + 0.5f)) < 1e-5f,
          "one metre along x {} {} {}", pv[3], pv[4], pv[5]);
    CHECK(!w.velocity_at_points(nob, pts, pv));
    const float nan_p[3] = {NAN, 0, 0};
    CHECK(!w.velocity_at_points(b, nan_p, pv));
    float ii[7];
    MUST(w.read_inv_inertia(std::span(&b, 1), ii));
    CHECK(std::abs(ii[0] - 1 / 4600.f) < 1e-9f && ii[1] > 0 && ii[4] > 0 && ii[6] > 0, "inv mass {} m11 {}", ii[0], ii[1]);
    CHECK(!w.read_inv_inertia(std::span(&nob, 1), ii));
    CHECK(!w.read_inv_inertia(std::span(&b, 1), std::span(ii, 6)));
}

void test_tool_calls() {
    // ABI 5: what a digging machine needs (excavator.ts, machineContact.ts): capsule and round cuboid
    // colliders, a kinematic bucket moved to its next pose, the centre of mass in the world, and shapes
    // tested against the other machines with their contacts.
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    DirtBodyDesc dyn{DIRT_BODY_DYNAMIC, {0, 1, 0}, {0, 0, 0, 1}, {0.5f, 0, 0}, {0, 0.2f, 0}, 0, 0, 0, 0};
    auto m = MUST(w.add_body(dyn));
    DirtColliderDesc cap{DIRT_SHAPE_CAPSULE, {1, 0.3f, 0}, {0, 0, 0}, {0.70710677f, 0, 0, 0.70710677f}, 1, 0.05f, 0, DIRT_MASS_GIVEN, 4000, 1,
                         (2u << 16) | 0x5f, nullptr, 0, 0};
    const auto cc = MUST(w.add_collider(m, cap));
    DirtColliderDesc rc{DIRT_SHAPE_ROUND_CUBOID, {0.8f, 0.18f, 1.2f}, {2, 0.25f, 0}, {0, 0, 0, 1}, 1, 0.3f, 0, DIRT_MASS_GIVEN, 4000, 1,
                        (2u << 16) | 0x5f, nullptr, 0, 0.1f};
    MUST(w.add_collider(m, rc));
    rc.border = -1;
    CHECK(!w.add_collider(m, rc));
    float com[3];
    MUST(w.step());  // mass properties are worked out in a step
    MUST(w.read_world_com(std::span(&m, 1), com));
    CHECK(std::abs(com[0] - 1) < 0.02f, "com x {}", com[0]);  // half way to the round cuboid, the two weigh the same
    CHECK(!w.read_world_com(std::span(&m, 1), std::span(com, 2)));
    // A kinematic body follows its next pose in a step.
    DirtBodyDesc kin{DIRT_BODY_KINEMATIC_POSITION, {0, 5, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 0};
    auto k = MUST(w.add_body(kin));
    const float next[7] = {1, 5, 0, 0, 0, 0, 2};  // a rotation of length 2: normalised to the identity
    MUST(w.set_next_kinematic(std::span(&k, 1), next));
    MUST(w.step());
    float pose[7];
    MUST(w.read_poses(std::span(&k, 1), pose));
    CHECK(pose[0] == 1 && pose[6] == 1, "{} {}", pose[0], pose[6]);
    CHECK(!w.set_next_kinematic(std::span(&k, 1), std::span(next, 6)));
    // A ball dipped 0.1 m into the capsule (along z, radius 0.3, centre 1 m up): one hit, overlapping,
    // normal out of the capsule (up), the body's state with it. The body itself is left out as `own`,
    // and a groups filter that misses vehicles finds nothing.
    MUST(w.read_poses(std::span(&m, 1), pose));
    DirtQueryShape ball{DIRT_QUERY_BALL, {0.2f, 0}, DIRT_NONE, {pose[0], pose[1] + 0.4f, pose[2]}, {0, 0, 0, 1}};
    auto hits = MUST(w.shape_contacts(ball, (2u << 16) | 2, {}));
    CHECK(hits.size() == 1, "{} hits", hits.size());
    if (hits.size() == 1) {
        const auto& h = hits[0];
        CHECK(h.collider == cc && h.body == m && h.distance < -0.05f && h.distance > -0.15f, "distance {}", h.distance);
        CHECK(h.normal[1] > 0.9f && std::abs(h.mass - 8000) < 0.1f && std::abs(h.linvel[0] - 0.5f) < 0.05f, "n {} mass {}", h.normal[1], h.mass);
    }
    CHECK(MUST(w.shape_contacts(ball, (2u << 16) | 2, std::span(&m, 1))).empty());
    CHECK(MUST(w.shape_contacts(ball, (2u << 16) | 8, {})).empty());
    // A capsule query, and a collider's own shape (a hull, read back as a convex mesh) on the kinematic body.
    DirtQueryShape stick{DIRT_QUERY_CAPSULE, {0.5f, 0.1f}, DIRT_NONE, {pose[0], pose[1] + 0.35f, pose[2]}, {0, 0, 0, 1}};
    CHECK(MUST(w.shape_contacts(stick, (2u << 16) | 2, {})).size() == 1);
    const float hull[] = {-0.2f, -0.2f, -0.2f, 0.2f, -0.2f, -0.2f, -0.2f, 0.2f, -0.2f, 0.2f, 0.2f, -0.2f, -0.2f, -0.2f, 0.2f, 0.2f, -0.2f, 0.2f, -0.2f, 0.2f, 0.2f, 0.2f, 0.2f, 0.2f};
    DirtColliderDesc hk{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, 0, 0, 1, (16u << 16) | 0x2c, hull, 8, 0};
    const auto kc = MUST(w.add_collider(k, hk));
    DirtQueryShape own{DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, kc, {pose[0], pose[1] + 0.45f, pose[2]}, {0, 0, 0, 1}};
    hits = MUST(w.shape_contacts(own, (2u << 16) | 2, {}));
    CHECK(hits.size() == 1 && hits[0].distance < 0, "{} hits", hits.size());
    own.collider = 0xdeadbeefull;
    CHECK(!w.shape_contacts(own, (2u << 16) | 2, {}));
    own.rotation[3] = 3;  // not a unit quaternion
    own.collider = kc;
    CHECK(!w.shape_contacts(own, (2u << 16) | 2, {}));
}

void test_panic() {
    // A panic inside Rust is caught at the boundary; the object refuses further work; others carry on.
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    auto other = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    CHECK(dirt_debug_panic(w.raw()) == DIRT_ERR_PANIC);
    CHECK(dirt::last_error(DIRT_ERR_PANIC).message.find("dirt_debug_panic") != std::string::npos);
    CHECK(dirt_physics_step(w.raw()) == DIRT_ERR_POISONED);
    CHECK(other.step().has_value());
}  // the poisoned world is still freed by its destructor

void test_views() {
    // A view is the slab's own memory: what C++ writes there, the solver sees, with no copy.
    DirtSlabParams p{0.08, 0.19, -9.81, 0.85, 0.55, 0.9, 6, 2, 0.5, 0.998, 0.06, 0.7, 64, 65, 0.25, 8};
    auto s = MUST(dirt::Slab::create(p));
    MUST(s.ensure(10));
    auto x1 = MUST(s.view(DIRT_SLAB_X));
    auto x2 = MUST(s.view(DIRT_SLAB_X));
    CHECK(x1.data() == x2.data() && x1.size() >= 40);
    MUST(s.resize(DIRT_SLAB_H, 65 * 65));
    auto h = MUST(s.view(DIRT_SLAB_H));
    std::fill(h.begin(), h.end(), 1.0f);
    x1 = MUST(s.view(DIRT_SLAB_X));
    x1[1] = 3.0f;  // one grain at y = 3
    MUST(s.set_counts({1, 0, 0, 0, 0, 0, 0}));
    for (int k = 0; k < 120; k++) MUST(s.substep(1 / 120.0, 0, 4, 0.03));
    auto x = MUST(s.view(DIRT_SLAB_X));
    CHECK(std::abs(x[1] - 1.08f) < 0.01f, "the grain fell from y 3 and rests on the ground at 1.08: {}", x[1]);
    auto too_many = s.set_counts({100'000'000, 0, 0, 0, 0, 0, 0});
    CHECK(!too_many && too_many.error().status == DIRT_ERR_INVALID);
    CHECK(!s.resize(DIRT_SLAB_X, 4));
    CHECK(!s.view(DirtSlabField(9)));
}

// ---------------------------------------------------------------- the same results as the browser

struct RapierScene {
    dirt::Physics w;
    std::vector<DirtBody> bodies;
};
RapierScene build_rapier(Reader& r) {
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    const uint32_t nr = r.u(), nc = r.u();
    std::array<float, 3> sc{r.f(), r.f(), r.f()};
    std::vector<float> h((nr + 1) * (nc + 1));
    r.into(h.data(), h.size());
    MUST(w.add_heightfield(nr, nc, h, sc, {0, 0, 0}, 0.9f));
    std::vector<DirtBody> bodies;
    for (uint32_t n = r.u(), i = 0; i < n; i++) {
        const uint32_t box = r.u();
        float half[3], pos[3], q[4], vel[3];
        r.into(half, 3); r.into(pos, 3); r.into(q, 4); r.into(vel, 3);
        const float density = r.f(), friction = r.f(), restitution = r.f();
        DirtBodyDesc d = kDynamic;
        std::copy_n(pos, 3, d.position); std::copy_n(q, 4, d.rotation); std::copy_n(vel, 3, d.linvel);
        auto b = MUST(w.add_body(d));
        DirtColliderDesc c{box ? uint32_t(DIRT_SHAPE_CUBOID) : uint32_t(DIRT_SHAPE_BALL), {half[0], half[1], half[2]}, {0, 0, 0}, {0, 0, 0, 1}, density, friction, restitution, 0, 0, 0, 0, nullptr, 0, 0};
        MUST(w.add_collider(b, c));
        bodies.push_back(b);
    }
    return {std::move(w), std::move(bodies)};
}

void test_rapier_matches_browser() {
    Reader r("rapier_ref.f32");
    auto [w, bodies] = build_rapier(r);
    const uint32_t snaps = r.u(), every = r.u();
    std::vector<float> got(bodies.size() * 7), want(bodies.size() * 7);
    size_t differing = 0;
    double worst = 0;
    std::string first;
    for (uint32_t s = 0; s < snaps; s++) {
        for (uint32_t k = 0; k < every; k++) MUST(w.step());
        MUST(w.read_poses(bodies, got));
        r.into(want.data(), want.size());
        for (size_t i = 0; i < got.size(); i++) {
            if (!same_bits(got[i], want[i])) {
                if (!differing++) first = std::format("step {} body {} value {}: native {} browser {}", (s + 1) * every, i / 7, i % 7, got[i], want[i]);
                worst = std::max(worst, double(std::abs(got[i] - want[i])));
            }
        }
    }
    std::printf("  Rapier native vs browser: %u steps, %zu bodies, %zu of %zu pose values differ (largest %.3g)%s%s\n",
                snaps * every, bodies.size(), differing, size_t(snaps) * got.size(), worst, differing ? "; first: " : "", first.c_str());
    CHECK(differing == 0, "native Rapier must compute the browser's poses bit for bit");
    // Rays, in one batched call.
    const uint32_t nr = r.u();
    std::vector<float> rays(nr * 6), want_toi(nr), toi(nr);
    for (uint32_t k = 0; k < nr; k++) { r.into(&rays[k * 6], 6); want_toi[k] = r.f(); }
    MUST(w.cast_rays(rays, 10, toi));
    size_t ray_diff = 0;
    for (uint32_t k = 0; k < nr; k++) ray_diff += !same_bits(toi[k], want_toi[k]);
    std::printf("  Rapier ray casts: %zu of %u differ\n", ray_diff, nr);
    CHECK(ray_diff == 0);
    CHECK(r.done());
}

struct SlabRef {
    DirtSlabParams prm{};
    uint32_t sub = 0, iters = 0, steps = 0, m = 0, g = 0;
    double margin = 0;
    std::vector<float> H, F, X0, V0;
    struct Step { std::vector<float> D; uint32_t bk_off, bed_off, bed_h_off; };
    std::vector<Step> step;
    std::vector<uint32_t> pairs;
    std::vector<float> X, P, V;
};
SlabRef read_slab_ref() {
    Reader r("slab_ref.f32");
    SlabRef s;
    auto& p = s.prm;
    p.r = r.f(); p.cell_s = r.f(); p.gy = r.f(); p.mu_s = r.f(); p.mu_k = r.f(); p.mu_g = r.f(); p.v_max = r.f(); p.v_fresh = r.f();
    p.dv_max = r.f(); p.damp = r.f(); p.plate = r.f(); p.under_floor = r.f(); p.t_n = r.f(); p.t_v = r.u(); p.t_cell = r.f(); p.t_half = r.f();
    // The file holds f32: the browser's parameters are these decimals as f64. Restore them exactly.
    p = {0.08, 0.19, -9.81, 0.85, 0.55, 0.9, 6, 2, 0.5, 0.998, 0.06, 0.7, p.t_n, p.t_v, p.t_cell, p.t_half};
    s.sub = r.u(); r.f(); s.iters = r.u(); s.margin = 0.03; r.f(); s.steps = r.u(); s.m = r.u(); s.g = r.u();
    const size_t n = s.m + s.g;
    s.H.resize(size_t(p.t_v) * p.t_v); r.into(s.H.data(), s.H.size());
    s.F.resize(r.u()); r.into(s.F.data(), s.F.size());
    s.X0.resize(n * 4); r.into(s.X0.data(), n * 4);
    s.V0.resize(n * 4); r.into(s.V0.data(), n * 4);
    for (uint32_t k = 0; k < s.steps; k++) {
        SlabRef::Step st;
        st.D.resize(r.u()); st.bk_off = r.u(); st.bed_off = r.u(); st.bed_h_off = r.u();
        r.into(st.D.data(), st.D.size());
        s.step.push_back(std::move(st));
    }
    s.pairs.resize(r.u()); for (auto& x : s.pairs) x = r.u();
    for (auto* a : {&s.X, &s.P, &s.V}) { a->resize(n * 4); r.into(a->data(), n * 4); }
    CHECK(r.done());
    return s;
}

/// Runs the browser's scene on a native slab (whole map, or ground tiles) and compares bit for bit.
void run_slab(const SlabRef& ref, bool tiles) {
    auto s = MUST(dirt::Slab::create(ref.prm));
    const uint32_t n = ref.m + ref.g, tv = ref.prm.t_v;
    if (tiles) {
        const uint32_t tn = (uint32_t(ref.prm.t_n) + 63) / 64;
        for (uint32_t tz = 0; tz < tn; tz++)
            for (uint32_t tx = 0; tx < tn; tx++) {
                auto t = MUST(s.tile(tz * tn + tx));
                for (uint32_t lz = 0; lz < 65; lz++)
                    for (uint32_t lx = 0; lx < 65; lx++) {
                        const uint32_t x = std::min(tv - 1, tx * 64 + lx), z = std::min(tv - 1, tz * 64 + lz);
                        t[lz * 65 + lx] = ref.H[size_t(z) * tv + x];
                    }
            }
    } else {
        MUST(s.resize(DIRT_SLAB_H, ref.H.size()));
        std::ranges::copy(ref.H, MUST(s.view(DIRT_SLAB_H)).begin());
    }
    MUST(s.resize(DIRT_SLAB_F, ref.F.size()));
    std::ranges::copy(ref.F, MUST(s.view(DIRT_SLAB_F)).begin());
    MUST(s.ensure(n));
    std::ranges::copy(ref.X0, MUST(s.view(DIRT_SLAB_X)).begin());
    std::ranges::copy(ref.V0, MUST(s.view(DIRT_SLAB_V)).begin());
    const double h = 1.0 / 60 / ref.sub;  // as the browser computes it
    size_t pass = 0, pair_diff = 0;
    for (const auto& st : ref.step) {
        MUST(s.resize(DIRT_SLAB_D, st.D.size()));
        std::ranges::copy(st.D, MUST(s.view(DIRT_SLAB_D)).begin());
        MUST(s.set_counts({ref.m, ref.g, 1, 1, st.bk_off, st.bed_off, st.bed_h_off}));
        for (uint32_t k = 0; k < ref.sub; k++) {
            MUST(s.predict(h));
            MUST(s.build_hash());
            pair_diff += MUST(s.gather(ref.margin)) != ref.pairs[pass++];
            for (uint32_t it = 0; it < ref.iters; it++) { MUST(s.contacts()); MUST(s.boundary(k)); }
            MUST(s.finish(h));
        }
    }
    size_t diff = 0;
    std::string first;
    const char* names[] = {"X", "P", "V"};
    const std::vector<float>* want[] = {&ref.X, &ref.P, &ref.V};
    for (int a = 0; a < 3; a++) {
        auto got = MUST(s.view(DirtSlabField(DIRT_SLAB_X + a)));
        for (size_t i = 0; i < size_t(n) * 4; i++)
            if (!same_bits(got[i], (*want[a])[i]) && !diff++) first = std::format("{}[{}] native {} browser {}", names[a], i, got[i], (*want[a])[i]);
    }
    auto gs = MUST(s.ground_stats());
    std::printf("  grain solver native (%s) vs browser TypeScript: %u grains, %zu substeps, %zu values differ, %zu pair counts differ, %u ground misses%s%s\n",
                tiles ? "ground tiles" : "whole map", n, pass, diff, pair_diff, gs[0], diff ? "; first: " : "", first.c_str());
    CHECK(diff == 0 && pair_diff == 0 && gs[0] == 0);
}
void test_slab_matches_browser() { auto ref = read_slab_ref(); run_slab(ref, false); run_slab(ref, true); }

void test_coordinator() {
    // Grains added through the coordinator's edits, planned into one slab, solved, gathered back:
    // the copy of every grain must equal a slab solved directly from the same grains.
    auto ref = read_slab_ref();
    const uint32_t n = ref.m;  // own grains only
    auto c = MUST(dirt::Coordinator::create(ref.prm.r, ref.prm.v_max, ref.prm.dv_max));
    const uint32_t recs = 0, ops_off = recs;
    MUST(c.resize_d(ops_off + size_t(n) * 12));
    auto D = MUST(c.view_f(DIRT_COORD_D));
    for (uint32_t i = 0; i < n; i++) {
        float* o = &D[ops_off + i * 12];
        std::fill_n(o, 12, 0.f);
        o[0] = 1; o[1] = float(i);  // OP_ADD grain i
        std::copy_n(&ref.X0[i * 4], 3, o + 4);
        std::copy_n(&ref.V0[i * 4], 3, o + 8);
    }
    DirtStep step{n, 1.0 / 120, 1, 0, 0, 0, n, ops_off};
    const uint32_t T = MUST(c.plan(step, 1));
    CHECK(T == 1, "{} slabs", T);
    auto plan = MUST(c.plan_view());
    CHECK(plan.size() >= 3 && plan[0] == 1 && uint32_t(plan[1]) == n && plan[2] == 0);
    auto via = MUST(dirt::Slab::create(ref.prm));
    MUST(via.resize(DIRT_SLAB_H, ref.H.size()));
    std::ranges::copy(ref.H, MUST(via.view(DIRT_SLAB_H)).begin());
    MUST(c.load_slab(via, 0, n, 0));
    auto direct = MUST(dirt::Slab::create(ref.prm));
    MUST(direct.resize(DIRT_SLAB_H, ref.H.size()));
    std::ranges::copy(ref.H, MUST(direct.view(DIRT_SLAB_H)).begin());
    MUST(direct.ensure(n));
    {
        auto x = MUST(direct.view(DIRT_SLAB_X)), v = MUST(direct.view(DIRT_SLAB_V));
        for (uint32_t i = 0; i < n; i++) {
            std::copy_n(&ref.X0[i * 4], 3, &x[i * 4]); x[i * 4 + 3] = 0;  // OP_ADD starts age at 0
            std::copy_n(&ref.V0[i * 4], 3, &v[i * 4]); v[i * 4 + 3] = 0;
        }
    }
    for (auto* s : {&via, &direct}) {
        MUST(s->set_counts({n, 0, 0, 0, 0, 0, 0}));
        for (int k = 0; k < 60; k++) MUST(s->substep(1.0 / 120, 0, 4, 0.03));
    }
    MUST(c.take_slab(via, 0));
    auto mx = MUST(c.view_f(DIRT_COORD_MX));
    auto dx = MUST(direct.view(DIRT_SLAB_X));
    size_t diff = 0;
    for (size_t i = 0; i < size_t(n) * 4; i++) diff += !same_bits(mx[i], dx[i]);
    std::printf("  coordinator: %u grains added by edits, planned, solved, gathered: %zu values differ from a direct solve\n", n, diff);
    CHECK(diff == 0);
    // Several threads: the plan cuts the grains into slabs, each with its own grains and ghosts.
    const uint32_t T4 = MUST(c.plan({n, 1.0 / 120, 1, 0, 0, 0, 0, 0}, 4));
    auto p4 = MUST(c.plan_view());
    CHECK(T4 >= 1 && uint32_t(p4[0]) == T4);
}

void test_threads() {
    // Objects share nothing: four worlds stepped on four threads at once give the same poses as one
    // world stepped alone.
    auto run = [] {
        Reader r("rapier_ref.f32");
        auto [w, bodies] = build_rapier(r);
        for (int k = 0; k < 120; k++) MUST(w.step());
        std::vector<float> p(bodies.size() * 7);
        MUST(w.read_poses(bodies, p));
        return p;
    };
    const auto alone = run();
    std::vector<std::vector<float>> got(4);
    {
        std::vector<std::jthread> ts;
        for (int t = 0; t < 4; t++) ts.emplace_back([&, t] { got[t] = run(); });
    }
    for (auto& g : got) CHECK(std::ranges::equal(g, alone, same_bits));
}
}  // namespace

void test_joint_calls() {
    // ABI 8: what the cranes and the transporter need (crane.ts, recovery.ts, transporter.ts): a hook block on
    // a rope joint, a load slung from it on a ball joint, a generic joint, bodies put in place, and the dynamic
    // bodies a ball meets with the point on each nearest its centre.
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    DirtBodyDesc fixed{DIRT_BODY_FIXED, {0, 10, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 0};
    const auto head = MUST(w.add_body(fixed));
    DirtBodyDesc dyn{DIRT_BODY_DYNAMIC, {0, 9, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0.15f, 1.5f, 0, 0};
    const auto hook = MUST(w.add_body(dyn));
    DirtColliderDesc ball{DIRT_SHAPE_BALL, {0.2f, 0, 0}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.6f, 0, DIRT_MASS_GIVEN, 320, 0, 0, nullptr, 0, 0};
    MUST(w.add_collider(hook, ball));
    DirtJointDesc rope{0, {0, 0, 0}, {0, 0.2f, 0}, {0, 0, 0}, 3.0f, 0, 0};
    auto j = MUST(w.add_joint(rope, head, hook, true));
    for (int i = 0; i < 120; ++i) MUST(w.step());
    float p[7];
    MUST(w.read_poses(std::span(&hook, 1), p));
    // Taut: the anchor on the block (0.2 above its centre) hangs the rope's 3 m under the head.
    CHECK(std::abs(p[1] + 0.2f - 7) < 0.02f && std::abs(p[0]) < 1e-4f, "hook at y {}", p[1]);
    // The winch pays out: the joint made afresh at 5 m; the block falls to it.
    MUST(w.remove_joint(j, true));
    CHECK(!w.remove_joint(j, true));
    rope.length = 5;
    j = MUST(w.add_joint(rope, head, hook, true));
    for (int i = 0; i < 120; ++i) MUST(w.step());
    MUST(w.read_poses(std::span(&hook, 1), p));
    CHECK(std::abs(p[1] + 0.2f - 5) < 0.02f, "paid out to y {}", p[1]);
    // The anchor on the head moves (setAnchor1): the block swings over under it.
    const float a1[3] = {1, 0, 0};
    MUST(w.set_joint_anchors(j, a1));
    for (int i = 0; i < 600; ++i) MUST(w.step());
    MUST(w.read_poses(std::span(&hook, 1), p));
    CHECK(p[0] > 0.5f, "swung towards x 1: {}", p[0]);
    const float nan3[3] = {NAN, 0, 0};
    CHECK(!w.set_joint_anchors(j, nan3));
    CHECK(!w.set_joint_anchors(0xdeadbeefull, a1));
    // A load slung under the block on a ball joint hangs from it.
    DirtBodyDesc ld{DIRT_BODY_DYNAMIC, {p[0], p[1] - 1.0f, p[2]}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 0};
    const auto load = MUST(w.add_body(ld));
    DirtColliderDesc box{DIRT_SHAPE_CUBOID, {0.4f, 0.4f, 0.4f}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN, 1000, 0, 0, nullptr, 0, 0};
    MUST(w.add_collider(load, box));
    MUST(w.step());  // the query sees a body from the step after it was made, as in the browser
    MUST(w.read_poses(std::span(&hook, 1), p));
    float lq[7];
    MUST(w.read_poses(std::span(&load, 1), lq));
    // The dynamic bodies a ball under the block meets: the load, its top face the nearest point; the block skipped.
    const float centre[3] = {p[0], p[1] - 0.45f, p[2]};
    auto hits = MUST(w.ball_bodies(centre, 0.55f, std::span(&hook, 1)));
    CHECK(hits.size() == 1 && hits[0].body == load && std::abs(hits[0].point[1] - (lq[1] + 0.4f)) < 1e-4f && std::abs(hits[0].mass - 1000) < 1e-3f,
          "{} hits", hits.size());
    hits = MUST(w.ball_bodies(centre, 0.55f, {}));
    CHECK(hits.size() == 2, "{} hits with the block", hits.size());
    CHECK(!w.ball_bodies(centre, 0, {}));
    CHECK(!w.ball_bodies(nan3, 0.5f, {}));
    // Slung on a ball joint (here from the fixed head, 5 m along x), the load hangs with its top there.
    const float put[7] = {5, 9.0f, 0, 0, 0, 0, 1};
    MUST(w.set_poses(std::span(&load, 1), put, true));
    DirtJointDesc sling{1, {5, 0, 0}, {0, 0.4f, 0}, {0, 0, 0}, 0, 0, 0};
    MUST(w.add_joint(sling, head, load, true));
    for (int i = 0; i < 240; ++i) MUST(w.step());
    float lp[7];
    MUST(w.read_poses(std::span(&load, 1), lp));
    CHECK(std::abs(lp[0] - 5) < 0.02f && std::abs(lp[1] - 9.6f) < 0.02f && std::abs(lp[2]) < 0.02f, "the load hangs from the head: {} {} {}", lp[0], lp[1], lp[2]);
    // A generic joint holding x and z (the transporter's hitch): the second body keeps its x and z offset.
    DirtBodyDesc t2{DIRT_BODY_DYNAMIC, {3, 2, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 0};
    const auto trailer = MUST(w.add_body(t2));
    MUST(w.add_collider(trailer, box));
    DirtJointDesc hitch{2, {3, -8, 0}, {0, 0, 0}, {1, 0, 0}, 0, 1 | 4, 0};
    MUST(w.add_joint(hitch, head, trailer, true));
    for (int i = 0; i < 60; ++i) MUST(w.step());
    MUST(w.read_poses(std::span(&trailer, 1), lp));
    CHECK(std::abs(lp[0] - 3) < 0.01f && std::abs(lp[2]) < 0.01f && lp[1] < 1.5f, "held in x and z, falls in y: {} {} {}", lp[0], lp[1], lp[2]);
    hitch.axis[0] = 0;
    CHECK(!w.add_joint(hitch, head, trailer, true));
    hitch.axis[0] = 1;
    hitch.locked_axes = 0x40;
    CHECK(!w.add_joint(hitch, head, trailer, true));
    rope.kind = 9;
    CHECK(!w.add_joint(rope, head, hook, true));
    rope.kind = 0;
    CHECK(!w.add_joint(rope, head, 0xdeadbeefull, true));
    // Bodies put in place (setTranslation, setRotation), read back to the bit.
    const float pose[7] = {1.5f, 2.25f, -3.0f, 0, 0.6f, 0, 0.8f};
    MUST(w.set_poses(std::span(&load, 1), pose, true));
    MUST(w.read_poses(std::span(&load, 1), lp));
    CHECK(std::memcmp(pose, lp, sizeof pose) == 0, "set {} read {}", pose[1], lp[1]);
    const float bad_q[7] = {0, 0, 0, 0, 0, 0, 2};
    CHECK(!w.set_poses(std::span(&load, 1), bad_q, true));
    // Waking: a body left alone falls asleep; only_sleeping wakes it, as wakeUp() on anything does.
    DirtBodyDesc rest{DIRT_BODY_DYNAMIC, {40, 0.2f, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 0};
    const auto sleeper = MUST(w.add_body(rest));
    DirtColliderDesc slab{DIRT_SHAPE_CUBOID, {0.5f, 0.2f, 0.5f}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.6f, 0, DIRT_MASS_GIVEN, 100, 0, 0, nullptr, 0, 0};
    MUST(w.add_collider(sleeper, slab));
    DirtBodyDesc floor{DIRT_BODY_FIXED, {40, -0.5f, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 0};
    const auto ground = MUST(w.add_body(floor));
    DirtColliderDesc fl{DIRT_SHAPE_CUBOID, {5, 0.5f, 5}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.6f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
    MUST(w.add_collider(ground, fl));
    for (int i = 0; i < 240; ++i) MUST(w.step());
    MUST(w.wake_up(std::span(&sleeper, 1), true));
    MUST(w.wake_up(std::span(&sleeper, 1), false));
    CHECK(bool(w.wake_up(std::span(&ground, 0), true)), "an empty list is fine");
    const DirtBody gone = 0xdeadbeefull;
    CHECK(!w.wake_up(std::span(&gone, 1), false));
    // What a collider is part of (surfaceVel, onDeck): the slab on its dynamic body, the floor on its fixed one.
    const DirtCollider slab_c = MUST(w.add_collider(sleeper, slab));
    const uint32_t deck_groups = (64u << 16) | 2u;
    MUST(w.set_collider_groups(slab_c, deck_groups));
    DirtColliderInfo info[2]{};
    const DirtCollider both[2] = {slab_c, MUST(w.add_collider(ground, fl))};
    MUST(w.collider_info(both, info));
    CHECK(info[0].body == sleeper && info[0].dynamic == 1 && info[0].groups == deck_groups, "slab {} {} {}", info[0].body, info[0].dynamic, info[0].groups);
    CHECK(info[1].body == ground && info[1].dynamic == 0, "floor {} {}", info[1].body, info[1].dynamic);
    const DirtCollider no_c = 0xdeadbeefull;
    CHECK(!w.collider_info(std::span(&no_c, 1), std::span(info, 1)));
    // A torque impulse spins a body up about its axis at once (body.applyTorqueImpulse), as the walker's legs use it.
    const float tq[3] = {0, 50, 0};
    float s0[6], sv[6];
    MUST(w.read_velocities(std::span(&sleeper, 1), s0));
    MUST(w.apply_torque_impulses(std::span(&sleeper, 1), tq, true));
    MUST(w.read_velocities(std::span(&sleeper, 1), sv));
    CHECK(sv[4] - s0[4] > 1 && std::fabs(sv[3] - s0[3]) < 1e-4f && std::fabs(sv[5] - s0[5]) < 1e-4f, "spin {} {} {}", sv[3] - s0[3], sv[4] - s0[4], sv[5] - s0[5]);
    const float nan_t[3] = {0, NAN, 0};
    CHECK(!w.apply_torque_impulses(std::span(&sleeper, 1), nan_t, true));
    CHECK(!w.apply_torque_impulses(std::span(&gone, 1), tq, true));
}

void test_prop_calls() {
    // ABI 8: what the boulders need (scenery.ts Boulders, the machines' propReaction): bodies put to sleep and
    // read asleep, moved without turning, and the solver contacts of a collider's contact pairs.
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    DirtBodyDesc fixed{DIRT_BODY_FIXED, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
    const auto ground = MUST(w.add_body(fixed));
    DirtColliderDesc slab{DIRT_SHAPE_CUBOID, {10, 0.5f, 10}, {0, -0.5f, 0}, {0, 0, 0, 1}, 1, 0.6f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
    const auto gc = MUST(w.add_collider(ground, slab));
    DirtBodyDesc dyn{DIRT_BODY_DYNAMIC, {0, 2, 0}, {0, 0.38268343f, 0, 0.92387953f}, {0, 0, 0}, {0, 0, 0}, 0.1f, 0.25f, 0, 1};
    const auto rock = MUST(w.add_body(dyn));
    DirtColliderDesc box{DIRT_SHAPE_CUBOID, {0.5f, 0.5f, 0.5f}, {0, 0, 0}, {0, 0, 0, 1}, 2600, 0.6f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
    const auto rc = MUST(w.add_collider(rock, box));
    // Asleep in mid-air, it stays put however long the world runs.
    MUST(w.sleep(std::span(&rock, 1)));
    uint8_t asleep = 0;
    MUST(w.read_sleeping(std::span(&rock, 1), std::span(&asleep, 1)));
    CHECK(asleep == 1);
    for (int i = 0; i < 30; ++i) MUST(w.step());
    float p[7];
    MUST(w.read_poses(std::span(&rock, 1), p));
    CHECK(p[1] == 2.0f && asleep == 1, "slept at y {}", p[1]);
    // Moved (and woken): the translation changes, the rotation does not.
    const float t[3] = {1, 1.2f, 0};
    MUST(w.set_translations(std::span(&rock, 1), t, true));
    float q[7];
    MUST(w.read_poses(std::span(&rock, 1), q));
    MUST(w.read_sleeping(std::span(&rock, 1), std::span(&asleep, 1)));
    CHECK(q[0] == 1 && q[1] == 1.2f && std::memcmp(p + 3, q + 3, 4 * sizeof(float)) == 0 && asleep == 0);
    const float nan_t[3] = {0, NAN, 0};
    CHECK(!w.set_translations(std::span(&rock, 1), nan_t, true));
    // Resting on the ground: the contacts hold its weight, along normals from the box down into the ground.
    for (int i = 0; i < 90; ++i) MUST(w.step());
    std::vector<DirtContactPoint> cs;
    MUST(w.contacts_with(rc, cs));
    double jy = 0;
    bool down = true, on_top = true;
    for (const auto& c : cs) {
        CHECK(c.other == gc);
        const float sgn = c.flipped ? -1.f : 1.f;
        down = down && c.normal[1] * sgn < -0.99f;
        on_top = on_top && std::fabs(c.point[1]) < 0.05f;
        jy += c.impulse;
    }
    const double weight = 2600.0 * 9.81 / 60;  // 1 m³ of rock, one step
    CHECK(!cs.empty() && down && on_top && std::fabs(jy - weight) < weight * 0.05, "{} contacts, impulse {} (weight {})", cs.size(), jy, weight);
    // The ground's side of the same pairs: the same contacts, the normal the other way round.
    std::vector<DirtContactPoint> gs;
    MUST(w.contacts_with(gc, gs));
    CHECK(gs.size() == cs.size() && !gs.empty() && gs[0].other == rc && gs[0].flipped != cs[0].flipped);
    CHECK(!w.contacts_with(0xdeadbeefull, cs));
    const DirtBody gone = 0xdeadbeefull;
    CHECK(!w.sleep(std::span(&gone, 1)));
    CHECK(!w.read_sleeping(std::span(&gone, 1), std::span(&asleep, 1)));
}

void test_sensor_calls() {
    // ABI 8: what the props need (props.ts): a breakable's sensor, the bodies inside it, a pair asked by name.
    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    DirtBodyDesc fixed{DIRT_BODY_FIXED, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
    const auto stand = MUST(w.add_body(fixed));
    DirtColliderDesc box{DIRT_SHAPE_CUBOID, {1, 1, 1}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
    const auto sensor = MUST(w.add_collider(stand, box));
    MUST(w.set_sensor(sensor, true));
    DirtBodyDesc dyn{DIRT_BODY_DYNAMIC, {0, 3, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
    const auto faller = MUST(w.add_body(dyn));
    DirtColliderDesc ball{DIRT_SHAPE_BALL, {0.3f, 0, 0}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
    const auto fc = MUST(w.add_collider(faller, ball));
    bool inside = false, named = false;
    for (int i = 0; i < 90; ++i) {
        MUST(w.step());
        std::vector<DirtCollider> in;
        MUST(w.intersections_with(sensor, in));
        if (std::find(in.begin(), in.end(), fc) != in.end()) inside = true;
        if (MUST(w.intersection_pair(sensor, fc))) named = true;
    }
    float p[7];
    MUST(w.read_poses(std::span(&faller, 1), p));
    // A sensor is passed through: the ball falls through the box, and is seen inside it on the way.
    CHECK(inside && named, "inside {} named {}", inside, named);
    CHECK(p[1] < -1.5f, "the ball stopped at y {}", p[1]);
    CHECK(!w.intersections_with(DIRT_NONE - 1, *std::make_unique<std::vector<DirtCollider>>()), "a missing collider was accepted");
}

void test_tree_calls() {
    // ABI 8: what the forest needs (trees.ts): trunks a machine smashes through when it comes fast and heavy
    // enough, logs a falling tree's crasher passes through, cones, and the pairs a log reads its loads from.
    auto run = [](double work, bool pass) {
        auto w = MUST(dirt::Physics::create({0, 0, 0}, 1 / 60.f));
        DirtBodyDesc fixed{DIRT_BODY_FIXED, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        const auto stand = MUST(w.add_body(fixed));
        DirtColliderDesc cyl{DIRT_SHAPE_CYLINDER, {2, 0.3f, 0}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.8f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
        const auto trunk = MUST(w.add_collider(stand, cyl));
        MUST(w.set_active_hooks(trunk, DIRT_HOOK_FILTER_CONTACT_PAIRS));
        MUST(w.tree_trunks(std::span(&trunk, 1), std::span(&work, 1)));
        DirtBodyDesc dyn{DIRT_BODY_DYNAMIC, {-2, 0, 0}, {0, 0, 0, 1}, {5, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        const auto mover = MUST(w.add_body(dyn));
        DirtColliderDesc box{DIRT_SHAPE_CUBOID, {0.5f, 0.5f, 0.5f}, {0, 0, 0}, {0, 0, 0, 1}, 1000, 0.6f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
        const auto mc = MUST(w.add_collider(mover, box));
        if (pass) MUST(w.tree_passing(trunk, mover));
        std::vector<uint64_t> smashed, all;
        bool paired = false, touched = false;
        for (int i = 0; i < 60; ++i) {
            float v[6];
            MUST(w.read_velocities(std::span(&mover, 1), v));
            const double m[3] = {v[0], v[2], 1000};
            MUST(w.tree_motion(std::span(&mover, 1), m));
            MUST(w.step());
            MUST(w.tree_take_smashed(smashed));
            all.insert(all.end(), smashed.begin(), smashed.end());
            std::vector<DirtCollider> pairs;
            MUST(w.pairs_with(trunk, pairs));
            if (std::find(pairs.begin(), pairs.end(), mc) != pairs.end()) paired = true;
            std::vector<DirtPairContact> cs;
            MUST(w.contact_pair(mc, trunk, cs));
            for (const auto& c : cs) touched = touched || (c.is_contact && c.is_solver);
        }
        float p[7];
        MUST(w.read_poses(std::span(&mover, 1), p));
        // A removed collider's pair stays in the narrow phase until the next step; the browser skips it.
        MUST(w.remove_body(mover));
        std::vector<DirtCollider> after;
        MUST(w.pairs_with(trunk, after));
        CHECK(paired && touched, "paired {} touched {}", paired, touched);
        CHECK(after.empty(), "{} pairs left with a removed collider", after.size());
        struct R { float x; std::vector<uint64_t> smashed; DirtCollider trunk; DirtBody mover; };
        return R{p[0], all, trunk, mover};
    };
    // 0.5 * 1000 kg * (5 m/s)² = 12500 J: through a trunk that takes 1000 J, stopped by one that takes 1e9.
    const auto soft = run(1000, false);
    CHECK(soft.x > 2, "smashed through to x {}", soft.x);
    CHECK(soft.smashed.size() >= 2 && soft.smashed[0] == soft.trunk && soft.smashed[1] == soft.mover, "{} smashed values", soft.smashed.size());
    const auto hard = run(1e9, false);
    CHECK(hard.x < -0.7f && hard.smashed.empty(), "stopped at x {}, {} smashed", hard.x, hard.smashed.size());
    const auto passing = run(1e9, true);
    CHECK(passing.x > 2 && passing.smashed.empty(), "passed to x {}, {} smashed", passing.x, passing.smashed.size());

    auto w = MUST(dirt::Physics::create({0, -9.81f, 0}, 1 / 60.f));
    DirtBodyDesc dyn{DIRT_BODY_DYNAMIC, {0, 5, 0}, {0, 0, 0, 1}, {3, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
    const auto b = MUST(w.add_body(dyn));
    // A cone of half height 1 and radius 0.5: π r² h / 3 of it.
    DirtColliderDesc cone{DIRT_SHAPE_CONE, {1, 0.5f, 0}, {0, 0, 0}, {0, 0, 0, 1}, 100, 0.7f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
    const auto cc = MUST(w.add_collider(b, cone));
    DirtColliderDesc ball{DIRT_SHAPE_BALL, {0.2f, 0, 0}, {0, 1, 0}, {0, 0, 0, 1}, 100, 0.7f, 0, DIRT_MASS_FROM_DENSITY, 0, 0, 0, nullptr, 0, 0};
    const auto bc = MUST(w.add_collider(b, ball));
    const auto mp = MUST(w.read_mass_props(b));
    const double cone_m = 100 * std::numbers::pi * 0.25 * 2 / 3, ball_m = 100 * 4.0 / 3 * std::numbers::pi * 0.008;
    CHECK(std::fabs(mp[0] - (cone_m + ball_m)) < 0.01 * cone_m, "mass {} (cone {} ball {})", mp[0], cone_m, ball_m);
    std::vector<DirtCollider> cs;
    MUST(w.body_colliders(b, cs));
    CHECK(cs.size() == 2 && cs[0] == cc && cs[1] == bc);
    DirtBodyDesc fixed{DIRT_BODY_FIXED, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
    const auto f = MUST(w.add_body(fixed));
    const DirtBody both[2] = {b, f};
    uint8_t kinds[2] = {9, 9};
    MUST(w.read_body_kinds(both, kinds));
    CHECK(kinds[0] == 0 && kinds[1] == 1, "kinds {} {}", kinds[0], kinds[1]);
    // Damped hard, the sideways speed dies away.
    MUST(w.set_damping(b, 5, 3));
    for (int i = 0; i < 30; ++i) MUST(w.step());
    float v[6];
    MUST(w.read_velocities(std::span(&b, 1), v));
    CHECK(v[0] > 0 && v[0] < 3 * 0.15f, "vx {}", v[0]);
    const DirtBody gone = 0xdeadbeefull;
    CHECK(!w.set_damping(gone, 1, 1));
    CHECK(!w.body_colliders(gone, cs));
    CHECK(!w.read_body_kinds(std::span(&gone, 1), std::span(kinds, 1)));
    CHECK(!w.pairs_with(0xdeadbeefull, cs));
    CHECK(!w.set_active_hooks(0xdeadbeefull, DIRT_HOOK_FILTER_CONTACT_PAIRS));
}

int main(int argc, char** argv) {
    data_dir = argc > 1 ? argv[1] : "tests/data";
    std::printf("dirt_ffi tests: %s\n", std::string(dirt::versions()).c_str());
    const std::pair<const char*, void (*)()> tests[] = {
        {"abi", test_abi}, {"errors", test_errors}, {"panic", test_panic}, {"vehicle calls", test_vehicle_calls}, {"tool calls", test_tool_calls}, {"joint calls", test_joint_calls}, {"prop calls", test_prop_calls}, {"tree calls", test_tree_calls}, {"sensor calls", test_sensor_calls}, {"views", test_views},
        {"rapier matches browser", test_rapier_matches_browser}, {"grain solver matches browser", test_slab_matches_browser},
        {"coordinator", test_coordinator}, {"threads", test_threads},
    };
    for (auto& [name, f] : tests) {
        const int before = failures;
        std::printf("[%s]\n", name);
        f();
        std::printf("  %s\n", failures == before ? "ok" : "FAILED");
    }
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
