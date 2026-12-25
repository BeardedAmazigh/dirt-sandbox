#include "dirt.hpp"

#include <format>

namespace dirt {
using detail::ok;

const char* status_name(DirtStatus s) {
    switch (s) {
        case DIRT_OK: return "ok";
        case DIRT_ERR_NULL: return "null pointer";
        case DIRT_ERR_INVALID: return "invalid argument";
        case DIRT_ERR_NOT_FOUND: return "not found";
        case DIRT_ERR_PANIC: return "panic";
        case DIRT_ERR_POISONED: return "poisoned";
    }
    return "unknown status";
}

Error last_error(DirtStatus s) {
    Error e{s, {}};
    const size_t n = dirt_last_error(nullptr, 0);
    e.message.resize(n);
    if (n) dirt_last_error(e.message.data(), n + 1);  // writes n bytes and a NUL into the string's buffer
    return e;
}

Result<> check_abi() {
    if (dirt_abi_version() != DIRT_FFI_ABI_VERSION)
        return std::unexpected(Error{DIRT_ERR_INVALID, std::format("library ABI {} but header ABI {}", dirt_abi_version(), DIRT_FFI_ABI_VERSION)});
    return {};
}
std::string_view versions() { return dirt_versions(); }

// ---- Physics
Result<Physics> Physics::create(std::array<float, 3> g, float dt) {
    DirtPhysics* w = nullptr;
    if (auto r = ok(dirt_physics_new(g.data(), dt, &w)); !r) return std::unexpected(r.error());
    Physics p;
    p.p_.reset(w);
    return p;
}
Result<> Physics::step() { return ok(dirt_physics_step(raw())); }
Result<DirtBody> Physics::add_body(const DirtBodyDesc& d) {
    DirtBody b = 0;
    if (auto r = ok(dirt_physics_add_body(raw(), &d, &b)); !r) return std::unexpected(r.error());
    return b;
}
Result<DirtCollider> Physics::add_collider(DirtBody body, const DirtColliderDesc& d) {
    DirtCollider c = 0;
    if (auto r = ok(dirt_physics_add_collider(raw(), body, &d, &c)); !r) return std::unexpected(r.error());
    return c;
}
Result<DirtBody> Physics::add_heightfield(uint32_t nr, uint32_t nc, std::span<const float> h, std::array<float, 3> scale,
                                          std::array<float, 3> pos, float friction) {
    if (h.size() != size_t(nr + 1) * (nc + 1))
        return std::unexpected(Error{DIRT_ERR_INVALID, std::format("{} heights for {} x {} cells", h.size(), nr, nc)});
    DirtBody b = 0;
    if (auto r = ok(dirt_physics_add_heightfield(raw(), nr, nc, h.data(), scale.data(), pos.data(), friction, &b, nullptr)); !r)
        return std::unexpected(r.error());
    return b;
}
Result<DirtCollider> Physics::set_heightfield(DirtBody body, DirtCollider replace, uint32_t nr, uint32_t nc,
                                              std::span<const float> h, std::array<float, 3> scale,
                                              std::array<float, 3> t, float friction, uint32_t groups) {
    if (h.size() != size_t(nr + 1) * (nc + 1))
        return std::unexpected(Error{DIRT_ERR_INVALID, std::format("{} heights for {} x {} cells", h.size(), nr, nc)});
    DirtCollider c = 0;
    if (auto r = ok(dirt_physics_set_heightfield(raw(), body, replace, nr, nc, h.data(), scale.data(), t.data(), friction,
                                                 groups, &c));
        !r)
        return std::unexpected(r.error());
    return c;
}
Result<> Physics::remove_collider(DirtCollider c, bool wake_up) {
    return ok(dirt_physics_remove_collider(raw(), c, wake_up ? 1 : 0));
}
Result<> Physics::set_collider_groups(DirtCollider c, uint32_t groups) {
    return ok(dirt_physics_set_collider_groups(raw(), c, groups));
}
Result<> Physics::remove_body(DirtBody b) { return ok(dirt_physics_remove_body(raw(), b)); }
Result<> Physics::read_poses(std::span<const DirtBody> bodies, std::span<float> out) {
    if (out.size() < bodies.size() * 7) return std::unexpected(Error{DIRT_ERR_INVALID, "out holds fewer than 7 floats per body"});
    return ok(dirt_physics_read_poses(raw(), bodies.data(), bodies.size(), out.data()));
}
Result<> Physics::cast_rays(std::span<const float> rays, float max_toi, std::span<float> toi, std::span<DirtCollider> hit) {
    const size_t n = rays.size() / 6;
    if (rays.size() % 6 || toi.size() < n || (!hit.empty() && hit.size() < n))
        return std::unexpected(Error{DIRT_ERR_INVALID, "rays must be 6 floats each, with an output per ray"});
    return ok(dirt_physics_cast_rays(raw(), rays.data(), n, max_toi, toi.data(), hit.empty() ? nullptr : hit.data()));
}
Result<> Physics::cast_rays_filtered(std::span<const float> rays, bool solid, std::optional<uint32_t> groups,
                                     DirtBody exclude, std::span<float> toi, std::span<DirtCollider> hit) {
    const size_t n = rays.size() / 7;
    if (rays.size() % 7 || toi.size() < n || (!hit.empty() && hit.size() < n))
        return std::unexpected(Error{DIRT_ERR_INVALID, "rays must be 7 floats each, with an output per ray"});
    return ok(dirt_physics_cast_rays_filtered(raw(), rays.data(), n, solid ? 1 : 0, groups ? 1 : 0, groups.value_or(0),
                                              exclude, toi.data(), hit.empty() ? nullptr : hit.data()));
}
Result<> Physics::set_collider_local(DirtCollider c, const float* t, const float* q) {
    return ok(dirt_physics_set_collider_local(raw(), c, t, q));
}
Result<> Physics::set_collider_mass(DirtCollider c, float mass) { return ok(dirt_physics_set_collider_mass(raw(), c, mass)); }
Result<> Physics::read_velocities(std::span<const DirtBody> bodies, std::span<float> out) {
    if (out.size() < bodies.size() * 6) return std::unexpected(Error{DIRT_ERR_INVALID, "out holds fewer than 6 floats per body"});
    return ok(dirt_physics_read_velocities(raw(), bodies.data(), bodies.size(), out.data()));
}
Result<std::array<float, 11>> Physics::read_mass_props(DirtBody body) {
    std::array<float, 11> out{};
    if (auto r = ok(dirt_physics_read_mass_props(raw(), body, out.data())); !r) return std::unexpected(r.error());
    return out;
}
Result<> Physics::apply_impulses(std::span<const DirtBody> bodies, std::span<const float> data, bool wake) {
    if (data.size() != bodies.size() * 6) return std::unexpected(Error{DIRT_ERR_INVALID, "6 floats per impulse"});
    return ok(dirt_physics_apply_impulses(raw(), bodies.data(), data.data(), bodies.size(), wake ? 1 : 0));
}
Result<> Physics::apply_torque_impulses(std::span<const DirtBody> bodies, std::span<const float> data, bool wake) {
    if (data.size() < bodies.size() * 3) return std::unexpected(Error{DIRT_ERR_INVALID, "apply_torque_impulses: data too short"});
    return ok(dirt_physics_apply_torque_impulses(raw(), bodies.data(), data.data(), bodies.size(), wake ? 1 : 0));
}
Result<> Physics::set_velocities(std::span<const DirtBody> bodies, std::span<const float> data, bool wake) {
    if (data.size() != bodies.size() * 6) return std::unexpected(Error{DIRT_ERR_INVALID, "6 floats per body"});
    return ok(dirt_physics_set_velocities(raw(), bodies.data(), data.data(), bodies.size(), wake ? 1 : 0));
}
Result<> Physics::set_next_kinematic(std::span<const DirtBody> bodies, std::span<const float> data) {
    if (data.size() != bodies.size() * 7) return std::unexpected(Error{DIRT_ERR_INVALID, "7 floats per body"});
    return ok(dirt_physics_set_next_kinematic(raw(), bodies.data(), data.data(), bodies.size()));
}
Result<> Physics::read_world_com(std::span<const DirtBody> bodies, std::span<float> out) {
    if (out.size() < bodies.size() * 3) return std::unexpected(Error{DIRT_ERR_INVALID, "out holds 3 floats per body"});
    return ok(dirt_physics_read_world_com(raw(), bodies.data(), bodies.size(), out.data()));
}
Result<> Physics::velocity_at_points(DirtBody body, std::span<const float> points, std::span<float> out) {
    if (points.size() % 3 != 0 || out.size() < points.size()) return std::unexpected(Error{DIRT_ERR_INVALID, "3 floats per point"});
    return ok(dirt_physics_velocity_at_points(raw(), body, points.data(), points.size() / 3, out.data()));
}
Result<> Physics::read_inv_inertia(std::span<const DirtBody> bodies, std::span<float> out) {
    if (out.size() < bodies.size() * 7) return std::unexpected(Error{DIRT_ERR_INVALID, "out holds 7 floats per body"});
    return ok(dirt_physics_read_inv_inertia(raw(), bodies.data(), bodies.size(), out.data()));
}
Result<std::vector<DirtShapeHit>> Physics::shape_contacts(const DirtQueryShape& shape, uint32_t groups, std::span<const DirtBody> own) {
    std::vector<DirtShapeHit> hits(8);
    for (;;) {
        size_t n = 0;
        if (auto r = ok(dirt_physics_shape_contacts(raw(), &shape, groups, own.data(), own.size(), hits.data(), hits.size(), &n)); !r)
            return std::unexpected(r.error());
        if (n <= hits.size()) {
            hits.resize(n);
            return hits;
        }
        hits.resize(n);  // more than fitted: ask again with room for all (nothing changed in between)
    }
}
Result<DirtJoint> Physics::add_joint(const DirtJointDesc& d, DirtBody body1, DirtBody body2, bool wake) {
    DirtJoint j = 0;
    if (auto r = ok(dirt_physics_add_joint(raw(), &d, body1, body2, wake ? 1 : 0, &j)); !r) return std::unexpected(r.error());
    return j;
}
Result<> Physics::remove_joint(DirtJoint joint, bool wake) { return ok(dirt_physics_remove_joint(raw(), joint, wake ? 1 : 0)); }
Result<> Physics::set_joint_anchors(DirtJoint joint, const float* anchor1, const float* anchor2) {
    return ok(dirt_physics_set_joint_anchors(raw(), joint, anchor1, anchor2));
}
Result<> Physics::cast_rays_heavy(std::span<const float> rays, bool solid, uint32_t groups, DirtBody exclude, double min_mass, std::span<float> toi,
                                  std::span<DirtCollider> hit) {
    const size_t n = rays.size() / 7;
    if (toi.size() < n || (!hit.empty() && hit.size() < n)) return std::unexpected(Error{DIRT_ERR_INVALID, "cast_rays_heavy: outputs too small"});
    return ok(dirt_physics_cast_rays_heavy(raw(), rays.data(), n, solid ? 1 : 0, groups, exclude, min_mass, toi.data(), hit.empty() ? nullptr : hit.data()));
}

Result<> Physics::collider_info(std::span<const DirtCollider> colliders, std::span<DirtColliderInfo> out) {
    if (out.size() < colliders.size()) return std::unexpected(Error{DIRT_ERR_INVALID, "collider_info: out too small"});
    return ok(dirt_physics_collider_info(raw(), colliders.data(), colliders.size(), out.data()));
}

Result<> Physics::set_translations(std::span<const DirtBody> bodies, std::span<const float> data, bool wake) {
    if (data.size() < bodies.size() * 3) return std::unexpected(Error{DIRT_ERR_INVALID, "3 floats per body"});
    return ok(dirt_physics_set_translations(raw(), bodies.data(), data.data(), bodies.size(), wake ? 1 : 0));
}

Result<> Physics::sleep(std::span<const DirtBody> bodies) {
    return ok(dirt_physics_sleep(raw(), bodies.data(), bodies.size()));
}

Result<> Physics::read_sleeping(std::span<const DirtBody> bodies, std::span<uint8_t> out) {
    if (out.size() < bodies.size()) return std::unexpected(Error{DIRT_ERR_INVALID, "read_sleeping: out too small"});
    return ok(dirt_physics_read_sleeping(raw(), bodies.data(), bodies.size(), out.data()));
}

Result<> Physics::contacts_with(DirtCollider c, std::vector<DirtContactPoint>& out) {
    if (out.size() < 8) out.resize(8);
    for (;;) {
        size_t n = 0;
        if (auto r = ok(dirt_physics_contacts_with(raw(), c, out.data(), out.size(), &n)); !r) return r;
        if (n <= out.size()) { out.resize(n); return {}; }
        out.resize(n);
    }
}

Result<> Physics::set_active_hooks(DirtCollider c, uint32_t flags) { return ok(dirt_physics_set_active_hooks(raw(), c, flags)); }

Result<> Physics::tree_trunks(std::span<const DirtCollider> colliders, std::span<const double> work) {
    if (work.size() < colliders.size()) return std::unexpected(Error{DIRT_ERR_INVALID, "tree_trunks: one work per collider"});
    return ok(dirt_physics_tree_trunks(raw(), colliders.data(), work.data(), colliders.size()));
}

Result<> Physics::tree_motion(std::span<const DirtBody> bodies, std::span<const double> data) {
    if (data.size() < bodies.size() * 3) return std::unexpected(Error{DIRT_ERR_INVALID, "tree_motion: 3 values per body"});
    return ok(dirt_physics_tree_motion(raw(), bodies.data(), data.data(), bodies.size()));
}

Result<> Physics::tree_passing(DirtCollider c, DirtBody body) { return ok(dirt_physics_tree_passing(raw(), c, body)); }

Result<> Physics::tree_take_smashed(std::vector<uint64_t>& out) {
    if (out.size() < 16) out.resize(16);
    for (;;) {
        size_t n = 0;
        if (auto r = ok(dirt_physics_tree_take_smashed(raw(), out.data(), out.size() / 2, &n)); !r) return r;
        if (n * 2 <= out.size()) { out.resize(n * 2); return {}; }
        out.resize(n * 2);
    }
}

namespace {
template <class T, class F>
Result<> grow_read(std::vector<T>& out, F&& call) {
    if (out.size() < 8) out.resize(8);
    for (;;) {
        size_t n = 0;
        if (auto r = call(out.data(), out.size(), &n); !r) return r;
        if (n <= out.size()) { out.resize(n); return {}; }
        out.resize(n);
    }
}
}  // namespace

Result<> Physics::pairs_with(DirtCollider c, std::vector<DirtCollider>& out) {
    return grow_read(out, [&](DirtCollider* d, size_t cap, size_t* n) { return ok(dirt_physics_pairs_with(raw(), c, d, cap, n)); });
}

Result<> Physics::contact_pair(DirtCollider c1, DirtCollider c2, std::vector<DirtPairContact>& out) {
    return grow_read(out, [&](DirtPairContact* d, size_t cap, size_t* n) { return ok(dirt_physics_contact_pair(raw(), c1, c2, d, cap, n)); });
}

Result<> Physics::body_colliders(DirtBody b, std::vector<DirtCollider>& out) {
    return grow_read(out, [&](DirtCollider* d, size_t cap, size_t* n) { return ok(dirt_physics_body_colliders(raw(), b, d, cap, n)); });
}

Result<> Physics::lowest_points(std::span<const DirtCollider> colliders, std::span<float> out) {
    if (out.size() < colliders.size() * 3) return std::unexpected(Error{DIRT_ERR_INVALID, "lowest_points: out too small"});
    return ok(dirt_physics_lowest_points(raw(), colliders.data(), colliders.size(), out.data()));
}

Result<> Physics::read_body_kinds(std::span<const DirtBody> bodies, std::span<uint8_t> out) {
    if (out.size() < bodies.size()) return std::unexpected(Error{DIRT_ERR_INVALID, "read_body_kinds: out too small"});
    return ok(dirt_physics_read_body_kinds(raw(), bodies.data(), bodies.size(), out.data()));
}

Result<> Physics::set_damping(DirtBody b, float linear, float angular) { return ok(dirt_physics_set_damping(raw(), b, linear, angular)); }
Result<> Physics::set_sensor(DirtCollider c, bool sensor) { return ok(dirt_physics_set_sensor(raw(), c, sensor ? 1 : 0)); }
Result<> Physics::intersections_with(DirtCollider c, std::vector<DirtCollider>& out) {
    return grow_read(out, [&](DirtCollider* d, size_t cap, size_t* n) { return ok(dirt_physics_intersections_with(raw(), c, d, cap, n)); });
}
Result<bool> Physics::intersection_pair(DirtCollider c1, DirtCollider c2) {
    uint8_t r = 0;
    if (auto e = ok(dirt_physics_intersection_pair(raw(), c1, c2, &r)); !e) return std::unexpected(e.error());
    return r != 0;
}

Result<> Physics::wake_up(std::span<const DirtBody> bodies, bool only_sleeping) {
    return ok(dirt_physics_wake_up(raw(), bodies.data(), bodies.size(), only_sleeping ? 1 : 0));
}

Result<> Physics::set_poses(std::span<const DirtBody> bodies, std::span<const float> data, bool wake) {
    if (data.size() < bodies.size() * 7) return std::unexpected(Error{DIRT_ERR_INVALID, "7 floats per body"});
    return ok(dirt_physics_set_poses(raw(), bodies.data(), data.data(), bodies.size(), wake ? 1 : 0));
}
Result<std::vector<DirtBallHit>> Physics::ball_bodies(const float centre[3], float radius, std::span<const DirtBody> skip) {
    std::vector<DirtBallHit> hits(4);
    for (;;) {
        size_t n = 0;
        if (auto r = ok(dirt_physics_ball_bodies(raw(), centre, radius, skip.data(), skip.size(), hits.data(), hits.size(), &n)); !r)
            return std::unexpected(r.error());
        if (n <= hits.size()) {
            hits.resize(n);
            return hits;
        }
        hits.resize(n);
    }
}
Result<PhysicsCounts> Physics::counts() {
    uint32_t c[3] = {};
    if (auto r = ok(dirt_physics_counts(raw(), c)); !r) return std::unexpected(r.error());
    return PhysicsCounts{c[0], c[1], c[2]};
}

// ---- Slab
Result<Slab> Slab::create(const DirtSlabParams& p) {
    DirtSlab* s = nullptr;
    if (auto r = ok(dirt_slab_new(&p, &s)); !r) return std::unexpected(r.error());
    Slab out;
    out.p_.reset(s);
    return out;
}
Result<> Slab::ensure(uint32_t n) { return ok(dirt_slab_ensure(raw(), n)); }
Result<> Slab::resize(DirtSlabField f, size_t len) { return ok(dirt_slab_resize(raw(), f, len)); }
Result<std::span<float>> Slab::view(DirtSlabField f) {
    float* p = nullptr;
    size_t n = 0;
    if (auto r = ok(dirt_slab_view(raw(), f, &p, &n)); !r) return std::unexpected(r.error());
    return std::span<float>(p, n);
}
Result<> Slab::set_counts(const DirtSlabCounts& c) { return ok(dirt_slab_set_counts(raw(), &c)); }
Result<> Slab::predict(double h) { return ok(dirt_slab_predict(raw(), h)); }
Result<> Slab::build_hash() { return ok(dirt_slab_build_hash(raw())); }
Result<uint32_t> Slab::gather(double margin) {
    uint32_t n = 0;
    if (auto r = ok(dirt_slab_gather(raw(), margin, &n)); !r) return std::unexpected(r.error());
    return n;
}
Result<> Slab::contacts() { return ok(dirt_slab_contacts(raw())); }
Result<> Slab::boundary(uint32_t sub) { return ok(dirt_slab_boundary(raw(), sub)); }
Result<> Slab::finish(double h) { return ok(dirt_slab_finish(raw(), h)); }
Result<> Slab::substep(double h, uint32_t sub, uint32_t iters, double margin) { return ok(dirt_slab_substep(raw(), h, sub, iters, margin)); }
Result<std::span<float>> Slab::tile(uint32_t k) {
    float* p = nullptr;
    if (auto r = ok(dirt_slab_tile(raw(), k, &p)); !r) return std::unexpected(r.error());
    return std::span<float>(p, 65 * 65);
}
Result<> Slab::drop_tile(uint32_t k) { return ok(dirt_slab_tile_drop(raw(), k)); }
Result<std::array<uint32_t, 2>> Slab::ground_stats() {
    std::array<uint32_t, 2> a{};
    if (auto r = ok(dirt_slab_ground_stats(raw(), &a[0], &a[1])); !r) return std::unexpected(r.error());
    return a;
}

// ---- Coordinator
Result<Coordinator> Coordinator::create(double r, double v_max, double dv_max) {
    DirtCoordinator* c = nullptr;
    if (auto e = ok(dirt_coord_new(r, v_max, dv_max, &c)); !e) return std::unexpected(e.error());
    Coordinator out;
    out.p_.reset(c);
    return out;
}
Result<> Coordinator::resize_d(size_t len) { return ok(dirt_coord_resize_d(raw(), len)); }
Result<std::span<float>> Coordinator::view_f(DirtCoordField f) {
    if (f == DIRT_COORD_PLAN) return std::unexpected(Error{DIRT_ERR_INVALID, "the plan is i32: use plan_view"});
    void* p = nullptr;
    size_t n = 0;
    if (auto r = ok(dirt_coord_view(raw(), f, &p, &n)); !r) return std::unexpected(r.error());
    return std::span<float>(static_cast<float*>(p), n);
}
Result<std::span<const int32_t>> Coordinator::plan_view() {
    void* p = nullptr;
    size_t n = 0;
    if (auto r = ok(dirt_coord_view(raw(), DIRT_COORD_PLAN, &p, &n)); !r) return std::unexpected(r.error());
    return std::span<const int32_t>(static_cast<const int32_t*>(p), n);
}
Result<uint32_t> Coordinator::plan(const DirtStep& s, uint32_t threads) {
    uint32_t t = 0;
    if (auto r = ok(dirt_coord_plan(raw(), &s, threads, &t)); !r) return std::unexpected(r.error());
    return t;
}
Result<size_t> Coordinator::state_at(uint32_t k) {
    size_t at = 0;
    if (auto r = ok(dirt_coord_state_at(raw(), k, &at)); !r) return std::unexpected(r.error());
    return at;
}
Result<> Coordinator::load_slab(Slab& s, uint32_t k, uint32_t m, uint32_t g) { return ok(dirt_coord_load_slab(raw(), s.raw(), k, m, g)); }
Result<> Coordinator::take_slab(Slab& s, uint32_t k) { return ok(dirt_coord_take_slab(raw(), s.raw(), k)); }

}  // namespace dirt
