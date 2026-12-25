// C++ side of the boundary with the Rust libraries (engine/dirt_ffi/include/dirt_ffi.h).
//
// Each Rust object is held by a move-only RAII class; its destructor calls the library's *_free.
// Every call returns dirt::Result<T> (std::expected): the error carries the library's status and
// message. Views (Slab::view, Coordinator::view) are std::span into Rust memory: no copy, valid
// until the next call that can resize that array (see the header). Objects are not thread-safe:
// one thread at a time per object; different objects on different threads is fine.
#pragma once
#include <dirt_ffi.h>

#include <array>
#include <cstdint>
#include <expected>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace dirt {

struct Error {
    DirtStatus status = DIRT_OK;
    std::string message;
};
template <class T = void>
using Result = std::expected<T, Error>;

/// The calling thread's last error from the library, with its status.
Error last_error(DirtStatus s);
/// Checks the library was built for this header (call once at startup).
Result<> check_abi();
std::string_view versions();
const char* status_name(DirtStatus s);

namespace detail {
template <class T, void (*Free)(T*)>
struct Deleter { void operator()(T* p) const noexcept { Free(p); } };
inline Result<> ok(DirtStatus s) { if (s == DIRT_OK) return {}; return std::unexpected(last_error(s)); }
}  // namespace detail

struct PhysicsCounts { uint32_t bodies = 0, colliders = 0, awake = 0; };

/// A Rapier world, as the browser game makes it (`new RAPIER.World(g)`, fixed timestep).
class Physics {
public:
    static Result<Physics> create(std::array<float, 3> gravity, float dt);
    Result<> step();
    Result<DirtBody> add_body(const DirtBodyDesc& d);
    Result<DirtCollider> add_collider(DirtBody body, const DirtColliderDesc& d);
    /// A fixed body holding a heightfield tile; heights column-major, (nrows+1)*(ncols+1).
    Result<DirtBody> add_heightfield(uint32_t nrows, uint32_t ncols, std::span<const float> heights,
                                     std::array<float, 3> scale, std::array<float, 3> position, float friction);
    /// Gives an existing body a heightfield collider (a terrain tile), replacing `replace` (removed
    /// without waking anything) unless it is DIRT_NONE. groups packed as groups.ts.
    Result<DirtCollider> set_heightfield(DirtBody body, DirtCollider replace, uint32_t nrows, uint32_t ncols,
                                         std::span<const float> heights, std::array<float, 3> scale,
                                         std::array<float, 3> translation, float friction, uint32_t groups);
    Result<> remove_collider(DirtCollider c, bool wake_up);
    /// Collision groups, packed as groups.ts (memberships << 16 | filter).
    Result<> set_collider_groups(DirtCollider c, uint32_t groups);
    Result<> remove_body(DirtBody b);
    /// Poses of many bodies in one call: 7 floats per body.
    Result<> read_poses(std::span<const DirtBody> bodies, std::span<float> out);
    /// Many rays in one call: 6 floats per ray; toi -1 for no hit.
    Result<> cast_rays(std::span<const float> rays, float max_toi, std::span<float> toi, std::span<DirtCollider> hit = {});
    /// Rays of 7 floats (origin, direction, max toi), filtered as world.castRay(ray, toi, solid,
    /// undefined, groups, undefined, exclude); groups nullopt: all. toi -1 for no hit.
    Result<> cast_rays_filtered(std::span<const float> rays, bool solid, std::optional<uint32_t> groups,
                                DirtBody exclude, std::span<float> toi, std::span<DirtCollider> hit = {});
    /// collider.setTranslationWrtParent / setRotationWrtParent (either may be null).
    Result<> set_collider_local(DirtCollider c, const float* translation, const float* rotation);
    Result<> set_collider_mass(DirtCollider c, float mass);
    /// Velocities of many bodies: 6 floats per body (linear, angular).
    Result<> read_velocities(std::span<const DirtBody> bodies, std::span<float> out);
    /// Mass, local centre of mass, principal inertia and its frame (x, y, z, w): 11 floats.
    Result<std::array<float, 11>> read_mass_props(DirtBody body);
    /// Impulses applied in order: 6 floats each (impulse, world point).
    Result<> apply_impulses(std::span<const DirtBody> bodies, std::span<const float> data, bool wake);
    /// body.applyTorqueImpulse(torque, wake): 3 floats a body. (ABI 8)
    Result<> apply_torque_impulses(std::span<const DirtBody> bodies, std::span<const float> data, bool wake);
    /// setLinvel and setAngvel on each body: 6 floats a body (linear, angular). (ABI 6)
    Result<> set_velocities(std::span<const DirtBody> bodies, std::span<const float> data, bool wake);
    /// body.setNextKinematicTranslation / setNextKinematicRotation: 7 floats each (translation, x, y, z, w).
    Result<> set_next_kinematic(std::span<const DirtBody> bodies, std::span<const float> data);
    /// body.worldCom(): 3 floats per body.
    Result<> read_world_com(std::span<const DirtBody> bodies, std::span<float> out);
    /// body.velocityAtPoint(p) for world points on one body: 3 floats each in and out. (ABI 7)
    Result<> velocity_at_points(DirtBody body, std::span<const float> points, std::span<float> out);
    /// body.invMass() and body.effectiveWorldInvInertia() (m11, m12, m13, m22, m23, m33): 7 floats per body. (ABI 7)
    Result<> read_inv_inertia(std::span<const DirtBody> bodies, std::span<float> out);
    /// world.intersectionsWithShape with ToolPush's filter (dynamic bodies, not `own`), each hit with
    /// its contact (collider.contactShape(shape, pos, rot, 0)) and its body's state; in visiting order.
    /// world.createImpulseJoint(data, body1, body2, wake) with setContactsEnabled. (ABI 8)
    Result<DirtJoint> add_joint(const DirtJointDesc& d, DirtBody body1, DirtBody body2, bool wake = true);
    /// world.removeImpulseJoint(joint, wake). (ABI 8)
    Result<> remove_joint(DirtJoint joint, bool wake = true);
    /// joint.setAnchor1 / setAnchor2 (null leaves one as it is). (ABI 8)
    Result<> set_joint_anchors(DirtJoint joint, const float* anchor1, const float* anchor2 = nullptr);
    /// body.setTranslation and setRotation: 7 floats a body. (ABI 8)
    Result<> set_poses(std::span<const DirtBody> bodies, std::span<const float> data, bool wake = true);
    /// body.wakeUp() on each body; with `only_sleeping`, only on those asleep.
    Result<> wake_up(std::span<const DirtBody> bodies, bool only_sleeping = false);
    /// What each collider is part of: body, whether it is dynamic, collision groups.
    /// body.setTranslation(t, wake) on each body (3 floats each).
    Result<> set_translations(std::span<const DirtBody> bodies, std::span<const float> data, bool wake);
    /// body.sleep() on each body.
    Result<> sleep(std::span<const DirtBody> bodies);
    /// body.isSleeping() of each body.
    Result<> read_sleeping(std::span<const DirtBody> bodies, std::span<uint8_t> out);
    /// The solver contacts of a collider's contact pairs (contactPairsWith, contactPair), into out (grown as needed).
    Result<> contacts_with(DirtCollider c, std::vector<DirtContactPoint>& out);
    Result<> collider_info(std::span<const DirtCollider> colliders, std::span<DirtColliderInfo> out);
    // The trees (ABI 8): see dirt_ffi.h.
    Result<> set_active_hooks(DirtCollider c, uint32_t flags);
    Result<> tree_trunks(std::span<const DirtCollider> colliders, std::span<const double> work);
    Result<> tree_motion(std::span<const DirtBody> bodies, std::span<const double> data);
    Result<> tree_passing(DirtCollider c, DirtBody body);
    Result<> tree_take_smashed(std::vector<uint64_t>& out);
    Result<> pairs_with(DirtCollider c, std::vector<DirtCollider>& out);
    Result<> contact_pair(DirtCollider c1, DirtCollider c2, std::vector<DirtPairContact>& out);
    Result<> body_colliders(DirtBody b, std::vector<DirtCollider>& out);
    /// Each collider's lowest point in the world: 3 floats a collider. (ABI 8)
    Result<> lowest_points(std::span<const DirtCollider> colliders, std::span<float> out);
    Result<> read_body_kinds(std::span<const DirtBody> bodies, std::span<uint8_t> out);
    Result<> set_damping(DirtBody b, float linear, float angular);
    Result<> set_sensor(DirtCollider c, bool sensor);
    Result<> intersections_with(DirtCollider c, std::vector<DirtCollider>& out);
    Result<bool> intersection_pair(DirtCollider c1, DirtCollider c2);
    /// cast_rays_filtered with crawler.ts rayFilter: colliders of dynamic bodies of `min_mass` kg or less are passed through.
    Result<> cast_rays_heavy(std::span<const float> rays, bool solid, uint32_t groups, DirtBody exclude, double min_mass, std::span<float> toi,
                             std::span<DirtCollider> hit = {});
    /// The dynamic bodies' colliders a ball meets, less the skipped bodies', with the point on each nearest the centre. (ABI 8)
    Result<std::vector<DirtBallHit>> ball_bodies(const float centre[3], float radius, std::span<const DirtBody> skip);
    Result<std::vector<DirtShapeHit>> shape_contacts(const DirtQueryShape& shape, uint32_t groups, std::span<const DirtBody> own);
    Result<PhysicsCounts> counts();
    DirtPhysics* raw() const { return p_.get(); }

private:
    std::unique_ptr<DirtPhysics, detail::Deleter<DirtPhysics, dirt_physics_free>> p_;
};

/// dirt_core's grain slab solver.
class Slab {
public:
    static Result<Slab> create(const DirtSlabParams& p);
    Result<> ensure(uint32_t grains);
    Result<> resize(DirtSlabField f, size_t len);
    Result<std::span<float>> view(DirtSlabField f);  // X, P, V, H, F, D, COARSE
    Result<> set_counts(const DirtSlabCounts& c);
    Result<> predict(double h);
    Result<> build_hash();
    Result<uint32_t> gather(double margin);
    Result<> contacts();
    Result<> boundary(uint32_t sub);
    Result<> finish(double h);
    Result<> substep(double h, uint32_t sub, uint32_t iters, double margin);
    /// Ground tile k (65 x 65 floats) to fill in place.
    Result<std::span<float>> tile(uint32_t k);
    Result<> drop_tile(uint32_t k);
    Result<std::array<uint32_t, 2>> ground_stats();  // misses, tiles loaded
    DirtSlab* raw() const { return p_.get(); }

private:
    std::unique_ptr<DirtSlab, detail::Deleter<DirtSlab, dirt_slab_free>> p_;
};

/// dirt_core's coordinator (soil thread 0: edits, slab planning, gathering).
class Coordinator {
public:
    static Result<Coordinator> create(double r, double v_max, double dv_max);
    Result<> resize_d(size_t len);
    Result<std::span<float>> view_f(DirtCoordField f);       // D, STATE, MX, MV
    Result<std::span<const int32_t>> plan_view();            // PLAN
    Result<uint32_t> plan(const DirtStep& s, uint32_t threads);
    Result<size_t> state_at(uint32_t k);
    Result<> load_slab(Slab& s, uint32_t k, uint32_t m, uint32_t g);
    Result<> take_slab(Slab& s, uint32_t k);
    DirtCoordinator* raw() const { return p_.get(); }

private:
    std::unique_ptr<DirtCoordinator, detail::Deleter<DirtCoordinator, dirt_coord_free>> p_;
};

}  // namespace dirt
