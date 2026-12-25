/*
 * Dirt Sandbox native engine: the C ABI of the Rust libraries (dirt_core, Rapier).
 * Implemented by engine/dirt_ffi (Rust). Used by the C++ application through native/src/ffi/dirt.hpp.
 *
 * Contract (the same for every function):
 *  - Ownership: every object is made and destroyed by this library (`*_new` / `*_free`) and is
 *    opaque. Arrays passed in or out belong to the caller and are borrowed for the call only.
 *    A view (`*_view`) points into the library's memory and stays valid until the next call on the
 *    same object that can resize it (named in each function's comment), or until it is freed.
 *  - Threads: an object may be used by one thread at a time, from any thread. Different objects may
 *    be used on different threads at the same time; they share nothing.
 *  - Errors: functions return DirtStatus. On an error, dirt_last_error() gives the calling thread's
 *    message. A panic inside Rust is caught and returned as DIRT_ERR_PANIC; the object is then
 *    poisoned and every later call on it returns DIRT_ERR_POISONED. Free it and make a new one.
 *  - Handles of bodies and colliders are 64-bit (index | generation << 32); a removed body's
 *    handle is never reused for another body.
 */
#ifndef DIRT_FFI_H
#define DIRT_FFI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DIRT_FFI_ABI_VERSION 8u

typedef enum DirtStatus {
    DIRT_OK = 0,
    DIRT_ERR_NULL = 1,      /* a required pointer was null */
    DIRT_ERR_INVALID = 2,   /* an argument was out of range or inconsistent */
    DIRT_ERR_NOT_FOUND = 3, /* a handle named nothing that exists */
    DIRT_ERR_PANIC = 4,     /* Rust panicked inside the call: the object is poisoned */
    DIRT_ERR_POISONED = 5   /* the object panicked earlier and refuses further calls */
} DirtStatus;

uint32_t dirt_abi_version(void);
/* What the library contains (static string). */
const char *dirt_versions(void);
/* Copies the calling thread's last error message into buf (NUL-terminated, cut to fit);
   returns its full length. With buf NULL or cap 0, returns the length only. */
size_t dirt_last_error(char *buf, size_t cap);

/* ---------------------------------------------------------------- Rapier (rapier3d 0.36.0) */

typedef struct DirtPhysics DirtPhysics;
typedef uint64_t DirtBody;
typedef uint64_t DirtCollider;
#define DIRT_NONE UINT64_MAX /* no body / collider */

typedef enum DirtBodyKind { DIRT_BODY_DYNAMIC = 0, DIRT_BODY_FIXED = 1, DIRT_BODY_KINEMATIC_POSITION = 2, DIRT_BODY_KINEMATIC_VELOCITY = 3 } DirtBodyKind;
typedef struct DirtBodyDesc {
    uint32_t kind;     /* DirtBodyKind */
    float position[3];
    float rotation[4]; /* quaternion x, y, z, w (unit) */
    float linvel[3];
    float angvel[3];
    float linear_damping;
    float angular_damping;
    uint8_t ccd;
    uint8_t can_sleep;
} DirtBodyDesc;

typedef enum DirtShapeKind { DIRT_SHAPE_BALL = 0, DIRT_SHAPE_CUBOID = 1, DIRT_SHAPE_CYLINDER = 2, DIRT_SHAPE_CONVEX_HULL = 3,
                             DIRT_SHAPE_CAPSULE = 4, DIRT_SHAPE_ROUND_CUBOID = 5,
                             /* A cone along y: half[0] half height, half[1] radius. (ABI 8) */
                             DIRT_SHAPE_CONE = 6 } DirtShapeKind;
typedef enum DirtMassMode { DIRT_MASS_FROM_DENSITY = 0, DIRT_MASS_GIVEN = 1 } DirtMassMode;
/* As RAPIER.ColliderDesc. The fields after restitution came in ABI 4: left zero, the collider gets
   its mass from its density and meets every group, as in ABI 3. */
typedef struct DirtColliderDesc {
    uint32_t shape;    /* DirtShapeKind */
    float half[3];     /* ball: half[0] radius; cuboid, round cuboid: half extents; cylinder, capsule (along y):
                          half[0] half height, half[1] radius */
    float position[3]; /* relative to the body */
    float rotation[4];
    float density;
    float friction;
    float restitution;
    uint32_t mass_mode;    /* DirtMassMode: setDensity(density) or setMass(mass) */
    float mass;
    uint32_t has_groups;   /* non-zero: collision groups are `groups` (packed as groups.ts); zero: every group */
    uint32_t groups;
    const float *points;   /* convex hull: npoints points, 3 floats each (copied) */
    uint32_t npoints;
    float border;          /* round cuboid: border radius (ABI 5) */
} DirtColliderDesc;

/* A world with gravity[3] (m/s^2) and a fixed step dt (s), as `new RAPIER.World(g); world.timestep = dt`. */
DirtStatus dirt_physics_new(const float *gravity, float dt, DirtPhysics **out);
void dirt_physics_free(DirtPhysics *w);
DirtStatus dirt_physics_step(DirtPhysics *w);
DirtStatus dirt_physics_add_body(DirtPhysics *w, const DirtBodyDesc *desc, DirtBody *out);
DirtStatus dirt_physics_add_collider(DirtPhysics *w, DirtBody body, const DirtColliderDesc *desc, DirtCollider *out);
/* A fixed body at position[3] with a heightfield of nrows x ncols cells: heights holds
   (nrows+1)*(ncols+1) values, column-major (copied); scale[3] as Rapier's heightfield scale.
   out_body / out_collider may be NULL. */
DirtStatus dirt_physics_add_heightfield(DirtPhysics *w, uint32_t nrows, uint32_t ncols, const float *heights,
                                        const float *scale, const float *position, float friction,
                                        DirtBody *out_body, DirtCollider *out_collider);
/* Gives an existing body a heightfield collider at translation[3] (relative to the body), with friction
   and collision groups (packed as the game's groups.ts: memberships << 16 | filter). heights as in
   dirt_physics_add_heightfield. If replace is not DIRT_NONE, that collider is removed first without
   waking anything (world.removeCollider(old, false)). (ABI 2) */
DirtStatus dirt_physics_set_heightfield(DirtPhysics *w, DirtBody body, DirtCollider replace, uint32_t nrows,
                                        uint32_t ncols, const float *heights, const float *scale,
                                        const float *translation, float friction, uint32_t groups,
                                        DirtCollider *out);
/* Sets a collider's collision groups (packed as groups.ts). (ABI 2) */
DirtStatus dirt_physics_set_collider_groups(DirtPhysics *w, DirtCollider collider, uint32_t groups);
/* Removes one collider; wake_up != 0 wakes its body's island. (ABI 2) */
DirtStatus dirt_physics_remove_collider(DirtPhysics *w, DirtCollider collider, uint8_t wake_up);
DirtStatus dirt_physics_remove_body(DirtPhysics *w, DirtBody body);
/* Poses of n bodies, 7 floats each into out: x, y, z, qx, qy, qz, qw. */
DirtStatus dirt_physics_read_poses(DirtPhysics *w, const DirtBody *bodies, size_t n, float *out);
/* n rays (6 floats each: origin, direction) against all colliders, solid; out_toi[n] receives the
   time of impact or -1; out_collider[n] (may be NULL) the collider hit or UINT64_MAX. */
DirtStatus dirt_physics_cast_rays(DirtPhysics *w, const float *rays, size_t n, float max_toi, float *out_toi, DirtCollider *out_collider);
/* n rays, 7 floats each (origin, direction, max time of impact), as world.castRay(ray, maxToi, solid,
   undefined, groups, undefined, excludeBody): groups (packed) filter the colliders when has_groups is
   non-zero; colliders on exclude_body (DIRT_NONE for none) are skipped. out_toi[n] receives the time
   of impact or -1; out_collider[n] (may be NULL) the collider hit or DIRT_NONE. (ABI 4) */
DirtStatus dirt_physics_cast_rays_filtered(DirtPhysics *w, const float *rays, size_t n, uint8_t solid, uint8_t has_groups,
                                           uint32_t groups, DirtBody exclude_body, float *out_toi, DirtCollider *out_collider);
/* Moves a collider on its body: translation[3] as collider.setTranslationWrtParent, then rotation[4]
   (x, y, z, w) as collider.setRotationWrtParent (normalised; a zero quaternion is ignored). Either may
   be NULL. (ABI 4) */
DirtStatus dirt_physics_set_collider_local(DirtPhysics *w, DirtCollider collider, const float *translation, const float *rotation);
/* collider.setMass(mass). (ABI 4) */
DirtStatus dirt_physics_set_collider_mass(DirtPhysics *w, DirtCollider collider, float mass);
/* Velocities of n bodies, 6 floats each into out: linear x, y, z, angular x, y, z. (ABI 4) */
DirtStatus dirt_physics_read_velocities(DirtPhysics *w, const DirtBody *bodies, size_t n, float *out);
/* A body's mass properties, 11 floats: mass, local centre of mass (3), principal inertia (3) and its
   local frame (x, y, z, w). (ABI 4) */
DirtStatus dirt_physics_read_mass_props(DirtPhysics *w, DirtBody body, float *out);
/* n impulses in order, as body.applyImpulseAtPoint(impulse, point, wake): bodies[k] takes the impulse
   data[6k..6k+3] at the world point data[6k+3..6k+6]. (ABI 4) */
DirtStatus dirt_physics_apply_impulses(DirtPhysics *w, const DirtBody *bodies, const float *data, size_t n, uint8_t wake);
/* n torque impulses in order, as body.applyTorqueImpulse(torque, wake): 3 floats a body. (ABI 8) */
DirtStatus dirt_physics_apply_torque_impulses(DirtPhysics *w, const DirtBody *bodies, const float *data, size_t n, uint8_t wake);
/* ABI 6. Velocities set, as body.setLinvel(l, wake); body.setAngvel(a, wake): 6 floats a body in data
   (linear x, y, z, angular x, y, z). */
DirtStatus dirt_physics_set_velocities(DirtPhysics *w, const DirtBody *bodies, const float *data, size_t n, uint8_t wake);
/* out[3]: bodies, colliders, dynamic bodies awake. */
/* ABI 5. Next kinematic poses, as body.setNextKinematicTranslation(t); body.setNextKinematicRotation(q):
   7 floats a body (translation, rotation x, y, z, w; normalised, a zero rotation ignored). */
DirtStatus dirt_physics_set_next_kinematic(DirtPhysics *w, const DirtBody *bodies, const float *data, size_t n);
/* body.worldCom() of each body: 3 floats a body. */
DirtStatus dirt_physics_read_world_com(DirtPhysics *w, const DirtBody *bodies, size_t n, float *out);
/* ABI 7. body.velocityAtPoint(p) for n world points on one body: 3 floats a point in points and out. */
DirtStatus dirt_physics_velocity_at_points(DirtPhysics *w, DirtBody body, const float *points, size_t n, float *out);
/* ABI 7. body.invMass() and body.effectiveWorldInvInertia(): 7 floats a body (inverse mass, m11, m12, m13, m22, m23, m33). */
DirtStatus dirt_physics_read_inv_inertia(DirtPhysics *w, const DirtBody *bodies, size_t n, float *out);

/* ABI 8: impulse joints, as RAPIER.JointData builds them and world.createImpulseJoint inserts them. */
typedef uint64_t DirtJoint;
typedef struct DirtJointDesc {
    uint32_t kind;        /* 0 rope (length, anchors), 1 spherical (anchors), 2 generic (anchors, axis, locked axes) */
    float anchor1[3];     /* in body1's frame */
    float anchor2[3];     /* in body2's frame */
    float axis[3];        /* generic: in both frames, normalised (zero refused) */
    float length;         /* rope: most distance between the anchors */
    uint32_t locked_axes; /* generic: RAPIER.JointAxesMask (LinX 1, LinY 2, LinZ 4, AngX 8, AngY 16, AngZ 32) */
    uint8_t contacts_enabled; /* joint.setContactsEnabled */
} DirtJointDesc;
DirtStatus dirt_physics_add_joint(DirtPhysics *w, const DirtJointDesc *d, DirtBody body1, DirtBody body2, uint8_t wake_up, DirtJoint *out);
DirtStatus dirt_physics_remove_joint(DirtPhysics *w, DirtJoint joint, uint8_t wake_up);
/* joint.setAnchor1 / setAnchor2 (null leaves that anchor as it is). */
DirtStatus dirt_physics_set_joint_anchors(DirtPhysics *w, DirtJoint joint, const float *anchor1, const float *anchor2);
/* ABI 8. body.setTranslation(t, wake); body.setRotation(q, wake): 7 floats a body. */
DirtStatus dirt_physics_set_poses(DirtPhysics *w, const DirtBody *bodies, const float *data, size_t n, uint8_t wake_up);
/* body.wakeUp() on each body; with only_sleeping, only on those asleep. (ABI 8) */
DirtStatus dirt_physics_wake_up(DirtPhysics *w, const DirtBody *bodies, size_t n, uint8_t only_sleeping);
/* body.setTranslation(t, wake_up) on each body (3 floats each). (ABI 8) */
DirtStatus dirt_physics_set_translations(DirtPhysics *w, const DirtBody *bodies, const float *data, size_t n, uint8_t wake_up);
/* body.sleep() on each body. (ABI 8) */
DirtStatus dirt_physics_sleep(DirtPhysics *w, const DirtBody *bodies, size_t n);
/* body.isSleeping() of each body (1 asleep). (ABI 8) */
DirtStatus dirt_physics_read_sleeping(DirtPhysics *w, const DirtBody *bodies, size_t n, uint8_t *out);
/* One solver contact of a contact pair with a collider, as world.contactPair(c, other, (m, flipped) => ...)
   reads it: m.normal(), m.contactImpulse(i), m.solverContactPoint(i). */
typedef struct DirtContactPoint {
    DirtCollider other;
    float normal[3];   /* from the pair's first collider to its second */
    float impulse;
    float point[3];
    uint8_t flipped;   /* 1: the pair's first collider is the other one */
} DirtContactPoint;
/* Every solver contact of every manifold of every contact pair with collider (contactPairsWith order). n_out
   receives how many; the first cap are written. (ABI 8) */
DirtStatus dirt_physics_contacts_with(DirtPhysics *w, DirtCollider collider, DirtContactPoint *out, size_t cap, size_t *n_out);
/* What a collider is part of: its body (DIRT_NONE: none), whether that is dynamic, its collision groups. (ABI 8) */
typedef struct DirtColliderInfo {
    uint64_t body;
    uint8_t dynamic;
    uint32_t groups;
} DirtColliderInfo;
DirtStatus dirt_physics_collider_info(DirtPhysics *w, const DirtCollider *colliders, size_t n, DirtColliderInfo *out);

/* The trees (trees.ts Forest), ABI 8. */
/* Which hooks a collider asks for (ColliderDesc.setActiveHooks): bit 0 filters its contact pairs. */
#define DIRT_HOOK_FILTER_CONTACT_PAIRS 1u
DirtStatus dirt_physics_set_active_hooks(DirtPhysics *w, DirtCollider collider, uint32_t flags);
/* The trees' contact filter (Forest.hooks), run on pairs that ask for it: a machine driven into a standing trunk
   with more than 1.3 x the work to snap it (0.5 m (vx^2 + vz^2) at the step's start) meets no wall, and the pair is
   recorded as smashed; a log passing through a machine does not catch on it. */
/* Standing trunks: work[k] (J) to snap colliders[k]'s tree; a work that is not positive takes it out. */
DirtStatus dirt_physics_tree_trunks(DirtPhysics *w, const DirtCollider *colliders, const double *work, size_t n);
/* The machines' motion as the step starts (vx, vz, mass each), replacing the last. */
DirtStatus dirt_physics_tree_motion(DirtPhysics *w, const DirtBody *bodies, const double *data, size_t n);
/* A log passing through a machine's body; body DIRT_NONE: no longer. */
DirtStatus dirt_physics_tree_passing(DirtPhysics *w, DirtCollider collider, DirtBody body);
/* The trunks driven through in the last step, (trunk collider, machine body) pairs in the order met. n_out receives
   how many pairs; when they fit in cap they are written to out (2 each) and the list is cleared, else nothing is. */
DirtStatus dirt_physics_tree_take_smashed(DirtPhysics *w, uint64_t *out, size_t cap, size_t *n_out);
/* The colliders in contact pairs with collider (world.contactPairsWith), touching or only near. */
DirtStatus dirt_physics_pairs_with(DirtPhysics *w, DirtCollider collider, DirtCollider *out, size_t cap, size_t *n_out);
/* world.contactPair(c1, c2, m => ...): manifold by manifold, index i up to the larger of m.numContacts() and
   m.numSolverContacts(): impulse = m.contactImpulse(i), point = m.solverContactPoint(i) when a solver contact. */
typedef struct DirtPairContact {
    float impulse;
    float point[3];
    uint8_t is_contact; /* i < m.numContacts() */
    uint8_t is_solver;  /* i < m.numSolverContacts() */
    uint16_t manifold;
} DirtPairContact;
DirtStatus dirt_physics_contact_pair(DirtPhysics *w, DirtCollider c1, DirtCollider c2, DirtPairContact *out, size_t cap, size_t *n_out);
/* A body's colliders in order (body.collider(i)). */
DirtStatus dirt_physics_body_colliders(DirtPhysics *w, DirtBody body, DirtCollider *out, size_t cap, size_t *n_out);
/* Each collider's lowest point in the world, x, y, z. */
DirtStatus dirt_physics_lowest_points(DirtPhysics *w, const DirtCollider *colliders, size_t n, float *out);
/* Each body's kind: 0 dynamic, 1 fixed, 2 kinematic (position), 3 kinematic (velocity), 4 other. */
DirtStatus dirt_physics_read_body_kinds(DirtPhysics *w, const DirtBody *bodies, size_t n, uint8_t *out);
/* body.setLinearDamping, body.setAngularDamping. */
DirtStatus dirt_physics_set_damping(DirtPhysics *w, DirtBody body, float linear, float angular);
/** Makes a collider a sensor (1) or not (0), as ColliderDesc.setSensor. (ABI 8) */
DirtStatus dirt_physics_set_sensor(DirtPhysics *w, DirtCollider collider, uint8_t sensor);
/** The colliders a sensor intersects now (world.intersectionPairsWith), as the browser hands them over: a
 *  collider removed since the last step comes back as the one now at its index, or not at all. `n_out`
 *  receives how many; the first `cap` are written. (ABI 8) */
DirtStatus dirt_physics_intersections_with(DirtPhysics *w, DirtCollider collider, DirtCollider *out, size_t cap, size_t *n_out);
/** 1 in `out` when the two colliders intersect now, one a sensor (world.intersectionPair). (ABI 8) */
DirtStatus dirt_physics_intersection_pair(DirtPhysics *w, DirtCollider c1, DirtCollider c2, uint8_t *out);
/* cast_rays_filtered with crawler.ts rayFilter: a dynamic body's collider counts only if its mass > min_mass. (ABI 8) */
DirtStatus dirt_physics_cast_rays_heavy(DirtPhysics *w, const float *rays, size_t n, uint8_t solid, uint32_t groups, DirtBody exclude_body,
                                        double min_mass, float *out_toi, DirtCollider *out_collider);
/* ABI 8. The colliders of dynamic bodies a ball meets, in world.intersectionsWithShape's order (every group),
   less those of the bodies in skip; each with collider.projectPoint(centre, true), its body's mass and world
   centre of mass. *n_out receives how many; the first cap are written. */
typedef struct DirtBallHit {
    DirtCollider collider;
    DirtBody body;
    float point[3];
    float mass;
    float world_com[3];
} DirtBallHit;
DirtStatus dirt_physics_ball_bodies(DirtPhysics *w, const float *centre, float radius, const DirtBody *skip, size_t n_skip,
                                    DirtBallHit *out, size_t cap, size_t *n_out);
typedef enum DirtQueryKind { DIRT_QUERY_BALL = 0, DIRT_QUERY_CAPSULE = 1, DIRT_QUERY_COLLIDER_SHAPE = 2 } DirtQueryKind;
typedef struct DirtQueryShape {
    uint32_t kind;        /* DirtQueryKind */
    float half[2];        /* ball: half[0] radius; capsule (along y): half[0] half height, half[1] radius */
    DirtCollider collider;/* DIRT_QUERY_COLLIDER_SHAPE: collider.shape (the shape it was made from) */
    float position[3];
    float rotation[4];    /* x, y, z, w */
} DirtQueryShape;
typedef struct DirtShapeHit {
    DirtCollider collider;
    DirtBody body;
    float distance;       /* collider.contactShape(shape, pos, rot, 0): negative when they overlap */
    float point[3];       /* on the collider */
    float normal[3];      /* out of the collider */
    float mass;           /* the body's mass, velocities and world centre of mass */
    float linvel[3];
    float angvel[3];
    float com[3];
} DirtShapeHit;
/* The colliders the shape intersects, in world.intersectionsWithShape's order, keeping those in `groups`
   (packed) on dynamic bodies other than own[0..n_own], each with its contact. Up to cap hits go to out;
   *n_out receives how many there were. */
DirtStatus dirt_physics_shape_contacts(DirtPhysics *w, const DirtQueryShape *shape, uint32_t groups, const DirtBody *own,
                                       size_t n_own, DirtShapeHit *out, size_t cap, size_t *n_out);
DirtStatus dirt_physics_counts(DirtPhysics *w, uint32_t *out);

/* ---------------------------------------------------------------- dirt_core: the grain slab solver */

typedef struct DirtSlab DirtSlab;
typedef struct DirtSlabParams {
    double r, cell_s, gy, mu_s, mu_k, mu_g, v_max, v_fresh, dv_max, damp, plate, under_floor;
    double t_n;     /* ground cells a side */
    uint32_t t_v;   /* ground vertices a side */
    double t_cell;  /* ground cell size (m) */
    double t_half;  /* half the map (m) */
} DirtSlabParams;
typedef enum DirtSlabField {
    DIRT_SLAB_X = 0, DIRT_SLAB_P = 1, DIRT_SLAB_V = 2, /* 4 floats per grain; sized by dirt_slab_ensure */
    DIRT_SLAB_H = 3, /* whole-map heights (t_v * t_v), or empty when the slab holds tiles */
    DIRT_SLAB_F = 4, /* bucket shapes */
    DIRT_SLAB_D = 5, /* the step's records (68 floats each) */
    DIRT_SLAB_COARSE = 6 /* the ground's coarse grid (every 8th vertex, (t_n/8+1)^2 floats; fixed size) */
} DirtSlabField;
typedef struct DirtSlabCounts { uint32_t m, g, n_b, n_bed, bk_off, bed_off, bed_h_off; } DirtSlabCounts;

DirtStatus dirt_slab_new(const DirtSlabParams *p, DirtSlab **out);
void dirt_slab_free(DirtSlab *s);
/* Room for n grains; invalidates views of X, P, V. */
DirtStatus dirt_slab_ensure(DirtSlab *s, uint32_t n);
/* Sizes H, F or D to len floats; invalidates views of that array. */
DirtStatus dirt_slab_resize(DirtSlab *s, uint32_t f /* DirtSlabField */, size_t len);
DirtStatus dirt_slab_view(DirtSlab *s, uint32_t f /* DirtSlabField */, float **ptr, size_t *len);
DirtStatus dirt_slab_set_counts(DirtSlab *s, const DirtSlabCounts *c);
DirtStatus dirt_slab_predict(DirtSlab *s, double h);
DirtStatus dirt_slab_build_hash(DirtSlab *s);
DirtStatus dirt_slab_gather(DirtSlab *s, double margin, uint32_t *pairs);
DirtStatus dirt_slab_contacts(DirtSlab *s);
DirtStatus dirt_slab_boundary(DirtSlab *s, uint32_t sub);
DirtStatus dirt_slab_finish(DirtSlab *s, double h);
/* predict, build_hash, gather, iters x (contacts, boundary), finish. */
DirtStatus dirt_slab_substep(DirtSlab *s, double h, uint32_t sub, uint32_t iters, double margin);
/* Ground tile k (65 x 65 vertices, row-major), allocated if new: *ptr receives it to fill. */
DirtStatus dirt_slab_tile(DirtSlab *s, uint32_t k, float **ptr);
DirtStatus dirt_slab_tile_drop(DirtSlab *s, uint32_t k);
DirtStatus dirt_slab_ground_stats(DirtSlab *s, uint32_t *misses, uint32_t *loaded);

/* ---------------------------------------------------------------- dirt_core: the coordinator */

typedef struct DirtCoordinator DirtCoordinator;
typedef enum DirtCoordField {
    DIRT_COORD_D = 0,     /* f32: the step's records and edits (size with dirt_coord_resize_d) */
    DIRT_COORD_PLAN = 1,  /* i32: T, per slab m, g, nRecv, (from, count)*, nSend, (to, count, idx*)* */
    DIRT_COORD_STATE = 2, /* f32: every slab's grains, 8 floats each */
    DIRT_COORD_MX = 3,    /* f32: every grain x, y, z, age */
    DIRT_COORD_MV = 4     /* f32: every grain vx, vy, vz, 0 */
} DirtCoordField;
typedef struct DirtStep { uint32_t n; double h; uint32_t sub, n_b, n_bed, bk_off, n_ops, ops_off; } DirtStep;

DirtStatus dirt_coord_new(double r, double v_max, double dv_max, DirtCoordinator **out);
void dirt_coord_free(DirtCoordinator *c);
DirtStatus dirt_coord_resize_d(DirtCoordinator *c, size_t len);
/* *ptr is float* or int32_t* by field; invalidated by the next resize_d / plan / take_slab. */
DirtStatus dirt_coord_view(DirtCoordinator *c, uint32_t f /* DirtCoordField */, void **ptr, size_t *len);
DirtStatus dirt_coord_plan(DirtCoordinator *c, const DirtStep *s, uint32_t threads, uint32_t *slabs);
DirtStatus dirt_coord_state_at(DirtCoordinator *c, uint32_t k, size_t *at);
DirtStatus dirt_coord_load_slab(DirtCoordinator *c, DirtSlab *s, uint32_t k, uint32_t m, uint32_t g);
DirtStatus dirt_coord_take_slab(DirtCoordinator *c, DirtSlab *s, uint32_t k);

/* ---------------------------------------------------------------- tests only */

/* Panics inside the library while holding the world, to test panic capture and poisoning. */
DirtStatus dirt_debug_panic(DirtPhysics *w);

#ifdef __cplusplus
}
#endif
#endif /* DIRT_FFI_H */
