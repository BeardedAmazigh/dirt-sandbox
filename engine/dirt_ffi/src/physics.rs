//! Rapier, as the browser game uses it (`new RAPIER.World(gravity)`, `world.timestep`, fixed bodies
//! holding heightfield tiles, dynamic bodies with ball and box colliders, ray casts), behind handles.
use crate::{guard, invalid, null, slice, slice_mut, DirtStatus, Fail, R};
use rapier3d::prelude::*;
use rapier3d::parry::utils::Array2;

/// The world: the same pipeline and sets `rapier.js` keeps for a `World`.
pub struct DirtPhysics {
    gravity: Vector,
    params: IntegrationParameters,
    pipeline: PhysicsPipeline,
    islands: IslandManager,
    broad_phase: BroadPhaseBvh,
    narrow_phase: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    impulse_joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    soft_bodies: SoftBodySet,
    ccd: CCDSolver,
    poisoned: bool,
}

/// Rapier handles as one integer: generation in the high 32 bits, index in the low.
fn pack(i: u32, g: u32) -> u64 { ((g as u64) << 32) | i as u64 }
fn body_handle(h: u64) -> RigidBodyHandle { RigidBodyHandle::from_raw_parts(h as u32, (h >> 32) as u32) }
fn body_u64(h: RigidBodyHandle) -> u64 { let (i, g) = h.into_raw_parts(); pack(i, g) }
fn coll_u64(h: ColliderHandle) -> u64 { let (i, g) = h.into_raw_parts(); pack(i, g) }


/// A rigid body to create: kind, position, rotation (quaternion x, y, z, w), velocities.
#[repr(C)]
pub struct DirtBodyDesc {
    /// 0 dynamic, 1 fixed, 2 kinematic (position), 3 kinematic (velocity). A plain integer, checked:
    /// C may pass any value, and an out-of-range Rust enum would be undefined behaviour.
    pub kind: u32,
    pub position: [f32; 3],
    pub rotation: [f32; 4],
    pub linvel: [f32; 3],
    pub angvel: [f32; 3],
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub ccd: u8,
    pub can_sleep: u8,
}


/// A collider to attach: shape, pose relative to its body, mass, material and collision groups, as
/// `RAPIER.ColliderDesc` builds one. The fields after `restitution` were added in ABI 4; all zero
/// gives what ABI 3 gave (mass from density, every group).
#[repr(C)]
pub struct DirtColliderDesc {
    /// 0 ball (`half[0]` radius), 1 cuboid (half extents), 2 cylinder along y (`half[0]` half
    /// height, `half[1]` radius), 3 convex hull of `points`, 4 capsule along y (`half[0]` half
    /// height, `half[1]` radius), 5 round cuboid (half extents, `border`). 4 and 5 came in ABI 5.
    pub shape: u32,
    pub half: [f32; 3],
    pub position: [f32; 3],
    pub rotation: [f32; 4],
    pub density: f32,
    pub friction: f32,
    pub restitution: f32,
    /// 0: mass from `density` (`setDensity`); 1: the collider weighs `mass` (`setMass`).
    pub mass_mode: u32,
    pub mass: f32,
    /// Non-zero: `groups` holds collision groups packed as groups.ts; zero: every group.
    pub has_groups: u32,
    pub groups: u32,
    /// Convex hull points, 3 floats each (copied), and how many points.
    pub points: *const f32,
    pub npoints: u32,
    /// Round cuboid: the border radius. (ABI 5)
    pub border: f32,
}

fn v3(a: [f32; 3]) -> Vector { Vector::new(a[0], a[1], a[2]) }
fn quat(q: [f32; 4]) -> Result<Rotation, Fail> {
    let r = Rotation::from_xyzw(q[0], q[1], q[2], q[3]);
    let n = r.length();
    if !n.is_finite() || (n - 1.0).abs() > 1e-3 { return Err(invalid(format!("rotation is not a unit quaternion (length {n})"))); }
    Ok(r)
}
fn finite(a: &[f32], what: &str) -> R {
    if a.iter().all(|x| x.is_finite()) { Ok(()) } else { Err(invalid(format!("{what} is not finite"))) }
}

unsafe fn world<'a>(w: *mut DirtPhysics) -> Result<&'a mut DirtPhysics, DirtStatus> {
    if w.is_null() { crate::set_error("world is null"); return Err(DirtStatus::ErrNull); }
    Ok(&mut *w)
}
macro_rules! with_world {
    ($w:expr, |$s:ident| $body:block) => {{
        let $s = match world($w) { Ok(s) => s, Err(e) => return e };
        let poisoned: *mut bool = &mut $s.poisoned;
        guard(Some(&mut *poisoned), || $body)
    }};
}

/// Creates a world with this gravity (m/s²) and fixed timestep (s). `out` receives it.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_new(gravity: *const f32, dt: f32, out: *mut *mut DirtPhysics) -> DirtStatus {
    guard(None, || {
        if out.is_null() { return Err(null("out")); }
        let g = slice(gravity, 3, "gravity")?;
        finite(g, "gravity")?;
        if !(dt.is_finite() && dt > 0.0) { return Err(invalid(format!("dt must be positive, got {dt}"))); }
        let params = IntegrationParameters { dt, ..IntegrationParameters::default() };
        let w = Box::new(DirtPhysics {
            gravity: Vector::new(g[0], g[1], g[2]), params,
            pipeline: PhysicsPipeline::new(), islands: IslandManager::new(), broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(), bodies: RigidBodySet::new(), colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(), multibody_joints: MultibodyJointSet::new(),
            soft_bodies: SoftBodySet::new(), ccd: CCDSolver::new(), poisoned: false,
        });
        *out = Box::into_raw(w);
        Ok(())
    })
}

/// Destroys a world (null is ignored). Handles from it become meaningless.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_free(w: *mut DirtPhysics) {
    if !w.is_null() { let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| drop(Box::from_raw(w)))); }
}

/// Advances the world one fixed step.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_step(w: *mut DirtPhysics) -> DirtStatus {
    with_world!(w, |s| {
        s.pipeline.step(
            s.gravity, &s.params, &mut s.islands, &mut s.broad_phase, &mut s.narrow_phase,
            &mut s.bodies, &mut s.colliders, &mut s.impulse_joints, &mut s.multibody_joints,
            &mut s.soft_bodies, &mut s.ccd, &(), &(),
        );
        Ok(())
    })
}

/// Creates a rigid body. `out` receives its handle.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_add_body(w: *mut DirtPhysics, d: *const DirtBodyDesc, out: *mut u64) -> DirtStatus {
    with_world!(w, |s| {
        if d.is_null() { return Err(null("desc")); }
        if out.is_null() { return Err(null("out")); }
        let d = &*d;
        for (a, n) in [(&d.position[..], "position"), (&d.linvel[..], "linvel"), (&d.angvel[..], "angvel")] { finite(a, n)?; }
        let kind = match d.kind {
            0 => RigidBodyType::Dynamic,
            1 => RigidBodyType::Fixed,
            2 => RigidBodyType::KinematicPositionBased,
            3 => RigidBodyType::KinematicVelocityBased,
            k => return Err(invalid(format!("no body kind {k}"))),
        };
        let b = RigidBodyBuilder::new(kind)
            .pose(Pose::from_parts(v3(d.position), quat(d.rotation)?))
            .linvel(v3(d.linvel)).angvel(v3(d.angvel))
            .linear_damping(d.linear_damping).angular_damping(d.angular_damping)
            .ccd_enabled(d.ccd != 0).can_sleep(d.can_sleep != 0)
            .build();
        *out = body_u64(s.bodies.insert(b));
        Ok(())
    })
}

/// Attaches a collider to a body, as `world.createCollider(desc, body)`. `out` receives its handle.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_add_collider(w: *mut DirtPhysics, body: u64, d: *const DirtColliderDesc, out: *mut u64) -> DirtStatus {
    with_world!(w, |s| {
        if d.is_null() { return Err(null("desc")); }
        if out.is_null() { return Err(null("out")); }
        let d = &*d;
        let parent = body_handle(body);
        if s.bodies.get(parent).is_none() { return Err(Fail(DirtStatus::ErrNotFound, format!("no body {body:#x}"))); }
        finite(&d.half, "half")?; finite(&d.position, "position")?;
        let sizes = match d.shape { 0 => 1, 1 => 3, 2 => 2, 3 => 0, 4 => 2, 5 => 3, k => return Err(invalid(format!("no shape kind {k}"))) };
        if d.half.iter().take(sizes).any(|h| *h <= 0.0) { return Err(invalid("shape sizes must be positive")); }
        if d.shape == 5 && !(d.border >= 0.0 && d.border.is_finite()) { return Err(invalid("border must be finite and not negative")); }
        let shape = match d.shape {
            0 => SharedShape::ball(d.half[0]),
            1 => SharedShape::cuboid(d.half[0], d.half[1], d.half[2]),
            2 => SharedShape::cylinder(d.half[0], d.half[1]),
            4 => capsule(d.half[0], d.half[1]),
            5 => SharedShape::round_cuboid(d.half[0], d.half[1], d.half[2], d.border),
            _ => {
                let p = slice(d.points, d.npoints as usize * 3, "points")?;
                finite(p, "points")?;
                // As rapier.js's `RawShape.convexHull`: None (a degenerate hull) is refused.
                let pts: Vec<_> = p.chunks(3).map(|v| Vector::new(v[0], v[1], v[2])).collect();
                SharedShape::convex_hull(&pts).ok_or_else(|| invalid("the points make no convex hull"))?
            }
        };
        let mut b = ColliderBuilder::new(shape)
            .position(Pose::from_parts(v3(d.position), quat(d.rotation)?))
            .friction(d.friction).restitution(d.restitution);
        if d.has_groups != 0 { b = b.collision_groups(groups(d.groups)); }
        b = match d.mass_mode {
            0 => b.density(d.density),
            1 => { if !d.mass.is_finite() { return Err(invalid("mass is not finite")); } b.mass(d.mass) }
            k => return Err(invalid(format!("no mass mode {k}"))),
        };
        *out = coll_u64(s.colliders.insert_with_parent(b.build(), parent, &mut s.bodies));
        Ok(())
    })
}

fn collider_mut<'a>(s: &'a mut DirtPhysics, c: u64) -> Result<&'a mut Collider, Fail> {
    let h = ColliderHandle::from_raw_parts(c as u32, (c >> 32) as u32);
    s.colliders.get_mut(h).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no collider {c:#x}")))
}

/// Moves a collider on its body: `translation` (3 floats, may be null) as
/// `collider.setTranslationWrtParent`, then `rotation` (x, y, z, w, may be null) as
/// `collider.setRotationWrtParent`, which normalises it and ignores a zero quaternion. (ABI 4)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_collider_local(w: *mut DirtPhysics, c: u64, translation: *const f32, rotation: *const f32) -> DirtStatus {
    with_world!(w, |s| {
        let co = collider_mut(s, c)?;
        if !translation.is_null() {
            let t = slice(translation, 3, "translation")?;
            finite(t, "translation")?;
            co.set_translation_wrt_parent(Vector::new(t[0], t[1], t[2]));
        }
        if !rotation.is_null() {
            let r = slice(rotation, 4, "rotation")?;
            finite(r, "rotation")?;
            let q = Rotation::from_xyzw(r[0], r[1], r[2], r[3]);
            if q.length_squared() != 0.0 {
                let q = q.normalize();
                co.set_rotation_wrt_parent(q.to_scaled_axis());
            }
        }
        Ok(())
    })
}

/// Sets a collider's mass, as `collider.setMass(m)`. (ABI 4)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_collider_mass(w: *mut DirtPhysics, c: u64, mass: f32) -> DirtStatus {
    with_world!(w, |s| {
        if !mass.is_finite() { return Err(invalid("mass is not finite")); }
        collider_mut(s, c)?.set_mass(mass);
        Ok(())
    })
}

/// Reads the velocities of `n` bodies in one call: 6 floats each into `out` (linear x, y, z,
/// angular x, y, z). (ABI 4)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_read_velocities(w: *mut DirtPhysics, bodies: *const u64, n: usize, out: *mut f32) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let o = slice_mut(out, n * 6, "out")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            let (l, a) = (b.linvel(), b.angvel());
            o[k * 6..k * 6 + 6].copy_from_slice(&[l.x, l.y, l.z, a.x, a.y, a.z]);
        }
        Ok(())
    })
}

/// Reads a body's mass properties into 11 floats: mass, local centre of mass (3), principal inertia
/// (3) and its local frame (quaternion x, y, z, w), as body.mass(), localCom(), principalInertia()
/// and principalInertiaLocalFrame(). (ABI 4)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_read_mass_props(w: *mut DirtPhysics, body: u64, out: *mut f32) -> DirtStatus {
    with_world!(w, |s| {
        let o = slice_mut(out, 11, "out")?;
        let b = s.bodies.get(body_handle(body)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {body:#x}")))?;
        let mp = b.mass_properties().local_mprops;
        let (c, i, f) = (mp.local_com, mp.principal_inertia(), mp.principal_inertia_local_frame);
        o.copy_from_slice(&[b.mass(), c.x, c.y, c.z, i.x, i.y, i.z, f.x, f.y, f.z, f.w]);
        Ok(())
    })
}

/// Applies `n` impulses in order, as `body.applyImpulseAtPoint(impulse, point, wake)` each:
/// `bodies[k]` takes the impulse `data[6k..6k+3]` at the world point `data[6k+3..6k+6]`. (ABI 4)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_apply_impulses(w: *mut DirtPhysics, bodies: *const u64, data: *const f32, n: usize, wake: u8) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let d = slice(data, n * 6, "data")?;
        finite(d, "data")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            let a = &d[k * 6..k * 6 + 6];
            b.apply_impulse_at_point(Vector::new(a[0], a[1], a[2]), Vector::new(a[3], a[4], a[5]), wake != 0);
        }
        Ok(())
    })
}

/// n torque impulses in order, as body.applyTorqueImpulse(torque, wake): bodies[k] takes data[3k..3k+3]. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_apply_torque_impulses(w: *mut DirtPhysics, bodies: *const u64, data: *const f32, n: usize, wake: u8) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let d = slice(data, n * 3, "data")?;
        finite(d, "data")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            b.apply_torque_impulse(Vector::new(d[k * 3], d[k * 3 + 1], d[k * 3 + 2]), wake != 0);
        }
        Ok(())
    })
}

/// Sets the velocities of `n` bodies, as `body.setLinvel(l, wake); body.setAngvel(a, wake)` each: 6 floats a
/// body in `data` (linear x, y, z, angular x, y, z). (ABI 6)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_velocities(w: *mut DirtPhysics, bodies: *const u64, data: *const f32, n: usize, wake: u8) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let d = slice(data, n * 6, "data")?;
        finite(d, "data")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            let a = &d[k * 6..k * 6 + 6];
            b.set_linvel(Vector::new(a[0], a[1], a[2]), wake != 0);
            b.set_angvel(Vector::new(a[3], a[4], a[5]), wake != 0);
        }
        Ok(())
    })
}

/// Creates a fixed body at `position` holding a heightfield of `nrows` × `ncols` cells, as the
/// game's terrain tiles do (`ColliderDesc.heightfield(nrows, ncols, heights, scale)`): `heights` has
/// (nrows + 1) × (ncols + 1) values, column-major, copied into Rapier. `out_body` and `out_collider`
/// receive the handles (either may be null).
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_add_heightfield(
    w: *mut DirtPhysics, nrows: u32, ncols: u32, heights: *const f32, scale: *const f32, position: *const f32,
    friction: f32, out_body: *mut u64, out_collider: *mut u64,
) -> DirtStatus {
    with_world!(w, |s| {
        if nrows == 0 || ncols == 0 { return Err(invalid("a heightfield needs at least one cell each way")); }
        let (r, c) = (nrows as usize + 1, ncols as usize + 1);
        let h = slice(heights, r * c, "heights")?;
        let sc = slice(scale, 3, "scale")?;
        let p = slice(position, 3, "position")?;
        finite(h, "heights")?; finite(sc, "scale")?; finite(p, "position")?;
        let body = s.bodies.insert(RigidBodyBuilder::fixed().translation(Vector::new(p[0], p[1], p[2])).build());
        let coll = ColliderBuilder::heightfield(Array2::new(r, c, h.to_vec()), Vector::new(sc[0], sc[1], sc[2]))
            .friction(friction).build();
        let ch = s.colliders.insert_with_parent(coll, body, &mut s.bodies);
        if !out_body.is_null() { *out_body = body_u64(body); }
        if !out_collider.is_null() { *out_collider = coll_u64(ch); }
        Ok(())
    })
}

/// Rapier collision groups from the game's packed form (`groups.ts`): memberships in the high 16 bits,
/// filter in the low 16, tested with "and", as rapier.js unpacks `setCollisionGroups(groups)`.
fn groups(g: u32) -> InteractionGroups {
    InteractionGroups::new(Group::from_bits_retain(g >> 16), Group::from_bits_retain(g & 0xffff), InteractionTestMode::And)
}

/// Gives an existing body a heightfield collider, as the game's terrain tiles do: `heights` has
/// (nrows + 1) × (ncols + 1) values, column-major (rows along z), copied into Rapier; `scale` as
/// Rapier's; the collider sits at `translation` relative to the body, with `friction` and collision
/// `groups` (packed, see `groups`). When `replace` names a collider, it is removed first without
/// waking anything, as `world.removeCollider(old, false)` does (pass UINT64_MAX for none). `out`
/// receives the new collider's handle.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_heightfield(
    w: *mut DirtPhysics, body: u64, replace: u64, nrows: u32, ncols: u32, heights: *const f32, scale: *const f32,
    translation: *const f32, friction: f32, groups_packed: u32, out: *mut u64,
) -> DirtStatus {
    with_world!(w, |s| {
        if out.is_null() { return Err(null("out")); }
        if nrows == 0 || ncols == 0 { return Err(invalid("a heightfield needs at least one cell each way")); }
        let parent = body_handle(body);
        if s.bodies.get(parent).is_none() { return Err(Fail(DirtStatus::ErrNotFound, format!("no body {body:#x}"))); }
        let (r, c) = (nrows as usize + 1, ncols as usize + 1);
        let h = slice(heights, r * c, "heights")?;
        let sc = slice(scale, 3, "scale")?;
        let t = slice(translation, 3, "translation")?;
        finite(h, "heights")?; finite(sc, "scale")?; finite(t, "translation")?;
        if replace != u64::MAX {
            let old = ColliderHandle::from_raw_parts(replace as u32, (replace >> 32) as u32);
            s.colliders.remove(old, &mut s.islands, &mut s.bodies, &mut s.soft_bodies, false)
                .ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no collider {replace:#x}")))?;
        }
        let coll = ColliderBuilder::heightfield(Array2::new(r, c, h.to_vec()), Vector::new(sc[0], sc[1], sc[2]))
            .translation(Vector::new(t[0], t[1], t[2])).friction(friction).collision_groups(groups(groups_packed)).build();
        *out = coll_u64(s.colliders.insert_with_parent(coll, parent, &mut s.bodies));
        Ok(())
    })
}

/// Sets a collider's collision groups (packed as `groups`), as `collider.setCollisionGroups(g)`.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_collider_groups(w: *mut DirtPhysics, collider: u64, groups_packed: u32) -> DirtStatus {
    with_world!(w, |s| {
        collider_mut(s, collider)?.set_collision_groups(groups(groups_packed));
        Ok(())
    })
}

/// Removes one collider; `wake_up` wakes its body's island, as `world.removeCollider(c, wakeUp)`.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_remove_collider(w: *mut DirtPhysics, collider: u64, wake_up: u8) -> DirtStatus {
    with_world!(w, |s| {
        let h = ColliderHandle::from_raw_parts(collider as u32, (collider >> 32) as u32);
        s.colliders.remove(h, &mut s.islands, &mut s.bodies, &mut s.soft_bodies, wake_up != 0)
            .map(|_| ()).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no collider {collider:#x}")))
    })
}

/// Removes a body and its colliders.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_remove_body(w: *mut DirtPhysics, body: u64) -> DirtStatus {
    with_world!(w, |s| {
        let h = body_handle(body);
        s.bodies.remove(h, &mut s.islands, &mut s.colliders, &mut s.impulse_joints, &mut s.multibody_joints, &mut s.soft_bodies, true)
            .map(|_| ()).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {body:#x}")))
    })
}

/// Reads the poses of `n` bodies in one call: 7 floats each into `out` (x, y, z, qx, qy, qz, qw).
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_read_poses(w: *mut DirtPhysics, bodies: *const u64, n: usize, out: *mut f32) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let o = slice_mut(out, n * 7, "out")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            let (t, q) = (b.translation(), b.rotation());
            o[k * 7..k * 7 + 7].copy_from_slice(&[t.x, t.y, t.z, q.x, q.y, q.z, q.w]);
        }
        Ok(())
    })
}

/// Casts `n` rays in one call against every collider (solid, as the game's wheel probes are):
/// `rays` holds 6 floats per ray (origin, direction); `out_toi` receives the time of impact along
/// the direction, or -1 for no hit within `max_toi`. `out_collider` (may be null) the hit collider.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_cast_rays(w: *mut DirtPhysics, rays: *const f32, n: usize, max_toi: f32, out_toi: *mut f32, out_collider: *mut u64) -> DirtStatus {
    with_world!(w, |s| {
        let r = slice(rays, n * 6, "rays")?;
        let toi = slice_mut(out_toi, n, "out_toi")?;
        let coll = if out_collider.is_null() { None } else { Some(slice_mut(out_collider, n, "out_collider")?) };
        finite(r, "rays")?;
        let q = s.broad_phase.as_query_pipeline(s.narrow_phase.query_dispatcher(), &s.bodies, &s.colliders, QueryFilter::default());
        let mut coll = coll;
        for k in 0..n {
            let a = &r[k * 6..k * 6 + 6];
            let ray = Ray::new(Vector::new(a[0], a[1], a[2]), Vector::new(a[3], a[4], a[5]));
            let hit = q.cast_ray(&ray, max_toi, true);
            toi[k] = hit.map_or(-1.0, |(_, t)| t);
            if let Some(c) = coll.as_deref_mut() { c[k] = hit.map_or(u64::MAX, |(h, _)| coll_u64(h)); }
        }
        Ok(())
    })
}

/// Casts `n` rays in one call as `world.castRay(ray, maxToi, solid, undefined, groups, undefined,
/// excludeBody)`: `rays` holds 7 floats per ray (origin, direction, max time of impact); the query
/// keeps colliders whose groups pass `groups` (packed, as groups.ts; with `has_groups` zero, all)
/// and skips those on `exclude_body` (DIRT_NONE for none). `out_toi` receives the time of impact or
/// -1; `out_collider` (may be null) the collider hit or DIRT_NONE. (ABI 4)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_cast_rays_filtered(
    w: *mut DirtPhysics, rays: *const f32, n: usize, solid: u8, has_groups: u8, groups_packed: u32, exclude_body: u64,
    out_toi: *mut f32, out_collider: *mut u64,
) -> DirtStatus {
    with_world!(w, |s| {
        let r = slice(rays, n * 7, "rays")?;
        let toi = slice_mut(out_toi, n, "out_toi")?;
        let mut coll = if out_collider.is_null() { None } else { Some(slice_mut(out_collider, n, "out_collider")?) };
        finite(r, "rays")?;
        let filter = QueryFilter {
            flags: QueryFilterFlags::empty(),
            groups: if has_groups != 0 { Some(groups(groups_packed)) } else { None },
            exclude_collider: None,
            exclude_rigid_body: if exclude_body == u64::MAX { None } else { Some(body_handle(exclude_body)) },
            predicate: None,
        };
        let q = s.broad_phase.as_query_pipeline(s.narrow_phase.query_dispatcher(), &s.bodies, &s.colliders, filter);
        for k in 0..n {
            let a = &r[k * 7..k * 7 + 7];
            let ray = Ray::new(Vector::new(a[0], a[1], a[2]), Vector::new(a[3], a[4], a[5]));
            let hit = q.cast_ray(&ray, a[6], solid != 0);
            toi[k] = hit.map_or(-1.0, |(_, t)| t);
            if let Some(c) = coll.as_deref_mut() { c[k] = hit.map_or(u64::MAX, |(h, _)| coll_u64(h)); }
        }
        Ok(())
    })
}

/// As `dirt_physics_cast_rays_filtered`, with crawler.ts's `rayFilter` as the predicate: a collider on a dynamic
/// body counts only if that body's mass is over `min_mass` (kg; compared as the JavaScript does, in f64), so the
/// tracks stand on decks and heavy things, not on stones. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_cast_rays_heavy(
    w: *mut DirtPhysics, rays: *const f32, n: usize, solid: u8, groups_packed: u32, exclude_body: u64, min_mass: f64,
    out_toi: *mut f32, out_collider: *mut u64,
) -> DirtStatus {
    with_world!(w, |s| {
        let r = slice(rays, n * 7, "rays")?;
        let toi = slice_mut(out_toi, n, "out_toi")?;
        let mut coll = if out_collider.is_null() { None } else { Some(slice_mut(out_collider, n, "out_collider")?) };
        finite(r, "rays")?;
        if !min_mass.is_finite() { return Err(invalid("min_mass must be finite")); }
        let bodies = &s.bodies;
        let heavy = |_: ColliderHandle, co: &Collider| match co.parent().and_then(|bh| bodies.get(bh)) {
            Some(b) => !b.is_dynamic() || (b.mass() as f64) > min_mass,
            None => true,
        };
        let filter = QueryFilter {
            flags: QueryFilterFlags::empty(),
            groups: Some(groups(groups_packed)),
            exclude_collider: None,
            exclude_rigid_body: if exclude_body == u64::MAX { None } else { Some(body_handle(exclude_body)) },
            predicate: Some(&heavy),
        };
        let q = s.broad_phase.as_query_pipeline(s.narrow_phase.query_dispatcher(), &s.bodies, &s.colliders, filter);
        for k in 0..n {
            let a = &r[k * 7..k * 7 + 7];
            let ray = Ray::new(Vector::new(a[0], a[1], a[2]), Vector::new(a[3], a[4], a[5]));
            let hit = q.cast_ray(&ray, a[6], solid != 0);
            toi[k] = hit.map_or(-1.0, |(_, t)| t);
            if let Some(c) = coll.as_deref_mut() { c[k] = hit.map_or(u64::MAX, |(h, _)| coll_u64(h)); }
        }
        Ok(())
    })
}

/// `RawShape.capsule(halfHeight, radius)`: a segment from -Y·halfHeight to +Y·halfHeight.
fn capsule(half_height: f32, radius: f32) -> SharedShape {
    let p2 = Vector::Y * half_height;
    SharedShape::capsule(-p2, p2, radius)
}

/// Sets each body's next kinematic pose, as `body.setNextKinematicTranslation(t)` then
/// `body.setNextKinematicRotation(q)`: 7 floats a body (translation, rotation x, y, z, w); the rotation
/// is normalised, and a zero one ignored, as rapier.js does. (ABI 5)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_next_kinematic(w: *mut DirtPhysics, bodies: *const u64, data: *const f32, n: usize) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let d = slice(data, n * 7, "data")?;
        finite(d, "data")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            let a = &d[k * 7..k * 7 + 7];
            b.set_next_kinematic_translation(Vector::new(a[0], a[1], a[2]));
            let q = Rotation::from_xyzw(a[3], a[4], a[5], a[6]);
            if q.length_squared() > 0.0 { b.set_next_kinematic_rotation(q.normalize()); }
        }
        Ok(())
    })
}

/// Each body's centre of mass in the world, as `body.worldCom()`: 3 floats a body. (ABI 5)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_read_world_com(w: *mut DirtPhysics, bodies: *const u64, n: usize, out: *mut f32) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let o = slice_mut(out, n * 3, "out")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            let c = b.mass_properties().world_com;
            o[k * 3..k * 3 + 3].copy_from_slice(&[c.x, c.y, c.z]);
        }
        Ok(())
    })
}

/// `body.velocityAtPoint(p)` for `n` world points on one body: 3 floats a point in `points` and in `out`. (ABI 7)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_velocity_at_points(w: *mut DirtPhysics, body: u64, points: *const f32, n: usize, out: *mut f32) -> DirtStatus {
    with_world!(w, |s| {
        let p = slice(points, n * 3, "points")?;
        finite(p, "points")?;
        let o = slice_mut(out, n * 3, "out")?;
        let b = s.bodies.get(body_handle(body)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {body:#x}")))?;
        for k in 0..n {
            let v = b.velocity_at_point(Vector::new(p[k * 3], p[k * 3 + 1], p[k * 3 + 2]));
            o[k * 3..k * 3 + 3].copy_from_slice(&[v.x, v.y, v.z]);
        }
        Ok(())
    })
}

/// `body.invMass()` and `body.effectiveWorldInvInertia()` of each body: 7 floats a body (inverse mass, then
/// m11, m12, m13, m22, m23, m33), as machineContact.ts contactMass reads them. (ABI 7)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_read_inv_inertia(w: *mut DirtPhysics, bodies: *const u64, n: usize, out: *mut f32) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let o = slice_mut(out, n * 7, "out")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            let m = b.mass_properties();
            let i = m.effective_world_inv_inertia;
            o[k * 7..k * 7 + 7].copy_from_slice(&[m.local_mprops.inv_mass, i.m11, i.m12, i.m13, i.m22, i.m23, i.m33]);
        }
        Ok(())
    })
}

/// A shape to test against the world, posed in it. (ABI 5)
#[repr(C)]
pub struct DirtQueryShape {
    /// 0 ball (`half[0]` radius), 1 capsule along y (`half[0]` half height, `half[1]` radius), 2 the
    /// shape of `collider` (`collider.shape` in rapier.js: the shape it was made from, built again).
    pub kind: u32,
    pub half: [f32; 2],
    pub collider: u64,
    pub position: [f32; 3],
    pub rotation: [f32; 4],
}

/// One collider the shape overlaps or touches: the contact as `collider.contactShape(shape, pos,
/// rot, 0)` gives it (distance, negative when they overlap; point and normal on the collider), and
/// the state of the body it hangs on (mass, velocities, world centre of mass). (ABI 5)
#[repr(C)]
pub struct DirtShapeHit {
    pub collider: u64,
    pub body: u64,
    pub distance: f32,
    pub point: [f32; 3],
    pub normal: [f32; 3],
    pub mass: f32,
    pub linvel: [f32; 3],
    pub angvel: [f32; 3],
    pub com: [f32; 3],
}

/// The colliders a shape intersects, in the order `world.intersectionsWithShape(pos, rot, shape, cb,
/// undefined, groups, undefined, undefined, filter)` visits them, where the filter keeps colliders on
/// dynamic bodies other than the `own` ones (ToolPush's), each with its contact (see DirtShapeHit;
/// colliders with no contact are left out). Up to `cap` go to `out`; `n_out` receives how many
/// there were in all. (ABI 5)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_shape_contacts(
    w: *mut DirtPhysics, q: *const DirtQueryShape, groups_packed: u32, own: *const u64, n_own: usize,
    out: *mut DirtShapeHit, cap: usize, n_out: *mut usize,
) -> DirtStatus {
    with_world!(w, |s| {
        if q.is_null() { return Err(null("shape")); }
        if n_out.is_null() { return Err(null("n_out")); }
        let q = &*q;
        let own: Vec<RigidBodyHandle> = if n_own == 0 { Vec::new() } else { slice(own, n_own, "own")?.iter().map(|&h| body_handle(h)).collect() };
        let hits = if cap == 0 { &mut [][..] } else { slice_mut(out, cap, "out")? };
        finite(&q.half, "half")?; finite(&q.position, "position")?;
        let shape = match q.kind {
            0 => SharedShape::ball(q.half[0]),
            1 => capsule(q.half[0], q.half[1]),
            2 => {
                let h = ColliderHandle::from_raw_parts(q.collider as u32, (q.collider >> 32) as u32);
                let co = s.colliders.get(h).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no collider {:#x}", q.collider)))?;
                co.shared_shape().clone()
            }
            k => return Err(invalid(format!("no query shape kind {k}"))),
        };
        let pose = Pose::from_parts(v3(q.position), quat(q.rotation)?);
        let pred = |_: ColliderHandle, c: &Collider| match c.parent() {
            Some(b) => !own.contains(&b) && s.bodies.get(b).is_some_and(|rb| rb.is_dynamic()),
            None => false,
        };
        let filter = QueryFilter { flags: QueryFilterFlags::empty(), groups: Some(groups(groups_packed)), exclude_collider: None, exclude_rigid_body: None, predicate: Some(&pred) };
        let qp = s.broad_phase.as_query_pipeline(s.narrow_phase.query_dispatcher(), &s.bodies, &s.colliders, filter);
        let mut n = 0usize;
        for (h, co) in qp.intersect_shape(pose, &*shape) {
            let Ok(Some(c)) = rapier3d::parry::query::contact(co.position(), co.shape(), &pose, &*shape, 0.0) else { continue };
            let Some(bh) = co.parent() else { continue };
            let Some(b) = s.bodies.get(bh) else { continue };
            if n < hits.len() {
                let (v, a, m) = (b.linvel(), b.angvel(), b.mass_properties().world_com);
                hits[n] = DirtShapeHit {
                    collider: coll_u64(h), body: body_u64(bh), distance: c.dist,
                    point: [c.point1.x, c.point1.y, c.point1.z], normal: [c.normal1.x, c.normal1.y, c.normal1.z],
                    mass: b.mass(), linvel: [v.x, v.y, v.z], angvel: [a.x, a.y, a.z], com: [m.x, m.y, m.z],
                };
            }
            n += 1;
        }
        *n_out = n;
        Ok(())
    })
}

/// An impulse joint to create, as `RAPIER.JointData` builds one (ABI 8).
#[repr(C)]
pub struct DirtJointDesc {
    /// 0 rope (`JointData.rope(length, anchor1, anchor2)`), 1 spherical (`JointData.spherical(anchor1,
    /// anchor2)`), 2 generic (`JointData.generic(anchor1, anchor2, axis, locked_axes)`).
    pub kind: u32,
    pub anchor1: [f32; 3],
    pub anchor2: [f32; 3],
    /// Generic: the joint's axis in both bodies' frames (normalised; a zero axis is refused).
    pub axis: [f32; 3],
    /// Rope: its length (most distance between the anchors).
    pub length: f32,
    /// Generic: locked axes as `RAPIER.JointAxesMask` (LinX 1, LinY 2, LinZ 4, AngX 8, AngY 16, AngZ 32).
    pub locked_axes: u32,
    /// `joint.setContactsEnabled(...)`: 0 off (the bodies' colliders do not meet each other).
    pub contacts_enabled: u8,
}

fn joint_handle(h: u64) -> ImpulseJointHandle { ImpulseJointHandle::from_raw_parts(h as u32, (h >> 32) as u32) }

/// `world.createImpulseJoint(data, body1, body2, wakeUp)`, then `setContactsEnabled`. `out` receives its handle. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_add_joint(w: *mut DirtPhysics, d: *const DirtJointDesc, body1: u64, body2: u64, wake_up: u8, out: *mut u64) -> DirtStatus {
    with_world!(w, |s| {
        if d.is_null() { return Err(null("desc")); }
        if out.is_null() { return Err(null("out")); }
        let d = &*d;
        finite(&d.anchor1, "anchor1")?; finite(&d.anchor2, "anchor2")?; finite(&d.axis, "axis")?;
        let (h1, h2) = (body_handle(body1), body_handle(body2));
        for (h, v) in [(h1, body1), (h2, body2)] {
            if s.bodies.get(h).is_none() { return Err(Fail(DirtStatus::ErrNotFound, format!("no body {v:#x}"))); }
        }
        let mut joint: GenericJoint = match d.kind {
            0 => {
                if !(d.length.is_finite() && d.length >= 0.0) { return Err(invalid("rope length must be finite and not negative")); }
                RopeJointBuilder::new(d.length).local_anchor1(v3(d.anchor1)).local_anchor2(v3(d.anchor2)).into()
            }
            1 => SphericalJointBuilder::new().local_anchor1(v3(d.anchor1)).local_anchor2(v3(d.anchor2)).into(),
            2 => {
                let mask = u8::try_from(d.locked_axes).ok().and_then(JointAxesMask::from_bits).ok_or_else(|| invalid(format!("no locked axes {:#x}", d.locked_axes)))?;
                let axis = v3(d.axis).try_normalize().ok_or_else(|| invalid("axis cannot be normalised"))?;
                GenericJointBuilder::new(mask).local_anchor1(v3(d.anchor1)).local_anchor2(v3(d.anchor2)).local_axis1(axis).local_axis2(axis).into()
            }
            k => return Err(invalid(format!("no joint kind {k}"))),
        };
        joint.contacts_enabled = d.contacts_enabled != 0;
        let h = s.impulse_joints.insert(h1, h2, joint, wake_up != 0);
        let (i, g) = h.into_raw_parts();
        *out = pack(i, g);
        Ok(())
    })
}

/// `world.removeImpulseJoint(joint, wakeUp)`. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_remove_joint(w: *mut DirtPhysics, joint: u64, wake_up: u8) -> DirtStatus {
    with_world!(w, |s| {
        s.impulse_joints.remove(joint_handle(joint), wake_up != 0)
            .map(|_| ()).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no joint {joint:#x}")))
    })
}

/// `joint.setAnchor1(a)` and/or `joint.setAnchor2(a)` (null leaves that anchor). (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_joint_anchors(w: *mut DirtPhysics, joint: u64, anchor1: *const f32, anchor2: *const f32) -> DirtStatus {
    with_world!(w, |s| {
        let a1 = if anchor1.is_null() { None } else { let a = slice(anchor1, 3, "anchor1")?; finite(a, "anchor1")?; Some(Vector::new(a[0], a[1], a[2])) };
        let a2 = if anchor2.is_null() { None } else { let a = slice(anchor2, 3, "anchor2")?; finite(a, "anchor2")?; Some(Vector::new(a[0], a[1], a[2])) };
        let j = s.impulse_joints.get_mut(joint_handle(joint), false).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no joint {joint:#x}")))?;
        if let Some(a) = a1 { j.data.set_local_anchor1(a); }
        if let Some(a) = a2 { j.data.set_local_anchor2(a); }
        Ok(())
    })
}

/// `body.setTranslation(t, wake); body.setRotation(q, wake)` on each body: 7 floats a body. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_poses(w: *mut DirtPhysics, bodies: *const u64, data: *const f32, n: usize, wake_up: u8) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let d = slice(data, n * 7, "data")?;
        finite(d, "data")?;
        for (k, &h) in hs.iter().enumerate() {
            let q = quat([d[k * 7 + 3], d[k * 7 + 4], d[k * 7 + 5], d[k * 7 + 6]])?;
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            b.set_translation(Vector::new(d[k * 7], d[k * 7 + 1], d[k * 7 + 2]), wake_up != 0);
            b.set_rotation(q, wake_up != 0);
        }
        Ok(())
    })
}

/// `body.setTranslation(t, wake_up)` on each body (3 floats each; the rotation is left as it is). (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_set_translations(w: *mut DirtPhysics, bodies: *const u64, data: *const f32, n: usize, wake_up: u8) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let d = slice(data, n * 3, "data")?;
        finite(d, "data")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            b.set_translation(Vector::new(d[k * 3], d[k * 3 + 1], d[k * 3 + 2]), wake_up != 0);
        }
        Ok(())
    })
}

/// `body.wakeUp()` on each body (a strong wake: its sleep timer starts again); with `only_sleeping`, only on those
/// asleep, as `if (b.isSleeping()) b.wakeUp()`. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_wake_up(w: *mut DirtPhysics, bodies: *const u64, n: usize, only_sleeping: u8) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        for &h in hs {
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            if only_sleeping == 0 || b.is_sleeping() {
                b.wake_up(true);
            }
        }
        Ok(())
    })
}

/// `body.sleep()` on each body (it stops, and sleeps until something wakes it). (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_sleep(w: *mut DirtPhysics, bodies: *const u64, n: usize) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        for &h in hs {
            let b = s.bodies.get_mut(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            b.sleep();
        }
        Ok(())
    })
}

/// `body.isSleeping()` of each body: 1 asleep, 0 awake. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_read_sleeping(w: *mut DirtPhysics, bodies: *const u64, n: usize, out: *mut u8) -> DirtStatus {
    with_world!(w, |s| {
        let hs = slice(bodies, n, "bodies")?;
        let o = slice_mut(out, n, "out")?;
        for (k, &h) in hs.iter().enumerate() {
            let b = s.bodies.get(body_handle(h)).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no body {h:#x}")))?;
            o[k] = b.is_sleeping() as u8;
        }
        Ok(())
    })
}

/// One solver contact of a collider's contact pair, as the browser reads it through
/// `world.contactPairsWith(c, other => world.contactPair(c, other, (m, flipped) => ...))`.
#[repr(C)]
pub struct DirtContactPoint {
    /// The other collider of the pair.
    pub other: u64,
    /// `m.normal()`: the manifold's world normal, from the pair's first collider to its second.
    pub normal: [f32; 3],
    /// `m.contactImpulse(i)`: the impulse of the manifold's i-th contact point (by the solver
    /// contact's index, as the bindings read it; 0 past the last point).
    pub impulse: f32,
    /// `m.solverContactPoint(i)`: midway between the solver contact's two world points.
    pub point: [f32; 3],
    /// 1 when the pair's first collider is not `collider` (the normal points towards it).
    pub flipped: u8,
}

/// Every solver contact of every manifold of every contact pair with `collider`, in the browser's order
/// (pairs, then manifolds, then solver contacts). `n_out` receives how many there are; the first `cap`
/// are written. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_contacts_with(w: *mut DirtPhysics, collider: u64, out: *mut DirtContactPoint, cap: usize, n_out: *mut usize) -> DirtStatus {
    with_world!(w, |s| {
        if n_out.is_null() { return Err(null("n_out")); }
        let h = ColliderHandle::from_raw_parts(collider as u32, (collider >> 32) as u32);
        if s.colliders.get(h).is_none() { return Err(Fail(DirtStatus::ErrNotFound, format!("no collider {collider:#x}"))); }
        let hits = if cap == 0 { &mut [][..] } else { slice_mut(out, cap, "out")? };
        let mut n = 0usize;
        for pair in s.narrow_phase.contact_pairs_with(h) {
            let flipped = pair.collider1 != h;
            let other = if flipped { pair.collider1 } else { pair.collider2 };
            for m in pair.manifolds() {
                let nm = m.data.normal;
                for (i, c) in m.data.solver_contacts.iter().enumerate() {
                    if n < hits.len() {
                        let (p1, p2) = m.data.solver_contact_world_points(c, &s.bodies);
                        let p = (p1 + p2) / 2.0;
                        let j = m.points.get(i).map(|q| q.data.impulse).unwrap_or(0.0);
                        hits[n] = DirtContactPoint { other: coll_u64(other), normal: [nm.x, nm.y, nm.z], impulse: j, point: [p.x, p.y, p.z], flipped: flipped as u8 };
                    }
                    n += 1;
                }
            }
        }
        *n_out = n;
        Ok(())
    })
}

/// What a collider is part of, as `collider.parent()`, `parent.isDynamic()` and `collider.collisionGroups()` read it.
#[repr(C)]
pub struct DirtColliderInfo {
    /// Its body (DIRT_NONE when it has none).
    pub body: u64,
    /// 1 when that body is dynamic.
    pub dynamic: u8,
    /// Its collision groups (membership << 16 | filter).
    pub groups: u32,
}

/// Reads what each of `n` colliders is part of (propLoad.ts surfaceVel and onDeck). (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_collider_info(w: *mut DirtPhysics, colliders: *const u64, n: usize, out: *mut DirtColliderInfo) -> DirtStatus {
    with_world!(w, |s| {
        let cs = slice(colliders, n, "colliders")?;
        let o = slice_mut(out, n, "out")?;
        for (k, &c) in cs.iter().enumerate() {
            let h = ColliderHandle::from_raw_parts(c as u32, (c >> 32) as u32);
            let co = s.colliders.get(h).ok_or_else(|| Fail(DirtStatus::ErrNotFound, format!("no collider {c:#x}")))?;
            let (body, dynamic) = match co.parent() {
                Some(bh) => (body_u64(bh), s.bodies.get(bh).map_or(false, |b| b.is_dynamic())),
                None => (u64::MAX, false),
            };
            o[k] = DirtColliderInfo { body, dynamic: dynamic as u8, groups: co.collision_groups().memberships.bits() << 16 | co.collision_groups().filter.bits() };
        }
        Ok(())
    })
}

/// One dynamic body a ball meets, and the point on its collider nearest the ball's centre.
#[repr(C)]
pub struct DirtBallHit {
    pub collider: u64,
    pub body: u64,
    /// `collider.projectPoint(centre, true).point`.
    pub point: [f32; 3],
    pub mass: f32,
    pub world_com: [f32; 3],
}

/// The colliders of dynamic bodies a ball at `centre` intersects, in `world.intersectionsWithShape`'s order
/// (every group), leaving out those of the `n_skip` bodies in `skip`; each with the point on it nearest the
/// centre (`projectPoint(centre, true)`), its body's mass and world centre of mass. `n_out` receives how many
/// there are; the first `cap` are written. (ABI 8)
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_ball_bodies(
    w: *mut DirtPhysics, centre: *const f32, radius: f32, skip: *const u64, n_skip: usize,
    out: *mut DirtBallHit, cap: usize, n_out: *mut usize,
) -> DirtStatus {
    with_world!(w, |s| {
        if n_out.is_null() { return Err(null("n_out")); }
        let c = slice(centre, 3, "centre")?;
        finite(c, "centre")?;
        if !(radius.is_finite() && radius > 0.0) { return Err(invalid("radius must be positive")); }
        let skip: Vec<RigidBodyHandle> = if n_skip == 0 { Vec::new() } else { slice(skip, n_skip, "skip")?.iter().map(|&h| body_handle(h)).collect() };
        let hits = if cap == 0 { &mut [][..] } else { slice_mut(out, cap, "out")? };
        let p = Vector::new(c[0], c[1], c[2]);
        let shape = SharedShape::ball(radius);
        let pose = Pose::from_parts(p, Rotation::IDENTITY);
        let filter = QueryFilter::default();
        let qp = s.broad_phase.as_query_pipeline(s.narrow_phase.query_dispatcher(), &s.bodies, &s.colliders, filter);
        let mut n = 0usize;
        for (h, co) in qp.intersect_shape(pose, &*shape) {
            let Some(bh) = co.parent() else { continue };
            let Some(b) = s.bodies.get(bh) else { continue };
            if !b.is_dynamic() || skip.contains(&bh) { continue; }
            let pr = co.shape().project_point(co.position(), p, true);
            if n < hits.len() {
                let m = b.mass_properties().world_com;
                hits[n] = DirtBallHit { collider: coll_u64(h), body: body_u64(bh), point: [pr.point.x, pr.point.y, pr.point.z], mass: b.mass(), world_com: [m.x, m.y, m.z] };
            }
            n += 1;
        }
        *n_out = n;
        Ok(())
    })
}

/// Counts: bodies, colliders, and dynamic bodies awake.
#[no_mangle]
pub unsafe extern "C" fn dirt_physics_counts(w: *mut DirtPhysics, out: *mut u32) -> DirtStatus {
    with_world!(w, |s| {
        let o = slice_mut(out, 3, "out")?;
        o[0] = s.bodies.len() as u32;
        o[1] = s.colliders.len() as u32;
        o[2] = s.bodies.iter().filter(|(_, b)| b.is_dynamic() && !b.is_sleeping()).count() as u32;
        Ok(())
    })
}

/// For tests: panics inside a call holding the world (checks panic capture and poisoning).
#[no_mangle]
pub unsafe extern "C" fn dirt_debug_panic(w: *mut DirtPhysics) -> DirtStatus {
    with_world!(w, |_s| { panic!("dirt_debug_panic") })
}
