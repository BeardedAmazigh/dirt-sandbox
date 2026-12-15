#![allow(clippy::missing_safety_doc)]
//! The simulation core's browser build: a plain C-ABI WebAssembly module (no bindings generator,
//! no JS glue to ship). `src/sim/rustSlab.ts` loads it in each soil worker thread.
//!
//! The slab's arrays live in the module's own memory; the worker reads and writes them in place
//! through typed-array views at the pointers below (so grain state is never copied to and fro
//! beyond what the JavaScript solver already did). Any call that can allocate (`ensure`,
//! `gather`, the `*_buf` calls) may grow the memory, after which the worker renews its views.

use dirt_core::ground::{Ground, TV};
use dirt_core::coord::{CoordParams, Coordinator, StepIn};
use dirt_core::{Params, Slab};

/// A new slab. The pointer is the handle every other call takes.
#[no_mangle]
pub extern "C" fn slab_new() -> *mut Slab {
    Box::into_raw(Box::new(Slab::new(Params::default())))
}

#[no_mangle]
pub unsafe extern "C" fn slab_free(s: *mut Slab) {
    drop(Box::from_raw(s));
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn slab_params(
    s: *mut Slab,
    r: f64,
    cell_s: f64,
    gy: f64,
    mu_s: f64,
    mu_k: f64,
    mu_g: f64,
    v_max: f64,
    v_fresh: f64,
    dv_max: f64,
    damp: f64,
    plate: f64,
    under_floor: f64,
    t_n: f64,
    t_v: u32,
    t_cell: f64,
    t_half: f64,
) {
    (*s).prm = Params { r, cell_s, gy, mu_s, mu_k, mu_g, v_max, v_fresh, dv_max, damp, plate, under_floor, t_n, t_v: t_v as usize, t_cell, t_half };
    (*s).ground = Ground::new(t_n as usize);
}

// ---- the ground window (stage 4.1): used when no whole-map heights were given (slab_h_buf never called)

/// Tile k (row-major, tiles a side = ceil(cells / 64)): its 65 x 65 vertices, allocated if new, to fill in place.
#[no_mangle]
pub unsafe extern "C" fn slab_tile(s: *mut Slab, k: u32) -> *mut f32 {
    (*s).ground.tile_mut(k as usize).as_mut_ptr()
}
#[no_mangle]
pub unsafe extern "C" fn slab_tile_drop(s: *mut Slab, k: u32) {
    (*s).ground.drop_tile(k as usize)
}
/// Floats in a tile.
#[no_mangle]
pub extern "C" fn slab_tile_len() -> u32 {
    (TV * TV) as u32
}
/// The coarse fallback grid (every 8th vertex, (cells / 8 + 1)^2 floats), to fill in place.
#[no_mangle]
pub unsafe extern "C" fn slab_coarse(s: *mut Slab) -> *mut f32 {
    (*s).ground.coarse.as_mut_ptr()
}
#[no_mangle]
pub unsafe extern "C" fn slab_coarse_len(s: *mut Slab) -> u32 {
    (*s).ground.coarse.len() as u32
}
/// Ground reads that found no tile loaded (and used the coarse grid) since the start.
#[no_mangle]
pub unsafe extern "C" fn slab_ground_misses(s: *mut Slab) -> u32 {
    (*s).ground.misses.get()
}
#[no_mangle]
pub unsafe extern "C" fn slab_tiles_loaded(s: *mut Slab) -> u32 {
    (*s).ground.loaded as u32
}

/// Room for n grains (own and ghosts); returns the capacity.
#[no_mangle]
pub unsafe extern "C" fn slab_ensure(s: *mut Slab, n: u32) -> u32 {
    (*s).ensure(n as usize);
    (*s).cap as u32
}

#[no_mangle]
pub unsafe extern "C" fn slab_x(s: *mut Slab) -> *mut f32 {
    (*s).x.as_mut_ptr()
}
#[no_mangle]
pub unsafe extern "C" fn slab_p(s: *mut Slab) -> *mut f32 {
    (*s).p.as_mut_ptr()
}
#[no_mangle]
pub unsafe extern "C" fn slab_v(s: *mut Slab) -> *mut f32 {
    (*s).v.as_mut_ptr()
}

fn sized(v: &mut Vec<f32>, len: usize) -> *mut f32 {
    if v.len() != len {
        // Never shrink: a step's records come every step, at about the same size.
        if v.len() < len {
            v.resize(len, 0.0);
        } else {
            v.truncate(len);
        }
    }
    v.as_mut_ptr()
}

/// The ground heights (vertices a side squared), the bucket shapes, this step's records: each
/// sized to len floats; the worker fills them in place.
#[no_mangle]
pub unsafe extern "C" fn slab_h_buf(s: *mut Slab, len: u32) -> *mut f32 {
    sized(&mut (*s).h, len as usize)
}
#[no_mangle]
pub unsafe extern "C" fn slab_f_buf(s: *mut Slab, len: u32) -> *mut f32 {
    sized(&mut (*s).f, len as usize)
}
#[no_mangle]
pub unsafe extern "C" fn slab_d_buf(s: *mut Slab, len: u32) -> *mut f32 {
    sized(&mut (*s).d, len as usize)
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn slab_counts(s: *mut Slab, m: u32, g: u32, n_b: u32, n_bed: u32, bk_off: u32, bed_off: u32, bed_h_off: u32) {
    let s = &mut *s;
    s.m = m as usize;
    s.g = g as usize;
    s.n_b = n_b as usize;
    s.n_bed = n_bed as usize;
    s.bk_off = bk_off as usize;
    s.bed_off = bed_off as usize;
    s.bed_h_off = bed_h_off as usize;
}

#[no_mangle]
pub unsafe extern "C" fn slab_predict(s: *mut Slab, h: f64) {
    (*s).predict(h)
}
#[no_mangle]
pub unsafe extern "C" fn slab_build_hash(s: *mut Slab) {
    (*s).build_hash()
}
/// Returns the number of pairs gathered.
#[no_mangle]
pub unsafe extern "C" fn slab_gather(s: *mut Slab, margin: f64) -> u32 {
    (*s).gather_neighbours(margin);
    (*s).np as u32
}
#[no_mangle]
pub unsafe extern "C" fn slab_contacts(s: *mut Slab) {
    (*s).contacts()
}
#[no_mangle]
pub unsafe extern "C" fn slab_boundary(s: *mut Slab, sub: u32) {
    (*s).boundary(sub as usize)
}
#[no_mangle]
pub unsafe extern "C" fn slab_finish(s: *mut Slab, h: f64) {
    (*s).finish(h)
}

/// One whole solver iteration (contacts then solids), for callers with no halo to exchange.
#[no_mangle]
pub unsafe extern "C" fn slab_iterate(s: *mut Slab, sub: u32) {
    (*s).contacts();
    (*s).boundary(sub as usize)
}

// ---- the coordinator (stage 4.2): thread 0's edits, slab cutting, ghosts, packing and gathering

#[no_mangle]
pub extern "C" fn coord_new(r: f64, v_max: f64, dv_max: f64) -> *mut Coordinator {
    Box::into_raw(Box::new(Coordinator::new(CoordParams { r, v_max, dv_max })))
}
/// The step data (records and edits), len floats, to fill in place.
#[no_mangle]
pub unsafe extern "C" fn coord_d_buf(c: *mut Coordinator, len: u32) -> *mut f32 {
    sized(&mut (*c).d, len as usize)
}
/// Apply the step's edits and plan its slabs for at most `threads` threads: returns how many slabs.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn coord_plan(c: *mut Coordinator, n: u32, h: f64, sub: u32, n_b: u32, n_bed: u32, bk_off: u32, n_ops: u32, ops_off: u32, threads: u32) -> u32 {
    let s = StepIn { n: n as usize, h, sub: sub as usize, n_b: n_b as usize, n_bed: n_bed as usize, bk_off: bk_off as usize, n_ops: n_ops as usize, ops_off: ops_off as usize };
    (*c).plan_step(&s, threads as usize) as u32
}
#[no_mangle]
pub unsafe extern "C" fn coord_plan_ptr(c: *mut Coordinator) -> *const i32 {
    (*c).plan.as_ptr()
}
#[no_mangle]
pub unsafe extern "C" fn coord_plan_len(c: *mut Coordinator) -> u32 {
    (*c).plan.len() as u32
}
#[no_mangle]
pub unsafe extern "C" fn coord_state_ptr(c: *mut Coordinator) -> *const f32 {
    (*c).state.as_ptr()
}
/// Where slab k's grains start in the state (floats).
#[no_mangle]
pub unsafe extern "C" fn coord_state_at(c: *mut Coordinator, k: u32) -> u32 {
    (&(*c).state_at)[k as usize] as u32
}
/// Slab k's grains straight into a slab of the same module (no copy through JavaScript).
#[no_mangle]
pub unsafe extern "C" fn coord_load_slab(c: *mut Coordinator, s: *mut Slab, k: u32, m: u32, g: u32) {
    let (c, s) = (&*c, &mut *s);
    let l = (m + g) as usize;
    s.ensure(l);
    s.m = m as usize;
    s.g = g as usize;
    let st = &c.state[c.state_at[k as usize]..c.state_at[k as usize] + l * 8];
    for i in 0..l {
        let (a, o) = (i * 8, i * 4);
        s.x[o..o + 4].copy_from_slice(&st[a..a + 4]);
        s.v[o..o + 3].copy_from_slice(&st[a + 4..a + 7]);
        s.v[o + 3] = 0.0;
    }
}
/// Room for a slab's results (len floats), to fill in place before coord_take.
#[no_mangle]
pub unsafe extern "C" fn coord_res_buf(c: *mut Coordinator, len: u32) -> *mut f32 {
    sized(&mut (*c).res, len as usize)
}
#[no_mangle]
pub unsafe extern "C" fn coord_take(c: *mut Coordinator, k: u32) {
    (*c).take_result(k as usize)
}
/// Slab k's own grains straight from a slab of the same module into the master copy.
#[no_mangle]
pub unsafe extern "C" fn coord_take_slab(c: *mut Coordinator, s: *mut Slab, k: u32) {
    let (c, s) = (&mut *c, &*s);
    let m = s.m;
    c.res.resize(m * 8, 0.0);
    for i in 0..m {
        let (a, o) = (i * 8, i * 4);
        c.res[a..a + 4].copy_from_slice(&s.x[o..o + 4]);
        c.res[a + 4..a + 7].copy_from_slice(&s.v[o..o + 3]);
        c.res[a + 7] = 0.0;
    }
    c.take_result(k as usize)
}
#[no_mangle]
pub unsafe extern "C" fn coord_mx(c: *mut Coordinator) -> *const f32 {
    (*c).mx.as_ptr()
}
#[no_mangle]
pub unsafe extern "C" fn coord_mv(c: *mut Coordinator) -> *const f32 {
    (*c).mv.as_ptr()
}
#[no_mangle]
pub unsafe extern "C" fn coord_capacity(c: *mut Coordinator) -> u32 {
    ((*c).mx.len() / 4) as u32
}
/// The step's halo margin, the fastest grain's reach, the fastest solid's travel (m).
#[no_mangle]
pub unsafe extern "C" fn coord_figure(c: *mut Coordinator, which: u32) -> f64 {
    match which {
        0 => (*c).margin,
        1 => (*c).reach_top,
        _ => (*c).solid,
    }
}

/// `Math.hypot` of the first n of (a, b, c), as the core computes it (for the equivalence check).
#[no_mangle]
pub extern "C" fn js_hypot(a: f64, b: f64, c: f64, n: u32) -> f64 {
    dirt_core::js::hypot(&[a, b, c][..n.min(3) as usize])
}
