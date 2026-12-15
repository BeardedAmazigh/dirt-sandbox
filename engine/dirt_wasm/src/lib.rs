#![allow(clippy::missing_safety_doc)]
//! The simulation core's browser build: a plain C-ABI WebAssembly module (no bindings generator,
//! no JS glue to ship). `src/sim/rustSlab.ts` loads it in each soil worker thread.
//!
//! The slab's arrays live in the module's own memory; the worker reads and writes them in place
//! through typed-array views at the pointers below (so grain state is never copied to and fro
//! beyond what the JavaScript solver already did). Any call that can allocate (`ensure`,
//! `gather`, the `*_buf` calls) may grow the memory, after which the worker renews its views.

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
