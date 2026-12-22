//! dirt_core's coordinator (the browser's soil thread 0: edits, slab planning, gathering).
use crate::{guard, invalid, null, DirtStatus};
use crate::slab::DirtSlab;
use dirt_core::coord::{CoordParams, Coordinator, StepIn};

pub struct DirtCoordinator { c: Coordinator, poisoned: bool }

// Which of the coordinator's arrays a view names (a plain u32 from C, checked): 0 D (the step's
// records and edits, f32), 1 the plan (i32: T, per slab m, g, nRecv, (from, count)*, nSend,
// (to, count, idx*)*), 2 every slab's grains (8 f32 each), 3 MX and 4 MV (the copy of every grain).

#[repr(C)]
pub struct DirtStep { pub n: u32, pub h: f64, pub sub: u32, pub n_b: u32, pub n_bed: u32, pub bk_off: u32, pub n_ops: u32, pub ops_off: u32 }

unsafe fn get<'a>(p: *mut DirtCoordinator) -> Result<&'a mut DirtCoordinator, DirtStatus> {
    if p.is_null() { crate::set_error("coordinator is null"); return Err(DirtStatus::ErrNull); }
    Ok(&mut *p)
}
macro_rules! with_coord {
    ($p:expr, |$c:ident| $body:block) => {{
        let w = match get($p) { Ok(w) => w, Err(e) => return e };
        let poisoned: *mut bool = &mut w.poisoned;
        let $c = &mut w.c;
        guard(Some(&mut *poisoned), || $body)
    }};
}

#[no_mangle]
pub unsafe extern "C" fn dirt_coord_new(r: f64, v_max: f64, dv_max: f64, out: *mut *mut DirtCoordinator) -> DirtStatus {
    guard(None, || {
        if out.is_null() { return Err(null("out")); }
        if !(r > 0.0 && v_max > 0.0 && dv_max >= 0.0) { return Err(invalid("coordinator parameters out of range")); }
        *out = Box::into_raw(Box::new(DirtCoordinator { c: Coordinator::new(CoordParams { r, v_max, dv_max }), poisoned: false }));
        Ok(())
    })
}
#[no_mangle]
pub unsafe extern "C" fn dirt_coord_free(p: *mut DirtCoordinator) {
    if !p.is_null() { let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| drop(Box::from_raw(p)))); }
}
/// Sizes D to `len` floats. Views of D taken before are then invalid.
#[no_mangle]
pub unsafe extern "C" fn dirt_coord_resize_d(p: *mut DirtCoordinator, len: usize) -> DirtStatus {
    with_coord!(p, |c| { c.d.resize(len, 0.0); Ok(()) })
}
/// A view of one of the coordinator's arrays (`ptr` receives f32* or i32*, `len` its element count),
/// valid until the next dirt_coord_* call that changes that array.
#[no_mangle]
pub unsafe extern "C" fn dirt_coord_view(p: *mut DirtCoordinator, f: u32, ptr: *mut *mut core::ffi::c_void, len: *mut usize) -> DirtStatus {
    with_coord!(p, |c| {
        if ptr.is_null() || len.is_null() { return Err(null("ptr / len")); }
        let (q, n) = match f {
            0 => (c.d.as_mut_ptr().cast(), c.d.len()),
            1 => (c.plan.as_mut_ptr().cast(), c.plan.len()),
            2 => (c.state.as_mut_ptr().cast(), c.state.len()),
            3 => (c.mx.as_mut_ptr().cast(), c.mx.len()),
            4 => (c.mv.as_mut_ptr().cast(), c.mv.len()),
            k => return Err(invalid(format!("no coordinator field {k}"))),
        };
        *ptr = q; *len = n;
        Ok(())
    })
}
/// Applies the step's edits and plans its slabs for at most `threads` threads; `slabs` receives how many (0: no grains).
#[no_mangle]
pub unsafe extern "C" fn dirt_coord_plan(p: *mut DirtCoordinator, s: *const DirtStep, threads: u32, slabs: *mut u32) -> DirtStatus {
    with_coord!(p, |c| {
        if s.is_null() || slabs.is_null() { return Err(null("step / slabs")); }
        let s = &*s;
        if threads == 0 { return Err(invalid("threads must be at least 1")); }
        let recs = (s.sub * (s.n_b + s.n_bed)) as usize * dirt_core::REC;
        if s.bk_off as usize + recs > c.d.len() || s.ops_off as usize + s.n_ops as usize * 12 > c.d.len() { return Err(invalid("records or edits run past D")); }
        let st = StepIn { n: s.n as usize, h: s.h, sub: s.sub as usize, n_b: s.n_b as usize, n_bed: s.n_bed as usize, bk_off: s.bk_off as usize, n_ops: s.n_ops as usize, ops_off: s.ops_off as usize };
        *slabs = c.plan_step(&st, threads as usize) as u32;
        Ok(())
    })
}
/// Where slab k's grains start in State (floats).
#[no_mangle]
pub unsafe extern "C" fn dirt_coord_state_at(p: *mut DirtCoordinator, k: u32, at: *mut usize) -> DirtStatus {
    with_coord!(p, |c| {
        if at.is_null() { return Err(null("at")); }
        *at = *c.state_at.get(k as usize).ok_or_else(|| invalid(format!("no slab {k}")))?;
        Ok(())
    })
}
/// Loads slab k's grains (own + ghosts) from the plan into a slab, without leaving Rust.
#[no_mangle]
pub unsafe extern "C" fn dirt_coord_load_slab(p: *mut DirtCoordinator, s: *mut DirtSlab, k: u32, m: u32, g: u32) -> DirtStatus {
    if s.is_null() { crate::set_error("slab is null"); return DirtStatus::ErrNull; }
    with_coord!(p, |c| {
        let at = *c.state_at.get(k as usize).ok_or_else(|| invalid(format!("no slab {k}")))?;
        let l = (m + g) as usize;
        if at + l * 8 > c.state.len() { return Err(invalid("m + g run past the plan's grains")); }
        crate::slab::load(&mut *s, &c.state[at..at + l * 8], m as usize, g as usize);
        Ok(())
    })
}
/// Takes slab k's own grains back from a slab into the copy of every grain, without leaving Rust.
#[no_mangle]
pub unsafe extern "C" fn dirt_coord_take_slab(p: *mut DirtCoordinator, s: *mut DirtSlab, k: u32) -> DirtStatus {
    if s.is_null() { crate::set_error("slab is null"); return DirtStatus::ErrNull; }
    with_coord!(p, |c| {
        if k as usize >= c.state_at.len() { return Err(invalid(format!("no slab {k}"))); }
        crate::slab::store(&*s, &mut c.res);
        c.take_result(k as usize);
        Ok(())
    })
}
