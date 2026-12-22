//! dirt_core's grain slab solver (the browser's soil-thread kernel) behind a handle. The slab's
//! arrays are Rust's: the caller fills and reads them through views, without copies.
use crate::{guard, invalid, null, DirtStatus, R};
use dirt_core::ground::Ground;
use dirt_core::{Params, Slab};

pub struct DirtSlab { s: Slab, poisoned: bool }

/// The solver's parameters (the browser's `SlabParams`; see src/sim/grainSlab.ts).
#[repr(C)]
pub struct DirtSlabParams {
    pub r: f64, pub cell_s: f64, pub gy: f64, pub mu_s: f64, pub mu_k: f64, pub mu_g: f64,
    pub v_max: f64, pub v_fresh: f64, pub dv_max: f64, pub damp: f64, pub plate: f64, pub under_floor: f64,
    /// Ground grid: cells a side, vertices a side, cell size (m), half the map (m).
    pub t_n: f64, pub t_v: u32, pub t_cell: f64, pub t_half: f64,
}

// Which of the slab's arrays a view or resize names (a plain u32 from C, checked):
// 0 X, 1 P, 2 V (4 floats per grain), 3 H (whole-map heights; empty with tiles), 4 F (bucket shapes),
// 5 D (the step's records), 6 COARSE (the ground's coarse grid: every 8th vertex, fixed size).
const FX: u32 = 0; const FP: u32 = 1; const FV: u32 = 2; const FH: u32 = 3; const FF: u32 = 4; const FD: u32 = 5; const FC: u32 = 6;

/// Counts for the step: own grains, ghosts, buckets, beds, and where the records start in D.
#[repr(C)]
pub struct DirtSlabCounts { pub m: u32, pub g: u32, pub n_b: u32, pub n_bed: u32, pub bk_off: u32, pub bed_off: u32, pub bed_h_off: u32 }

unsafe fn get<'a>(p: *mut DirtSlab) -> Result<&'a mut DirtSlab, DirtStatus> {
    if p.is_null() { crate::set_error("slab is null"); return Err(DirtStatus::ErrNull); }
    Ok(&mut *p)
}
macro_rules! with_slab {
    ($p:expr, |$s:ident| $body:block) => {{
        let w = match get($p) { Ok(w) => w, Err(e) => return e };
        let poisoned: *mut bool = &mut w.poisoned;
        let $s = &mut w.s;
        guard(Some(&mut *poisoned), || $body)
    }};
}

fn params(p: &DirtSlabParams) -> Result<Params, crate::Fail> {
    if !(p.r > 0.0 && p.cell_s > 0.0 && p.t_n >= 1.0 && p.t_v >= 2 && p.t_cell > 0.0) { return Err(invalid("slab parameters out of range")); }
    Ok(Params { r: p.r, cell_s: p.cell_s, gy: p.gy, mu_s: p.mu_s, mu_k: p.mu_k, mu_g: p.mu_g, v_max: p.v_max, v_fresh: p.v_fresh,
        dv_max: p.dv_max, damp: p.damp, plate: p.plate, under_floor: p.under_floor, t_n: p.t_n, t_v: p.t_v as usize, t_cell: p.t_cell, t_half: p.t_half })
}

#[no_mangle]
pub unsafe extern "C" fn dirt_slab_new(p: *const DirtSlabParams, out: *mut *mut DirtSlab) -> DirtStatus {
    guard(None, || {
        if p.is_null() { return Err(null("params")); }
        if out.is_null() { return Err(null("out")); }
        let prm = params(&*p)?;
        let mut s = Slab::new(prm);
        s.ground = Ground::new(prm.t_n as usize);
        *out = Box::into_raw(Box::new(DirtSlab { s, poisoned: false }));
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn dirt_slab_free(p: *mut DirtSlab) {
    if !p.is_null() { let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| drop(Box::from_raw(p)))); }
}

/// Makes room for `n` grains (own + ghosts). Views of X, P and V taken before are then invalid.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_ensure(p: *mut DirtSlab, n: u32) -> DirtStatus {
    with_slab!(p, |s| { s.ensure(n as usize); Ok(()) })
}

/// Sizes H, F or D to `len` floats (contents kept up to the old length). Views taken before are then invalid.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_resize(p: *mut DirtSlab, f: u32, len: usize) -> DirtStatus {
    with_slab!(p, |s| {
        let v = match f { FH => &mut s.h, FF => &mut s.f, FD => &mut s.d,
            FX | FP | FV => return Err(invalid("only H, F and D are resized; X, P and V follow dirt_slab_ensure")),
            FC => return Err(invalid("the coarse grid has a fixed size")),
            k => return Err(invalid(format!("no slab field {k}"))) };
        v.resize(len, 0.0);
        Ok(())
    })
}

/// A view of one of the slab's arrays: `ptr` and `len` (floats) receive it. It stays valid until the
/// next dirt_slab_ensure / dirt_slab_resize on this slab, or its free.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_view(p: *mut DirtSlab, f: u32, ptr: *mut *mut f32, len: *mut usize) -> DirtStatus {
    with_slab!(p, |s| {
        if ptr.is_null() || len.is_null() { return Err(null("ptr / len")); }
        let v = match f { FX => &mut s.x, FP => &mut s.p, FV => &mut s.v, FH => &mut s.h, FF => &mut s.f, FD => &mut s.d,
            FC => &mut s.ground.coarse,
            k => return Err(invalid(format!("no slab field {k}"))) };
        *ptr = v.as_mut_ptr();
        *len = v.len();
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn dirt_slab_set_counts(p: *mut DirtSlab, c: *const DirtSlabCounts) -> DirtStatus {
    with_slab!(p, |s| {
        if c.is_null() { return Err(null("counts")); }
        let c = &*c;
        if (c.m + c.g) as usize > s.cap { return Err(invalid(format!("{} grains but room for {}: call dirt_slab_ensure", c.m + c.g, s.cap))); }
        s.m = c.m as usize; s.g = c.g as usize; s.n_b = c.n_b as usize; s.n_bed = c.n_bed as usize;
        s.bk_off = c.bk_off as usize; s.bed_off = c.bed_off as usize; s.bed_h_off = c.bed_h_off as usize;
        Ok(())
    })
}

fn check_records(s: &Slab) -> R {
    let recs = (s.n_b + s.n_bed) * dirt_core::REC;
    if (s.n_b + s.n_bed) > 0 && s.bk_off + recs > s.d.len() { return Err(invalid("the step's records run past D")); }
    if s.h.is_empty() && s.ground.loaded == 0 && s.m + s.g > 0 {
        return Err(invalid("no ground: give whole-map heights (H) or tiles"));
    }
    Ok(())
}

/// The solver's passes, as the browser's soil threads call them.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_predict(p: *mut DirtSlab, h: f64) -> DirtStatus { with_slab!(p, |s| { check_records(s)?; s.predict(h); Ok(()) }) }
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_build_hash(p: *mut DirtSlab) -> DirtStatus { with_slab!(p, |s| { s.build_hash(); Ok(()) }) }
/// Gathers neighbour pairs; `pairs` (may be null) receives how many.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_gather(p: *mut DirtSlab, margin: f64, pairs: *mut u32) -> DirtStatus {
    with_slab!(p, |s| { s.gather_neighbours(margin); if !pairs.is_null() { *pairs = s.np as u32; } Ok(()) })
}
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_contacts(p: *mut DirtSlab) -> DirtStatus { with_slab!(p, |s| { s.contacts(); Ok(()) }) }
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_boundary(p: *mut DirtSlab, sub: u32) -> DirtStatus { with_slab!(p, |s| { check_records(s)?; s.boundary(sub as usize); Ok(()) }) }
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_finish(p: *mut DirtSlab, h: f64) -> DirtStatus { with_slab!(p, |s| { s.finish(h); Ok(()) }) }

/// One whole substep for a slab with no halo to exchange: predict, hash, gather, `iters` × (contacts,
/// boundary), finish. The same passes in the same order as calling them one by one.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_substep(p: *mut DirtSlab, h: f64, sub: u32, iters: u32, margin: f64) -> DirtStatus {
    with_slab!(p, |s| {
        check_records(s)?;
        s.predict(h); s.build_hash(); s.gather_neighbours(margin);
        for _ in 0..iters { s.contacts(); s.boundary(sub as usize); }
        s.finish(h);
        Ok(())
    })
}

/// Ground tile k (64 × 64 cells, 65 × 65 vertices, row-major; tiles a side = ceil(cells / 64)):
/// `ptr` receives its storage, allocated if new, to fill in place.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_tile(p: *mut DirtSlab, k: u32, ptr: *mut *mut f32) -> DirtStatus {
    with_slab!(p, |s| {
        if ptr.is_null() { return Err(null("ptr")); }
        if k as usize >= s.ground.tiles.len() { return Err(invalid(format!("tile {k} of {}", s.ground.tiles.len()))); }
        *ptr = s.ground.tile_mut(k as usize).as_mut_ptr();
        Ok(())
    })
}
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_tile_drop(p: *mut DirtSlab, k: u32) -> DirtStatus {
    with_slab!(p, |s| {
        if k as usize >= s.ground.tiles.len() { return Err(invalid(format!("tile {k} of {}", s.ground.tiles.len()))); }
        s.ground.drop_tile(k as usize); Ok(())
    })
}
/// Ground reads that found no tile, and tiles loaded.
#[no_mangle]
pub unsafe extern "C" fn dirt_slab_ground_stats(p: *mut DirtSlab, misses: *mut u32, loaded: *mut u32) -> DirtStatus {
    with_slab!(p, |s| {
        if !misses.is_null() { *misses = s.ground.misses.get(); }
        if !loaded.is_null() { *loaded = s.ground.loaded as u32; }
        Ok(())
    })
}

/// Fills a slab from 8-float grain records (x, y, z, age, vx, vy, vz, 0), as the browser's soil threads do.
pub(crate) fn load(w: &mut DirtSlab, st: &[f32], m: usize, g: usize) {
    let s = &mut w.s;
    let l = m + g;
    s.ensure(l);
    s.m = m; s.g = g;
    for i in 0..l {
        let (a, o) = (i * 8, i * 4);
        s.x[o..o + 4].copy_from_slice(&st[a..a + 4]);
        s.v[o..o + 3].copy_from_slice(&st[a + 4..a + 7]);
        s.v[o + 3] = 0.0;
    }
}
/// A slab's own grains as 8-float records.
pub(crate) fn store(w: &DirtSlab, res: &mut Vec<f32>) {
    let s = &w.s;
    res.resize(s.m * 8, 0.0);
    for i in 0..s.m {
        let (a, o) = (i * 8, i * 4);
        res[a..a + 4].copy_from_slice(&s.x[o..o + 4]);
        res[a + 4..a + 7].copy_from_slice(&s.v[o..o + 3]);
        res[a + 7] = 0.0;
    }
}
