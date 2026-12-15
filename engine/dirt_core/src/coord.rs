//! The soil threads' coordinator (stage 4.2): a one-to-one port of `coordinate()` and its helpers in
//! `src/sim/grainWorker.ts`. Thread 0 keeps every grain, applies the game's edits, and each step
//! cuts the grains into slabs (one per thread with work enough), lists each slab's ghosts, and packs
//! every slab's grains; after the threads have solved, it gathers their grains back.
//!
//! Same arithmetic as the TypeScript (see slab.rs), so it makes the same cuts and the same slabs,
//! bit for bit. `js::hypot` is V8's Math.hypot (Chrome, Edge, Electron).
//!
//! The plan for a step is written as integers into `plan`, for the worker to send on:
//!   T, then for each slab k: m, g, nRecv, (from, count) × nRecv, nSend, (to, count, local index × count) × nSend
//! and each slab's grains (own then ghosts; x, y, z, age, vx, vy, vz, 0 each) one after another into `state`.

use crate::js;
use crate::slab::REC;

pub const OP: usize = 12;
const OP_ADD: f32 = 1.0;
const OP_MOVE: f32 = 2.0;
const OP_SETV: f32 = 3.0;
const OP_SPILL: f32 = 4.0;
/** Fewest grains worth a thread of their own. */
const MIN_PER_THREAD: f64 = 400.0;
const BINS: usize = 2048;
/** A ghost's work, and a thread's syncing, against a solved grain's (for choosing how many threads). */
const GHOST_COST: f64 = 0.3;
const SYNC_COST: f64 = 120.0;
/** As PAIR_MARGIN in grainWorker.ts. */
const PAIR_MARGIN: f64 = 0.03;

/// What the coordinator needs of the solver's constants.
#[derive(Clone, Copy, Default)]
pub struct CoordParams {
    pub r: f64,
    pub v_max: f64,
    pub dv_max: f64,
}

/// The step's inputs (as the step message carries them).
#[derive(Clone, Copy, Default)]
pub struct StepIn {
    pub n: usize,
    pub h: f64,
    pub sub: usize,
    pub n_b: usize,
    pub n_bed: usize,
    pub bk_off: usize,
    pub n_ops: usize,
    pub ops_off: usize,
}

#[derive(Default)]
pub struct Coordinator {
    pub prm: CoordParams,
    /// Every grain: x, y, z, age | vx, vy, vz, 0.
    pub mx: Vec<f32>,
    pub mv: Vec<f32>,
    /// This step's records and edits (a copy of the step data).
    pub d: Vec<f32>,
    reach: Vec<f32>,
    hist: Vec<i32>,
    cum: Vec<i32>,
    bin_slab: Vec<i32>,
    /// Each slab's own grains (master indices), and ghosts[k][src].
    own: Vec<Vec<u32>>,
    ghosts: Vec<Vec<Vec<u32>>>,
    owner: Vec<u32>,
    local: Vec<u32>,
    pub plan: Vec<i32>,
    pub state: Vec<f32>,
    /// Where each slab's grains start in `state` (floats).
    pub state_at: Vec<usize>,
    /// The step's figures for the profiler: halo margin, fastest grain's reach, fastest solid's travel.
    pub margin: f64,
    pub reach_top: f64,
    pub solid: f64,
    /// A slab's results, copied in by the worker before `take_result`.
    pub res: Vec<f32>,
}

impl Coordinator {
    pub fn new(prm: CoordParams) -> Coordinator {
        Coordinator { prm, hist: vec![0; BINS], cum: vec![0; BINS + 1], bin_slab: vec![0; BINS], ..Default::default() }
    }

    /// Room for n grains (grows as `ensureMaster` does: the capacity never changes a result).
    pub fn ensure_master(&mut self, n: usize) {
        if self.mx.len() >= n * 4 {
            return;
        }
        let cap = n.max(self.mx.len() / 2).max(1024) * 4;
        self.mx.resize(cap, 0.0);
        self.mv.resize(cap, 0.0);
    }

    /// The game's edits to the grain list (grains added, moved down to fill a gap, given a velocity, spilling).
    pub fn apply_edits(&mut self, off: usize, n_ops: usize) {
        for k in 0..n_ops {
            let o = off + k * OP;
            let t = self.d[o];
            let (fi, fj) = (self.d[o + 1] as f64, self.d[o + 2] as f64);
            self.ensure_master(js::max(fi, fj) as usize + 1);
            let (i, j) = (fi as usize * 4, fj as usize * 4);
            let (mx, mv, d) = (&mut self.mx, &mut self.mv, &self.d);
            if t == OP_ADD {
                mx[i] = d[o + 4];
                mx[i + 1] = d[o + 5];
                mx[i + 2] = d[o + 6];
                mx[i + 3] = 0.0;
                mv[i] = d[o + 8];
                mv[i + 1] = d[o + 9];
                mv[i + 2] = d[o + 10];
                mv[i + 3] = 0.0;
            } else if t == OP_MOVE {
                for c in 0..4 {
                    mx[i + c] = mx[j + c];
                    mv[i + c] = mv[j + c];
                }
            } else if t == OP_SETV {
                mv[i] = d[o + 8];
                mv[i + 1] = d[o + 9];
                mv[i + 2] = d[o + 10];
            } else if t == OP_SPILL {
                let lim = d[o + 8] as f64;
                let h = js::hypot(&[mv[i] as f64, mv[i + 2] as f64]);
                if h > lim {
                    mv[i] = (mv[i] as f64 * (lim / h)) as f32;
                    mv[i + 2] = (mv[i + 2] as f64 * (lim / h)) as f32;
                }
                if mv[i + 1] as f64 > 0.0 {
                    mv[i + 1] = 0.0;
                }
            }
        }
    }

    /// How far the fastest point of any bucket or bed moves in the step (m).
    fn solid_travel(&self, s: &StepIn) -> f64 {
        let d = |i: usize| self.d[i] as f64;
        let recs = s.sub * (s.n_b + s.n_bed);
        let mut most = 0.0;
        for r in 0..recs {
            let o = s.bk_off + r * REC;
            let mut mv = js::hypot(&[d(o + 12) - d(o + 28), d(o + 13) - d(o + 29), d(o + 14) - d(o + 30)]);
            let mut turn = 0.0;
            for c in 0..3 {
                turn = js::max(turn, js::hypot(&[d(o + c * 4) - d(o + 16 + c * 4), d(o + c * 4 + 1) - d(o + 17 + c * 4), d(o + c * 4 + 2) - d(o + 18 + c * 4)]));
            }
            mv += turn * d(o + 51);
            if mv > most {
                most = mv;
            }
        }
        most * s.sub as f64
    }

    /// Cuts for T slabs: slab k covers bins [cut[k], cut[k + 1]).
    fn cuts_for(&self, n: usize, t: usize) -> Vec<usize> {
        let mut cut = vec![0usize; t + 1];
        let mut k = 1;
        let mut b = 0;
        while b < BINS && k < t {
            while k < t && self.cum[b + 1] as f64 >= (n * k) as f64 / t as f64 {
                cut[k] = b + 1;
                k += 1;
            }
            b += 1;
        }
        while k < t {
            cut[k] = BINS;
            k += 1;
        }
        cut[t] = BINS;
        cut
    }

    /// Edits, then the step's slabs for at most `threads` threads; returns how many slabs (T), 0 if no grains.
    pub fn plan_step(&mut self, s: &StepIn, threads: usize) -> usize {
        self.ensure_master(s.n);
        self.apply_edits(s.ops_off, s.n_ops);
        let n = s.n;
        self.plan.clear();
        self.state.clear();
        self.state_at.clear();
        if n == 0 {
            self.plan.push(0);
            return 0;
        }
        let CoordParams { r, v_max, dv_max } = self.prm;
        let t_step = s.h * s.sub as f64;
        let gain = dv_max * s.sub as f64;
        let s_tr = self.solid_travel(s);
        if self.reach.len() < n {
            let l = n.max(self.reach.len() * 2).max(1024);
            self.reach.resize(l, 0.0);
        }
        let (mut x0, mut x1, mut z0, mut z1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        let (mut reach_top, mut reach_sum) = (0.0f64, 0.0f64);
        for i in 0..n {
            let x = self.mx[i * 4] as f64;
            let z = self.mx[i * 4 + 2] as f64;
            if x < x0 {
                x0 = x;
            }
            if x > x1 {
                x1 = x;
            }
            if z < z0 {
                z0 = z;
            }
            if z > z1 {
                z1 = z;
            }
            let sp = js::hypot(&[self.mv[i * 4] as f64, self.mv[i * 4 + 1] as f64, self.mv[i * 4 + 2] as f64]);
            let rr = js::min(v_max, sp + gain) * t_step + s_tr;
            self.reach[i] = rr as f32;
            reach_sum += rr;
            if rr > reach_top {
                reach_top = rr;
            }
        }
        let base = 2.0 * r + PAIR_MARGIN + 0.01 + reach_top;
        let margin = base + reach_sum / n as f64;
        let ax = if x1 - x0 >= z1 - z0 { 0 } else { 2 };
        let lo = if ax == 0 { x0 } else { z0 };
        let span = js::max(1e-3, if ax == 0 { x1 - x0 } else { z1 - z0 });
        let bw = span / (BINS - 1) as f64;
        self.hist.fill(0);
        for i in 0..n {
            let b = js::min((BINS - 1) as f64, js::to_i32((self.mx[i * 4 + ax] as f64 - lo) / bw) as f64);
            self.hist[b as i32 as usize] += 1;
        }
        self.cum[0] = 0;
        for b in 0..BINS {
            self.cum[b + 1] = self.cum[b] + self.hist[b];
        }
        let bin_at = |c: f64| js::max(0.0, js::min(BINS as f64, ((c - lo) / bw).floor())) as usize;
        // As many threads as finish soonest.
        let mut t_n = 1usize;
        let mut cut = self.cuts_for(n, 1);
        let mut best = n as f64;
        let top = threads.min(1usize.max((n as f64 / MIN_PER_THREAD).floor() as usize));
        for t in 2..=top {
            let c = self.cuts_for(n, t);
            let mut worst = 0.0f64;
            for k in 0..t {
                let (a, b) = (c[k], c[k + 1]);
                let own = (self.cum[b] - self.cum[a]) as f64;
                let gh = (self.cum[a] - self.cum[bin_at(lo + a as f64 * bw - margin)])
                    + (self.cum[BINS.min(bin_at(lo + b as f64 * bw + margin) + 1)] - self.cum[b]);
                worst = js::max(worst, own + GHOST_COST * gh as f64);
            }
            let cost = worst + SYNC_COST * t as f64;
            if cost < best {
                best = cost;
                t_n = t;
                cut = c;
            }
        }
        let tt = t_n;
        for k2 in 0..tt {
            for b in cut[k2]..cut[k2 + 1] {
                self.bin_slab[b] = k2 as i32;
            }
        }
        let slab_lo = |k: usize| lo + cut[k] as f64 * bw;
        let slab_hi = |k: usize| lo + cut[k + 1] as f64 * bw;
        self.owner.resize(n, 0);
        self.local.resize(n, 0);
        self.own.resize_with(tt, Vec::new);
        for l in self.own.iter_mut().take(tt) {
            l.clear();
        }
        for i in 0..n {
            let b = js::min((BINS - 1) as f64, js::to_i32((self.mx[i * 4 + ax] as f64 - lo) / bw) as f64) as i32 as usize;
            let k = self.bin_slab[b] as usize;
            self.owner[i] = k as u32;
            self.local[i] = self.own[k].len() as u32;
            self.own[k].push(i as u32);
        }
        self.ghosts.resize_with(tt, Vec::new);
        for g in self.ghosts.iter_mut().take(tt) {
            g.resize_with(tt, Vec::new);
            for l in g.iter_mut() {
                l.clear();
            }
        }
        if tt > 1 {
            for i in 0..n {
                let c = self.mx[i * 4 + ax] as f64;
                let o = self.owner[i] as usize;
                let mg = base + self.reach[i] as f64;
                let mut k = o as isize - 1;
                while k >= 0 && c - mg < slab_hi(k as usize) {
                    self.ghosts[k as usize][o].push(i as u32);
                    k -= 1;
                }
                let mut k = o + 1;
                while k < tt && c + mg >= slab_lo(k) {
                    self.ghosts[k][o].push(i as u32);
                    k += 1;
                }
            }
        }
        // The plan and each slab's grains.
        self.plan.push(tt as i32);
        for k in 0..tt {
            let m = self.own[k].len();
            let g: usize = (0..tt).map(|src| self.ghosts[k][src].len()).sum();
            self.plan.push(m as i32);
            self.plan.push(g as i32);
            let recv: Vec<usize> = (0..tt).filter(|&src| !self.ghosts[k][src].is_empty()).collect();
            self.plan.push(recv.len() as i32);
            for &src in &recv {
                self.plan.push(src as i32);
                self.plan.push(self.ghosts[k][src].len() as i32);
            }
            let sends: Vec<usize> = (0..tt).filter(|&to| !self.ghosts[to][k].is_empty()).collect();
            self.plan.push(sends.len() as i32);
            for &to in &sends {
                self.plan.push(to as i32);
                self.plan.push(self.ghosts[to][k].len() as i32);
                for &i in &self.ghosts[to][k] {
                    self.plan.push(self.local[i as usize] as i32);
                }
            }
            self.state_at.push(self.state.len());
            let (mx, mv) = (&self.mx, &self.mv);
            let put = |st: &mut Vec<f32>, i: usize| {
                let o = i * 4;
                st.extend_from_slice(&[mx[o], mx[o + 1], mx[o + 2], mx[o + 3], mv[o], mv[o + 1], mv[o + 2], 0.0]);
            };
            for &i in &self.own[k] {
                put(&mut self.state, i as usize);
            }
            for &src in &recv {
                for &i in &self.ghosts[k][src] {
                    put(&mut self.state, i as usize);
                }
            }
        }
        self.margin = margin;
        self.reach_top = reach_top;
        self.solid = s_tr;
        tt
    }

    /// Slab k's solved grains (in `res`: x, y, z, age, vx, vy, vz, 0 each) back into the master copy.
    pub fn take_result(&mut self, k: usize) {
        let (mx, mv, res) = (&mut self.mx, &mut self.mv, &self.res);
        for (q, &i) in self.own[k].iter().enumerate() {
            let (a, o) = (q * 8, i as usize * 4);
            mx[o..o + 4].copy_from_slice(&res[a..a + 4]);
            mv[o..o + 3].copy_from_slice(&res[a + 4..a + 7]);
            mv[o + 3] = 0.0;
        }
    }
}
