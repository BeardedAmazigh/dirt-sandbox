//! One worker thread's slab of the soil grains: a one-to-one port of `src/sim/grainSlab.ts`.
//!
//! A slab holds its own grains (local 0..m-1) and, after them, ghosts (m..m+g-1): copies of the
//! neighbouring slabs' grains near its edges. Only own grains are moved here; between iterations
//! the worker exchanges ghost positions with the other threads (src/sim/grainWorker.ts).
//!
//! Arithmetic: every value is read from its f32 array into f64, computed in f64 in the same order
//! as the TypeScript, and stored back as f32, so the two solvers agree bit for bit. Where JavaScript
//! and Rust differ (Math.min/max/sign with NaN or -0, `| 0`, out-of-range typed-array reads) the
//! helpers in `js.rs` give JavaScript's answer.

use crate::ground::Ground;
use crate::js;

/// Floats per bucket or bed record in the step data (src/sim/grainLayout.ts REC).
pub const REC: usize = 68;
const HS: usize = 1 << 15;

/// The own cell, then the 13 neighbour cells whose offset is lexicographically positive.
const HALF: [[i32; 3]; 14] = {
    let mut o = [[0i32; 3]; 14];
    let mut n = 1;
    let mut a = -1;
    while a <= 1 {
        let mut b = -1;
        while b <= 1 {
            let mut c = -1;
            while c <= 1 {
                if a > 0 || (a == 0 && (b > 0 || (b == 0 && c > 0))) {
                    o[n] = [a, b, c];
                    n += 1;
                }
                c += 1;
            }
            b += 1;
        }
        a += 1;
    }
    o
};

#[inline(always)]
fn hashc(x: i32, y: i32, z: i32) -> usize {
    ((x.wrapping_mul(73856093) ^ y.wrapping_mul(19349663) ^ z.wrapping_mul(83492791)) as u32 as usize) & (HS - 1)
}

/// The solver's constants (SlabParams in grainSlab.ts).
#[derive(Clone, Copy, Debug, Default)]
pub struct Params {
    pub r: f64,
    pub cell_s: f64,
    pub gy: f64,
    pub mu_s: f64,
    pub mu_k: f64,
    pub mu_g: f64,
    pub v_max: f64,
    pub v_fresh: f64,
    pub dv_max: f64,
    pub damp: f64,
    pub plate: f64,
    pub under_floor: f64,
    /// Ground: cells a side, vertices a side, cell size, half the map size.
    pub t_n: f64,
    pub t_v: usize,
    pub t_cell: f64,
    pub t_half: f64,
}

pub struct Slab {
    pub prm: Params,
    pub cap: usize,
    /// Positions (w: age) | positions at the substep's start (w: speed before the solve) | velocities.
    pub x: Vec<f32>,
    pub p: Vec<f32>,
    pub v: Vec<f32>,
    cell: Vec<i32>,
    hh: Vec<u32>,
    sorted: Vec<i32>,
    cnt: Vec<u32>,
    start: Vec<u32>,
    fillp: Vec<u32>,
    /// Each hash cell's [start, end) in `sorted`, side by side (one memory read per lookup).
    span: Vec<[u32; 2]>,
    /// Own grains, then ghosts.
    pub m: usize,
    pub g: usize,
    /// Bucket shapes, this step's records, ground heights.
    pub f: Vec<f32>,
    pub d: Vec<f32>,
    /// The whole map's heights (vertices a side squared), or empty: then `ground`'s tiles.
    pub h: Vec<f32>,
    pub ground: Ground,
    pub n_b: usize,
    pub n_bed: usize,
    pub bk_off: usize,
    pub bed_off: usize,
    pub bed_h_off: usize,
    /// Pairs gathered (pa[k], pb[k], k < np).
    pub np: usize,
    pa: Vec<i32>,
    pb: Vec<i32>,
    /// Positions and cells in hash order, for gathering.
    sx: Vec<[f32; 3]>,
    sc: Vec<[i32; 3]>,
}

/// The grain being solved by boundary() and a solid's contact (local point, normal, depth).
struct Probe {
    x: [f64; 3],
    p: [f64; 3],
    loc: [f64; 3],
    nrm: [f64; 3],
}

impl Slab {
    pub fn new(prm: Params) -> Slab {
        Slab {
            prm,
            cap: 0,
            x: Vec::new(),
            p: Vec::new(),
            v: Vec::new(),
            cell: Vec::new(),
            hh: Vec::new(),
            sorted: Vec::new(),
            cnt: vec![0; HS],
            start: vec![0; HS],
            fillp: vec![0; HS],
            span: vec![[0; 2]; HS],
            m: 0,
            g: 0,
            f: vec![0.0; 16],
            d: vec![0.0; 16],
            h: Vec::new(),
            ground: Ground::new(prm.t_n as usize),
            n_b: 0,
            n_bed: 0,
            bk_off: 0,
            bed_off: 0,
            bed_h_off: 0,
            np: 0,
            pa: vec![0; 4096],
            pb: vec![0; 4096],
            sx: Vec::new(),
            sc: Vec::new(),
        }
    }

    pub fn ensure(&mut self, n: usize) {
        if n <= self.cap {
            return;
        }
        let cap = n.max((self.cap as f64 * 1.5).ceil() as usize).max(1024);
        self.x.resize(cap * 4, 0.0);
        self.p.resize(cap * 4, 0.0);
        self.v.resize(cap * 4, 0.0);
        self.cell = vec![0; cap * 3];
        self.hh = vec![0; cap];
        self.sorted = vec![0; cap];
        self.cap = cap;
    }

    /// Gravity and damping, then each grain moves on at its velocity (own grains and ghosts alike).
    pub fn predict(&mut self, h: f64) {
        let (gy, damp) = (self.prm.gy, self.prm.damp);
        let l = self.m + self.g;
        let (x, p, v) = (&mut self.x[..l * 4], &mut self.p[..l * 4], &mut self.v[..l * 4]);
        for i in 0..l {
            let o = i * 4;
            let vx = v[o] as f64 * damp;
            let vy = (v[o + 1] as f64 + gy * h) * damp;
            let vz = v[o + 2] as f64 * damp;
            let (x0, y0, z0) = (x[o] as f64, x[o + 1] as f64, x[o + 2] as f64);
            p[o] = x0 as f32;
            p[o + 1] = y0 as f32;
            p[o + 2] = z0 as f32;
            p[o + 3] = (vx * vx + vy * vy + vz * vz).sqrt() as f32;
            x[o] = (x0 + vx * h) as f32;
            x[o + 1] = (y0 + vy * h) as f32;
            x[o + 2] = (z0 + vz * h) as f32;
            v[o] = vx as f32;
            v[o + 1] = vy as f32;
            v[o + 2] = vz as f32;
            v[o + 3] = 0.0;
        }
    }

    /// Spatial hash of every grain here (a counting sort by cell).
    pub fn build_hash(&mut self) {
        let cs = self.prm.cell_s;
        let l = self.m + self.g;
        self.cnt.fill(0);
        for i in 0..l {
            let cx = js::to_i32((self.x[i * 4] as f64 / cs).floor());
            let cy = js::to_i32((self.x[i * 4 + 1] as f64 / cs).floor());
            let cz = js::to_i32((self.x[i * 4 + 2] as f64 / cs).floor());
            self.cell[i * 3] = cx;
            self.cell[i * 3 + 1] = cy;
            self.cell[i * 3 + 2] = cz;
            let k = hashc(cx, cy, cz);
            self.hh[i] = k as u32;
            self.cnt[k] += 1;
        }
        let mut run = 0u32;
        for k in 0..HS {
            self.start[k] = run;
            self.fillp[k] = run;
            self.span[k] = [run, run + self.cnt[k]];
            run += self.cnt[k];
        }
        for i in 0..l {
            let k = self.hh[i] as usize;
            self.sorted[self.fillp[k] as usize] = i as i32;
            self.fillp[k] += 1;
        }
    }

    /// Every pair within touching distance plus `margin` with at least one own grain, each pair once.
    ///
    /// The same pairs in the same order as the TypeScript (each grain in hash order, then the 14
    /// cells, then each cell's grains in hash order); it reads positions and cells from copies laid
    /// out in that order (`sx`, `sc`), so a cell's grains sit side by side in memory.
    pub fn gather_neighbours(&mut self, margin: f64) {
        let l = self.m + self.g;
        let m = self.m as i32;
        let reach = 2.0 * self.prm.r + margin;
        let r2 = reach * reach;
        self.sx.resize(l, [0.0; 3]);
        self.sc.resize(l, [0; 3]);
        for q in 0..l {
            let i = self.sorted[q] as usize;
            self.sx[q] = [self.x[i * 4], self.x[i * 4 + 1], self.x[i * 4 + 2]];
            self.sc[q] = [self.cell[i * 3], self.cell[i * 3 + 1], self.cell[i * 3 + 2]];
        }
        let mut np = 0usize;
        let (sx, sc, span, sorted) = (&self.sx[..l], &self.sc[..l], &self.span, &self.sorted[..l]);
        let (pa, pb) = (&mut self.pa, &mut self.pb);
        // The 14 cells' spans, kept while consecutive grains share a cell (as they mostly do in hash order).
        let mut spans = [[0u32; 2]; 14];
        let mut cells = [[0i32; 3]; 14];
        let mut last: Option<[i32; 3]> = None;
        for q0 in 0..l {
            let i = sorted[q0];
            let [xi, yi, zi] = sx[q0];
            let (xi, yi, zi) = (xi as f64, yi as f64, zi as f64);
            let ci = sc[q0];
            if last != Some(ci) {
                for (t, off) in HALF.iter().enumerate() {
                    let cc = [ci[0].wrapping_add(off[0]), ci[1].wrapping_add(off[1]), ci[2].wrapping_add(off[2])];
                    cells[t] = cc;
                    spans[t] = span[hashc(cc[0], cc[1], cc[2])];
                }
                last = Some(ci);
            }
            for t in 0..14 {
                let cc = cells[t];
                let st = if t == 0 { q0 + 1 } else { spans[t][0] as usize };
                let en = spans[t][1] as usize;
                for q in st..en {
                    let j = sorted[q];
                    if i >= m && j >= m {
                        continue;
                    }
                    if sc[q] != cc {
                        continue;
                    }
                    let [xj, yj, zj] = sx[q];
                    let dx = xj as f64 - xi;
                    let dy = yj as f64 - yi;
                    let dz = zj as f64 - zi;
                    if dx * dx + dy * dy + dz * dz >= r2 {
                        continue;
                    }
                    if np >= pa.len() {
                        let n2 = pa.len() * 2;
                        pa.resize(n2, 0);
                        pb.resize(n2, 0);
                    }
                    pa[np] = i;
                    pb[np] = j;
                    np += 1;
                }
            }
        }
        self.np = np;
    }

    /// Grain on grain: non-penetration plus static / kinetic friction, pair by pair (Gauss-Seidel).
    ///
    /// Each pair's two grains are held in f32 locals between its updates: the same values the
    /// TypeScript reads back from its Float32Array after each write, so the results are identical.
    pub fn contacts(&mut self) {
        let m = self.m;
        let (r, mu_s, mu_k) = (self.prm.r, self.prm.mu_s, self.prm.mu_k);
        let d0 = 2.0 * r;
        let d02 = d0 * d0;
        let np = self.np;
        let x = &mut self.x[..];
        let p = &self.p[..];
        let (pa, pb) = (&self.pa[..np], &self.pb[..np]);
        // Every index below is a grain gathered by gather_neighbours (< m + g <= cap); checked once here.
        let lim = (x.len().min(p.len()) / 4) as i32;
        assert!(pa.iter().chain(pb.iter()).all(|&k| k >= 0 && k < lim));
        for q in 0..np {
            let (i, j) = unsafe { (*pa.get_unchecked(q) as usize, *pb.get_unchecked(q) as usize) };
            let (ii, jj) = (i * 4, j * 4);
            unsafe {
                let gx = |k: usize| *x.get_unchecked(k);
                let (mut xi, mut yi, mut zi) = (gx(ii), gx(ii + 1), gx(ii + 2));
                let (mut xj, mut yj, mut zj) = (gx(jj), gx(jj + 1), gx(jj + 2));
                let mut dx = xj as f64 - xi as f64;
                let mut dy = yj as f64 - yi as f64;
                let mut dz = zj as f64 - zi as f64;
                let d2 = dx * dx + dy * dy + dz * dz;
                if d2 >= d02 || d2 < 1e-12 {
                    continue;
                }
                let d = d2.sqrt();
                dx /= d;
                dy /= d;
                dz /= d;
                let pen = d0 - d;
                let hp = pen * 0.5;
                let own_i = i < m;
                let own_j = j < m;
                if own_i {
                    xi = (xi as f64 - dx * hp) as f32;
                    yi = (yi as f64 - dy * hp) as f32;
                    zi = (zi as f64 - dz * hp) as f32;
                }
                if own_j {
                    xj = (xj as f64 + dx * hp) as f32;
                    yj = (yj as f64 + dy * hp) as f32;
                    zj = (zj as f64 + dz * hp) as f32;
                }
                let gp = |k: usize| *p.get_unchecked(k) as f64;
                let mut rx = (xj as f64 - gp(jj)) - (xi as f64 - gp(ii));
                let mut ry = (yj as f64 - gp(jj + 1)) - (yi as f64 - gp(ii + 1));
                let mut rz = (zj as f64 - gp(jj + 2)) - (zi as f64 - gp(ii + 2));
                let rn = rx * dx + ry * dy + rz * dz;
                rx -= rn * dx;
                ry -= rn * dy;
                rz -= rn * dz;
                let rt = (rx * rx + ry * ry + rz * rz).sqrt();
                // As the TypeScript's `if (rt < 1e-9) continue`: a NaN slip still goes on to friction.
                #[allow(clippy::neg_cmp_op_on_partial_ord)]
                if !(rt < 1e-9) {
                    let k = if rt < mu_s * pen { 1.0 } else { js::min(1.0, (mu_k * pen) / rt) };
                    let (hx, hy, hz) = (rx * k * 0.5, ry * k * 0.5, rz * k * 0.5);
                    if own_i {
                        xi = (xi as f64 + hx) as f32;
                        yi = (yi as f64 + hy) as f32;
                        zi = (zi as f64 + hz) as f32;
                    }
                    if own_j {
                        xj = (xj as f64 - hx) as f32;
                        yj = (yj as f64 - hy) as f32;
                        zj = (zj as f64 - hz) as f32;
                    }
                }
                if own_i {
                    *x.get_unchecked_mut(ii) = xi;
                    *x.get_unchecked_mut(ii + 1) = yi;
                    *x.get_unchecked_mut(ii + 2) = zi;
                }
                if own_j {
                    *x.get_unchecked_mut(jj) = xj;
                    *x.get_unchecked_mut(jj + 1) = yj;
                    *x.get_unchecked_mut(jj + 2) = zj;
                }
            }
        }
    }

    // ---- solids (records as gpuStep writes them; matrices column-major)

    #[inline(always)]
    fn dv(&self, i: usize) -> f64 {
        self.d[i] as f64
    }

    /// Bucket record: distance to the bucket's steel at (y, z) in its frame.
    fn dist_at(&self, o: usize, y: f64, z: f64) -> f64 {
        let f = &self.f;
        let res = self.dv(o + 56);
        let fy = (y - self.dv(o + 54)) / res;
        let fz = (z - self.dv(o + 55)) / res;
        let iy = fy.floor();
        let iz = fz.floor();
        let gw = js::to_i32(self.dv(o + 57)) as f64;
        let gh = js::to_i32(self.dv(o + 58)) as f64;
        if iy < 0.0 || iz < 0.0 || iy >= gw - 1.0 || iz >= gh - 1.0 {
            return 1.0;
        }
        let ty = fy - iy;
        let tz = fz - iz;
        let c = js::to_i32(self.dv(o + 64)) as f64 + iz * gw + iy;
        (js::at(f, c) * (1.0 - ty) + js::at(f, c + 1.0) * ty) * (1.0 - tz)
            + (js::at(f, c + gw) * (1.0 - ty) + js::at(f, c + gw + 1.0) * ty) * tz
    }

    /// bit 1: inside the cavity; bit 2: inside the outline.
    fn mask_at(&self, o: usize, y: f64, z: f64) -> i32 {
        let res = self.dv(o + 56);
        let iy = ((y - self.dv(o + 54)) / res + 0.5).floor();
        let iz = ((z - self.dv(o + 55)) / res + 0.5).floor();
        let gw = js::to_i32(self.dv(o + 57)) as f64;
        let gh = js::to_i32(self.dv(o + 58)) as f64;
        if iy < 0.0 || iz < 0.0 || iy >= gw || iz >= gh {
            return 0;
        }
        js::to_i32(js::at(&self.f, js::to_i32(self.dv(o + 64)) as f64 + gw * gh + iz * gw + iy))
    }

    /// The nearest edge of the bucket's outline (not its mouth): (signed distance, normal y, normal z).
    fn push_out(&self, o: usize, y: f64, z: f64) -> (f64, f64, f64) {
        let f = &self.f;
        let mut best = 1e9;
        let (mut oy, mut oz) = (0.0, 0.0);
        let hn = js::to_i32(self.dv(o + 66));
        let ho = js::to_i32(self.dv(o + 65)) as f64;
        let me = js::to_i32(self.dv(o + 67));
        let mut e = 0i32;
        while e < hn {
            if e == me {
                e += 1;
                continue;
            }
            let e2 = (e + 1) % hn;
            let px = js::at(f, ho + 2.0 * e as f64);
            let py = js::at(f, ho + 2.0 * e as f64 + 1.0);
            let ey = js::at(f, ho + 2.0 * e2 as f64) - px;
            let ez = js::at(f, ho + 2.0 * e2 as f64 + 1.0) - py;
            let l = (ey * ey + ez * ez).sqrt();
            // `l < 1e-6` is false for NaN, as in the TypeScript
            if l < 1e-6 {
                e += 1;
                continue;
            }
            let ny = ez / l;
            let nz = -ey / l;
            let d = -((y - px) * ny + (z - py) * nz);
            if d < best {
                best = d;
                oy = ny;
                oz = nz;
            }
            e += 1;
        }
        (best, oy, oz)
    }

    /// Bed record: floor height at z (its ramp up to the tail).
    fn floor_at(&self, o: usize, z: f64) -> f64 {
        if z >= self.dv(o + 54) {
            return self.dv(o + 56);
        }
        self.dv(o + 56)
            + (self.dv(o + 57) - self.dv(o + 56)) * (self.dv(o + 54) - js::max(z, self.dv(o + 53)))
                / (self.dv(o + 54) - self.dv(o + 53))
    }

    fn heap_at(&self, o: usize, x: f64, z: f64) -> f64 {
        let nx = self.dv(o + 65);
        let nz = self.dv(o + 66);
        let fx = js::min(js::max((x + self.dv(o + 52)) / self.dv(o + 62) - 0.5, 0.0), nx - 1.0);
        let fz = js::min(js::max((z - self.dv(o + 53)) / self.dv(o + 63) - 0.5, 0.0), nz - 1.0);
        let x0 = js::min(nx - 2.0, fx.floor());
        let z0 = js::min(nz - 2.0, fz.floor());
        let tx = fx - x0;
        let tz = fz - z0;
        let n = js::to_i32(nx) as f64;
        let q = self.bed_h_off as f64 + js::to_i32(self.dv(o + 64)) as f64 + js::to_i32(z0) as f64 * n + js::to_i32(x0) as f64;
        let d = &self.d;
        (js::at(d, q) * (1.0 - tx) + js::at(d, q + 1.0) * tx) * (1.0 - tz)
            + (js::at(d, q + n) * (1.0 - tx) + js::at(d, q + n + 1.0) * tx) * tz
    }

    pub fn height_at(&self, x: f64, z: f64) -> f64 {
        let Params { t_n, t_v, t_cell, t_half, .. } = self.prm;
        let h = &self.h;
        let gx = js::min(js::max((x + t_half) / t_cell, 0.0), t_n - 1e-3);
        let gz = js::min(js::max((z + t_half) / t_cell, 0.0), t_n - 1e-3);
        let ix = gx.floor();
        let iz = gz.floor();
        let fx = gx - ix;
        let fz = gz - iz;
        let i = iz * t_v as f64 + ix;
        let tv = t_v as f64;
        // Tiles round the grains (stage 4.1): the same vertices, from the tile that holds the cell.
        if h.is_empty() && !gx.is_nan() && !gz.is_nan() {
            return match self.ground.quad(ix as usize, iz as usize) {
                Some([a, b, c, d]) => {
                    (a as f64 * (1.0 - fx) + b as f64 * fx) * (1.0 - fz) + (c as f64 * (1.0 - fx) + d as f64 * fx) * fz
                }
                None => {
                    self.ground.misses.set(self.ground.misses.get() + 1);
                    self.ground.coarse_at(gx, gz)
                }
            };
        }
        // Clamped to the grid, (ix, iz) and (ix + 1, iz + 1) are vertices: read them directly.
        if !gx.is_nan() && !gz.is_nan() && t_v as f64 == t_n + 1.0 && h.len() >= t_v * t_v {
            let i = i as usize;
            let g = |k: usize| h[k] as f64;
            return (g(i) * (1.0 - fx) + g(i + 1) * fx) * (1.0 - fz) + (g(i + t_v) * (1.0 - fx) + g(i + t_v + 1) * fx) * fz;
        }
        (js::at(h, i) * (1.0 - fx) + js::at(h, i + 1.0) * fx) * (1.0 - fz)
            + (js::at(h, i + tv) * (1.0 - fx) + js::at(h, i + tv + 1.0) * fx) * fz
    }

    /// After a solid pushed the grain to its point `loc` on the solid (in the record's frame): rub.
    fn rub(&self, s: &mut Probe, o: usize, pen: f64) {
        let d = |i: usize| self.d[i] as f64;
        let (mu_s, mu_k) = (self.prm.mu_s, self.prm.mu_k);
        let (lx, ly, lz) = (s.loc[0], s.loc[1], s.loc[2]);
        let wx = d(o) * lx + d(o + 4) * ly + d(o + 8) * lz + d(o + 12);
        let wy = d(o + 1) * lx + d(o + 5) * ly + d(o + 9) * lz + d(o + 13);
        let wz = d(o + 2) * lx + d(o + 6) * ly + d(o + 10) * lz + d(o + 14);
        let q = o + 16;
        let vx = d(q) * lx + d(q + 4) * ly + d(q + 8) * lz + d(q + 12);
        let vy = d(q + 1) * lx + d(q + 5) * ly + d(q + 9) * lz + d(q + 13);
        let vz = d(q + 2) * lx + d(q + 6) * ly + d(q + 10) * lz + d(q + 14);
        let n = s.nrm;
        let mut nx = d(o) * n[0] + d(o + 4) * n[1] + d(o + 8) * n[2];
        let mut ny = d(o + 1) * n[0] + d(o + 5) * n[1] + d(o + 9) * n[2];
        let mut nz = d(o + 2) * n[0] + d(o + 6) * n[1] + d(o + 10) * n[2];
        let nl = js::or1((nx * nx + ny * ny + nz * nz).sqrt());
        nx /= nl;
        ny /= nl;
        nz /= nl;
        s.x = [wx, wy, wz];
        let p = &mut s.p;
        let mut rx = (wx - p[0]) - (wx - vx);
        let mut ry = (wy - p[1]) - (wy - vy);
        let mut rz = (wz - p[2]) - (wz - vz);
        let rn = rx * nx + ry * ny + rz * nz;
        if rn > 0.0 {
            p[0] += nx * rn;
            p[1] += ny * rn;
            p[2] += nz * rn;
        }
        rx -= rn * nx;
        ry -= rn * ny;
        rz -= rn * nz;
        let rt = (rx * rx + ry * ry + rz * rz).sqrt();
        if rt < 1e-9 {
            return;
        }
        let kk = if rt < mu_s * pen { 1.0 } else { js::min(1.0, (mu_k * pen) / rt) };
        s.x[0] -= rx * kk;
        s.x[1] -= ry * kk;
        s.x[2] -= rz * kk;
    }

    /// Into the frame of the record at o (its inverse matrix at o + 32).
    fn to_local(&self, s: &mut Probe, o: usize) {
        let d = |i: usize| self.d[i] as f64;
        let q = o + 32;
        let x = s.x;
        s.loc[0] = d(q) * x[0] + d(q + 4) * x[1] + d(q + 8) * x[2] + d(q + 12);
        s.loc[1] = d(q + 1) * x[0] + d(q + 5) * x[1] + d(q + 9) * x[2] + d(q + 13);
        s.loc[2] = d(q + 2) * x[0] + d(q + 6) * x[1] + d(q + 10) * x[2] + d(q + 14);
    }

    /// Buckets, beds and the ground, for each own grain in turn (substep `sub`'s records).
    pub fn boundary(&mut self, sub: usize) {
        let Params { r, plate, under_floor, mu_k, mu_g, t_cell, .. } = self.prm;
        let mut s = Probe { x: [0.0; 3], p: [0.0; 3], loc: [0.0; 3], nrm: [0.0; 3] };
        for i in 0..self.m {
            let o4 = i * 4;
            s.x = [self.x[o4] as f64, self.x[o4 + 1] as f64, self.x[o4 + 2] as f64];
            s.p = [self.p[o4] as f64, self.p[o4 + 1] as f64, self.p[o4 + 2] as f64];
            let mut shield = false;
            for b in 0..self.n_b {
                let o = self.bk_off + (sub * self.n_b + b) * REC;
                let d = |i: usize| self.d[i] as f64;
                let ex = s.x[0] - d(o + 48);
                let ey = s.x[1] - d(o + 49);
                let ez = s.x[2] - d(o + 50);
                if ex * ex + ey * ey + ez * ez > d(o + 51) * d(o + 51) {
                    continue;
                }
                self.to_local(&mut s, o);
                let cx = d(o + 52);
                let half_w = d(o + 53);
                let w = half_w + plate;
                let ax = (s.loc[0] - cx).abs();
                if ax < half_w && (self.mask_at(o, s.loc[1], s.loc[2]) & 2) != 0 {
                    shield = true;
                }
                if ax > w + r
                    || s.loc[1] < d(o + 60) - r
                    || s.loc[1] > d(o + 61) + r
                    || s.loc[2] < d(o + 62) - r
                    || s.loc[2] > d(o + 63) + r
                {
                    continue;
                }
                s.nrm = [0.0; 3];
                let mut pen = 0.0;
                if ax < w {
                    let dd = self.dist_at(o, s.loc[1], s.loc[2]);
                    if dd < r {
                        let st = d(o + 56);
                        let mut gy = self.dist_at(o, s.loc[1] + st, s.loc[2]) - self.dist_at(o, s.loc[1] - st, s.loc[2]);
                        let mut gz = self.dist_at(o, s.loc[1], s.loc[2] + st) - self.dist_at(o, s.loc[1], s.loc[2] - st);
                        let gl = (gy * gy + gz * gz).sqrt();
                        if gl > 1e-6 {
                            gy /= gl;
                            gz /= gl;
                            let push = r - dd;
                            s.loc[1] += gy * push;
                            s.loc[2] += gz * push;
                            pen = push;
                            s.nrm = [0.0, gy, gz];
                        }
                    }
                }
                let mk = self.mask_at(o, s.loc[1], s.loc[2]);
                let in_prof = (mk & 1) != 0;
                let in_hull = (mk & 2) != 0;
                if d(o + 59) < 0.5 && in_hull && ax > half_w - r && ax < w + r {
                    let mut sgn = js::sign(s.loc[0] - cx);
                    if sgn == 0.0 {
                        sgn = 1.0;
                    }
                    let inside_side = ax < half_w + plate * 0.5;
                    let tgt = if inside_side { half_w - r } else { w + r };
                    let push = (ax - tgt).abs();
                    s.loc[0] = cx + sgn * tgt;
                    if push > pen {
                        pen = push;
                        s.nrm = [if inside_side { -sgn } else { sgn }, 0.0, 0.0];
                    }
                } else if in_hull && !in_prof && ax < half_w && self.dist_at(o, s.loc[1], s.loc[2]) >= r {
                    let (dd, py, pz) = self.push_out(o, s.loc[1], s.loc[2]);
                    if dd > 0.0 && dd < 0.5 {
                        s.loc[1] += py * (dd + r);
                        s.loc[2] += pz * (dd + r);
                        if dd + r > pen {
                            pen = dd + r;
                            s.nrm = [0.0, py, pz];
                        }
                    }
                }
                // `pen <= 0` is false for NaN, so a NaN depth still rubs, as in the TypeScript
                if pen <= 0.0 {
                    continue;
                }
                self.rub(&mut s, o, pen);
            }
            if !shield {
                for b in 0..self.n_bed {
                    let o = self.bed_off + (sub * self.n_bed + b) * REC;
                    let d = |i: usize| self.d[i] as f64;
                    let ex = s.x[0] - d(o + 48);
                    let ey = s.x[1] - d(o + 49);
                    let ez = s.x[2] - d(o + 50);
                    if ex * ex + ey * ey + ez * ez > d(o + 51) * d(o + 51) {
                        continue;
                    }
                    self.to_local(&mut s, o);
                    let half_w = d(o + 52);
                    let z_tail = d(o + 53);
                    let z_front = d(o + 55);
                    let bottom_y = d(o + 58);
                    let wall_top = d(o + 59);
                    let front_top = d(o + 60);
                    let wall = d(o + 61);
                    let ax = s.loc[0].abs();
                    let out_w = half_w + wall;
                    if ax > out_w + r || s.loc[2] < z_tail - r || s.loc[2] > z_front + wall + r || s.loc[1] < bottom_y - under_floor {
                        continue;
                    }
                    s.nrm = [0.0; 3];
                    let mut pen = 0.0;
                    let mut sgn = js::sign(s.loc[0]);
                    if sgn == 0.0 {
                        sgn = 1.0;
                    }
                    if ax < half_w && s.loc[2] > z_tail && s.loc[2] < z_front {
                        shield = true;
                        let surf = self.floor_at(o, s.loc[2]) + self.heap_at(o, s.loc[0], s.loc[2]) + r;
                        if s.loc[1] < surf {
                            pen = surf - s.loc[1];
                            s.loc[1] = surf;
                            s.nrm = [0.0, 1.0, 0.0];
                        }
                        if s.loc[1] < wall_top && ax > half_w - r {
                            let dd = ax - (half_w - r);
                            s.loc[0] = sgn * (half_w - r);
                            if dd > pen {
                                pen = dd;
                                s.nrm = [-sgn, 0.0, 0.0];
                            }
                        }
                        if s.loc[1] < front_top && s.loc[2] > z_front - r {
                            let dd = s.loc[2] - (z_front - r);
                            s.loc[2] = z_front - r;
                            if dd > pen {
                                pen = dd;
                                s.nrm = [0.0, 0.0, -1.0];
                            }
                        }
                    } else if s.loc[1] < wall_top && s.loc[1] > bottom_y - r && s.loc[2] > z_tail - r {
                        if ax >= half_w && ax < out_w + r {
                            pen = out_w + r - ax;
                            s.loc[0] = sgn * (out_w + r);
                            s.nrm = [sgn, 0.0, 0.0];
                        } else if s.loc[2] >= z_front && s.loc[1] < front_top {
                            pen = z_front + wall + r - s.loc[2];
                            s.loc[2] = z_front + wall + r;
                            s.nrm = [0.0, 0.0, 1.0];
                        }
                    }
                    if pen <= 0.0 {
                        continue;
                    }
                    self.rub(&mut s, o, pen);
                }
            }
            if !shield {
                let hgt = self.height_at(s.x[0], s.x[2]);
                if s.x[1] - r < hgt {
                    let e = t_cell;
                    let mut nx = self.height_at(s.x[0] - e, s.x[2]) - self.height_at(s.x[0] + e, s.x[2]);
                    let mut ny = 2.0 * e;
                    let mut nz = self.height_at(s.x[0], s.x[2] - e) - self.height_at(s.x[0], s.x[2] + e);
                    let nl = (nx * nx + ny * ny + nz * nz).sqrt();
                    nx /= nl;
                    ny /= nl;
                    nz /= nl;
                    let pen = (hgt + r - s.x[1]) * ny;
                    s.x[0] += nx * pen;
                    s.x[1] += ny * pen;
                    s.x[2] += nz * pen;
                    let x = s.x;
                    let p = &mut s.p;
                    let mut rx = x[0] - p[0];
                    let mut ry = x[1] - p[1];
                    let mut rz = x[2] - p[2];
                    let rn = rx * nx + ry * ny + rz * nz;
                    if rn > 0.0 {
                        p[0] += nx * rn;
                        p[1] += ny * rn;
                        p[2] += nz * rn;
                    }
                    rx -= rn * nx;
                    ry -= rn * ny;
                    rz -= rn * nz;
                    let rt = (rx * rx + ry * ry + rz * rz).sqrt();
                    if rt > 1e-9 {
                        let kk = if rt < mu_g * pen { 1.0 } else { js::min(1.0, (mu_k * pen) / rt) };
                        s.x[0] -= rx * kk;
                        s.x[1] -= ry * kk;
                        s.x[2] -= rz * kk;
                    }
                }
            }
            self.x[o4] = s.x[0] as f32;
            self.x[o4 + 1] = s.x[1] as f32;
            self.x[o4 + 2] = s.x[2] as f32;
            self.p[o4] = s.p[0] as f32;
            self.p[o4 + 1] = s.p[1] as f32;
            self.p[o4 + 2] = s.p[2] as f32;
        }
    }

    /// Velocities from the substep's motion (capped), and every grain ages (own grains and ghosts alike).
    pub fn finish(&mut self, h: f64) {
        let (v_max, v_fresh, dv_max) = (self.prm.v_max, self.prm.v_fresh, self.prm.dv_max);
        let l = self.m + self.g;
        let (x, p, v) = (&mut self.x[..l * 4], &self.p[..l * 4], &mut self.v[..l * 4]);
        for i in 0..l {
            let o = i * 4;
            let mut vx = (x[o] as f64 - p[o] as f64) / h;
            let mut vy = (x[o + 1] as f64 - p[o + 1] as f64) / h;
            let mut vz = (x[o + 2] as f64 - p[o + 2] as f64) / h;
            let cap = js::min(if (x[o + 3] as f64) < 0.2 { v_fresh + 2.0 } else { v_max }, p[o + 3] as f64 + dv_max);
            let sp = (vx * vx + vy * vy + vz * vz).sqrt();
            if sp > cap {
                let f = cap / sp;
                vx *= f;
                vy *= f;
                vz *= f;
            }
            v[o] = vx as f32;
            v[o + 1] = vy as f32;
            v[o + 2] = vz as f32;
            v[o + 3] = 0.0;
            x[o + 3] = (x[o + 3] as f64 + h) as f32;
        }
    }
}
