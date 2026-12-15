//! The ground heights a soil thread needs, without a copy of the whole map (stage 4.1).
//!
//! The map's height grid (vertices `t_v` a side) is cut into tiles of `TILE` cells. A tile holds its
//! (TILE + 1)² vertices: one row and column shared with its neighbours, so a bilinear read never
//! crosses into a second tile. The game's thread sends the tiles round the grains and the solids
//! each step (src/sim/grainsWorker.ts) and drops tiles no longer near anything. The values are the
//! map's own (f32), so a read from a tile equals a read from the full grid, bit for bit.
//!
//! A read where no tile is loaded falls back to a coarse grid (every `COARSE`th vertex) and is
//! counted: the game's margins are chosen so it does not happen, and the count shows whether it did.

use std::cell::Cell;

pub const TILE: usize = 64;
pub const TV: usize = TILE + 1;
pub const COARSE: usize = 8;

pub struct Ground {
    /// Tiles a side, and the tiles (None where not loaded).
    pub tn: usize,
    pub tiles: Vec<Option<Box<[f32]>>>,
    pub loaded: usize,
    /// Every COARSE-th vertex of the map, (t_n / COARSE + 1)² values.
    pub coarse: Vec<f32>,
    pub cv: usize,
    /// Reads that found no tile.
    pub misses: Cell<u32>,
}

impl Ground {
    pub fn new(t_n: usize) -> Ground {
        let tn = t_n.div_ceil(TILE);
        let cv = t_n / COARSE + 1;
        Ground { tn, tiles: (0..tn * tn).map(|_| None).collect(), loaded: 0, coarse: vec![0.0; cv * cv], cv, misses: Cell::new(0) }
    }

    /// Tile k's vertices (allocated if it was not loaded), for the caller to fill.
    pub fn tile_mut(&mut self, k: usize) -> &mut [f32] {
        if self.tiles[k].is_none() {
            self.tiles[k] = Some(vec![0.0; TV * TV].into_boxed_slice());
            self.loaded += 1;
        }
        self.tiles[k].as_mut().unwrap()
    }

    pub fn drop_tile(&mut self, k: usize) {
        if self.tiles[k].take().is_some() {
            self.loaded -= 1;
        }
    }

    /// The four heights round cell (ix, iz): (ix, iz), (ix+1, iz), (ix, iz+1), (ix+1, iz+1),
    /// or None where its tile is not loaded.
    #[inline(always)]
    pub fn quad(&self, ix: usize, iz: usize) -> Option<[f32; 4]> {
        let (tx, tz) = (ix / TILE, iz / TILE);
        if tx >= self.tn || tz >= self.tn {
            return None;
        }
        // SAFETY: tz * tn + tx < tn²  = tiles.len(); within a tile, (iz % TILE) * TV + ix % TILE + TV + 1
        // <= 63 * 65 + 63 + 66 = 4224 < TV² = 4225.
        unsafe {
            let t = self.tiles.get_unchecked(tz * self.tn + tx).as_deref()?;
            let i = (iz - tz * TILE) * TV + (ix - tx * TILE);
            Some([*t.get_unchecked(i), *t.get_unchecked(i + 1), *t.get_unchecked(i + TV), *t.get_unchecked(i + TV + 1)])
        }
    }

    /// Bilinear height on the coarse grid at grid coordinates (gx, gz) (in fine cells).
    pub fn coarse_at(&self, gx: f64, gz: f64) -> f64 {
        let s = COARSE as f64;
        let cx = (gx / s).clamp(0.0, (self.cv - 1) as f64 - 1e-6);
        let cz = (gz / s).clamp(0.0, (self.cv - 1) as f64 - 1e-6);
        let (ix, iz) = (cx.floor() as usize, cz.floor() as usize);
        let (fx, fz) = (cx - ix as f64, cz - iz as f64);
        let c = &self.coarse;
        let i = iz * self.cv + ix;
        (c[i] as f64 * (1.0 - fx) + c[i + 1] as f64 * fx) * (1.0 - fz) + (c[i + self.cv] as f64 * (1.0 - fx) + c[i + self.cv + 1] as f64 * fx) * fz
    }
}
