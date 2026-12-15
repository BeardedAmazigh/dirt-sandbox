//! Dirt Sandbox simulation core.
//!
//! Stage 3 of the engine migration (docs/ENGINE_MIGRATION.md): the soil grains' slab solver,
//! ported one-to-one from `src/sim/grainSlab.ts`. The arithmetic follows the TypeScript exactly
//! (f64 maths, f32 storage, the same order of operations), so both give the same grains, bit for bit.

pub mod coord;
pub mod ground;
pub mod js;
pub mod slab;

pub use slab::{Params, Slab, REC};
