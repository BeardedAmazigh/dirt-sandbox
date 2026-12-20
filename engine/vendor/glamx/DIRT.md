# glamx 0.3.1, patched for Dirt Sandbox

An unmodified copy of glamx 0.3.1 from crates.io (MIT OR Apache-2.0, see the licence files),
except in one place:

- `src/eigen3.rs`, `SymmetricEigen3::eigenvalues`: `r.acos()` and the two `phi.cos()` calls go
  through `libm::Libm::<Real>` instead of the standard library's `f32`/`f64` methods. A dependency
  on `libm` 0.2 is added to `Cargo.toml` for that.

Why: Rapier computes a body's principal inertia with this solver. In the browser game Rapier runs as
WebAssembly, where the standard library's `acos` and `cos` are Rust's port of musl's libm, the
`libm` crate. A native build would call the platform's maths library instead (glibc, MSVC's CRT),
which can round differently in the last bit. One ulp of inertia makes a machine drift from the
browser's within a few steps. native/tests `driving` checks the result bit for bit.

On WebAssembly this change computes exactly what the original computes.
