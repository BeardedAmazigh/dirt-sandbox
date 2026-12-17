//! The C ABI between the native C++ application and the Rust libraries (dirt_core, Rapier).
//! Header: `include/dirt_ffi.h`. Rules this file keeps, and the C++ side relies on:
//!
//! - **Ownership.** Every object is created and destroyed by Rust (`*_new` / `*_free`) and is opaque
//!   to C++. Buffers a call reads or writes are the caller's, borrowed for that call only. Views into
//!   Rust memory (`dirt_slab_view`) stay valid until the next call that can grow that object.
//! - **Threads.** No handle is synchronised inside: each may be used from one thread at a time (any
//!   thread). Different handles may be used on different threads at once: they share nothing.
//! - **Errors.** Every fallible call returns a `DirtStatus`. A Rust panic is caught at the boundary
//!   (the library is built with `panic = "unwind"`, profile `native`) and becomes `DIRT_ERR_PANIC`;
//!   the object it happened in is then poisoned and refuses further calls. `dirt_last_error` gives
//!   the calling thread's last error message.
//! - **Copies.** Bulk data crosses in batches (all poses in one call, all rays in one call) through
//!   caller buffers, or not at all (slab views).
// Every `unsafe extern "C"` function has the same contract, written once in the header and above:
// pointers are null or valid for the sizes stated, handles come from this library and are used by
// one thread at a time.
#![allow(clippy::missing_safety_doc)]
use std::cell::RefCell;
use std::panic::{catch_unwind, AssertUnwindSafe};

pub mod coord;
pub mod physics;
pub mod slab;

/// Bumped on any change to the header that breaks callers built against the previous one.
pub const ABI_VERSION: u32 = 2;

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DirtStatus {
    Ok = 0,
    /// A required pointer was null.
    ErrNull = 1,
    /// An argument was out of range or inconsistent (the message says which).
    ErrInvalid = 2,
    /// A handle named nothing that exists (removed, or never made).
    ErrNotFound = 3,
    /// Rust panicked inside the call. The object is poisoned.
    ErrPanic = 4,
    /// The object panicked in an earlier call and refuses further work.
    ErrPoisoned = 5,
}

thread_local! {
    static LAST_ERROR: RefCell<String> = const { RefCell::new(String::new()) };
}

pub(crate) fn set_error(msg: impl Into<String>) {
    LAST_ERROR.with(|e| *e.borrow_mut() = msg.into());
}

/// An error a call returns, with its message.
pub(crate) struct Fail(pub DirtStatus, pub String);
pub(crate) type R = Result<(), Fail>;
pub(crate) fn invalid(msg: impl Into<String>) -> Fail { Fail(DirtStatus::ErrInvalid, msg.into()) }
pub(crate) fn null(what: &str) -> Fail { Fail(DirtStatus::ErrNull, format!("{what} is null")) }

/// Run one call's body: catch a panic (poisoning `poison` if given) and turn errors into a status.
pub(crate) fn guard(poison: Option<&mut bool>, f: impl FnOnce() -> R) -> DirtStatus {
    if let Some(p) = &poison {
        if **p {
            set_error("the object panicked in an earlier call and can no longer be used");
            return DirtStatus::ErrPoisoned;
        }
    }
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(Ok(())) => DirtStatus::Ok,
        Ok(Err(Fail(s, m))) => { set_error(m); s }
        Err(e) => {
            if let Some(p) = poison { *p = true; }
            let m = e.downcast_ref::<&str>().map(|s| s.to_string())
                .or_else(|| e.downcast_ref::<String>().cloned())
                .unwrap_or_else(|| "unknown panic".into());
            set_error(format!("panic: {m}"));
            DirtStatus::ErrPanic
        }
    }
}

/// Borrow a caller's array (null is allowed only when it is empty).
pub(crate) unsafe fn slice<'a, T>(p: *const T, n: usize, what: &str) -> Result<&'a [T], Fail> {
    if n == 0 { return Ok(&[]); }
    if p.is_null() { return Err(null(what)); }
    Ok(std::slice::from_raw_parts(p, n))
}
pub(crate) unsafe fn slice_mut<'a, T>(p: *mut T, n: usize, what: &str) -> Result<&'a mut [T], Fail> {
    if n == 0 { return Ok(&mut []); }
    if p.is_null() { return Err(null(what)); }
    Ok(std::slice::from_raw_parts_mut(p, n))
}

/// The ABI version this library implements (compare with `DIRT_FFI_ABI_VERSION` from the header).
#[no_mangle]
pub extern "C" fn dirt_abi_version() -> u32 { ABI_VERSION }

/// What this library contains, as a static NUL-terminated string.
#[no_mangle]
pub extern "C" fn dirt_versions() -> *const std::ffi::c_char {
    concat!("dirt_ffi ", env!("CARGO_PKG_VERSION"), "; dirt_core 0.1.0; rapier3d 0.36.0\0").as_ptr().cast()
}

/// Copies the calling thread's last error message into `buf` (NUL-terminated, cut to fit) and
/// returns its full length in bytes (without the NUL). With `buf` null or `cap` 0, only the length.
#[no_mangle]
pub unsafe extern "C" fn dirt_last_error(buf: *mut std::ffi::c_char, cap: usize) -> usize {
    LAST_ERROR.with(|e| {
        let e = e.borrow();
        if !buf.is_null() && cap > 0 {
            let n = e.len().min(cap - 1);
            std::ptr::copy_nonoverlapping(e.as_ptr(), buf.cast::<u8>(), n);
            *buf.add(n) = 0;
        }
        e.len()
    })
}
