//! JavaScript's number semantics where Rust's differ, so the port computes exactly what the
//! TypeScript does (including for NaN, which `f64::min` / `f64::max` / `signum` treat otherwise).

/// `Math.min(a, b)`.
#[inline(always)]
pub fn min(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a < b || (a == b && a.is_sign_negative()) {
        a
    } else {
        b
    }
}

/// `Math.max(a, b)`.
#[inline(always)]
pub fn max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a > b || (a == b && b.is_sign_negative()) {
        a
    } else {
        b
    }
}

/// `Math.sign(v)`: -1, 1, or v itself for ±0 and NaN.
#[inline(always)]
pub fn sign(v: f64) -> f64 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        v
    }
}

/// `v | 0` (ToInt32: truncate, wrap modulo 2^32; NaN and infinities give 0).
#[inline(always)]
pub fn to_i32(v: f64) -> i32 {
    if !v.is_finite() {
        return 0;
    }
    let t = v.trunc();
    if t >= -2147483648.0 && t <= 2147483647.0 {
        return t as i32;
    }
    let m = t.rem_euclid(4294967296.0);
    (m as u32) as i32
}

/// A typed-array read at a computed (f64) index: out of range, or not a whole number, gives
/// `undefined`, which becomes NaN in arithmetic.
#[inline(always)]
pub fn at(a: &[f32], i: f64) -> f64 {
    if i >= 0.0 && i < a.len() as f64 && i == i.trunc() {
        a[i as usize] as f64
    } else {
        f64::NAN
    }
}

/// `Math.sqrt(v) || 1`.
#[inline(always)]
pub fn or1(v: f64) -> f64 {
    if v == 0.0 || v.is_nan() {
        1.0
    } else {
        v
    }
}

/// `Math.hypot(...v)` as V8 computes it (Chrome, Edge, Electron): the values scaled by the largest,
/// their squares summed with Kahan compensation, the square root scaled back. Other engines round
/// differently in the last bit; the game's own reference is V8.
pub fn hypot(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut max = 0.0f64;
    let mut nan = false;
    for &x in v {
        if x.is_nan() {
            nan = true;
        } else if x.abs() > max {
            max = x.abs();
        }
    }
    if max == f64::INFINITY {
        return f64::INFINITY;
    }
    if nan {
        return f64::NAN;
    }
    if max == 0.0 {
        return 0.0;
    }
    let (mut sum, mut comp) = (0.0f64, 0.0f64);
    for &x in v {
        let n = if x.is_nan() { 0.0 } else { x.abs() } / max;
        let summand = n * n - comp;
        let pre = sum + summand;
        comp = (pre - sum) - summand;
        sum = pre;
    }
    sum.sqrt() * max
}
