//! Correctly rounded `hypot` without fused multiply-add.
//!
//! In wasm, `f64::hypot` is CORE-MATH's correctly rounded `hypot` (Rust's libm), whose
//! fast path takes three `fma`s. Wasm has no fma instruction, so each is a slow software
//! routine, and `hypot` is a hot spot of the pose search. Here the same fast path gets
//! those three values exactly from Dekker products instead; inputs the fast path cannot
//! round correctly fall back to `f64::hypot`. Since both results are correctly rounded,
//! they are bit-identical. Elsewhere [`hypot`] is `f64::hypot`.

/// `√(x² + y²)`, correctly rounded: bit-identical to `f64::hypot` in wasm.
#[inline]
pub fn hypot(x: f64, y: f64) -> f64 {
    #[cfg(target_arch = "wasm32")]
    {
        hypot_fast(x, y).unwrap_or_else(|| x.hypot(y))
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        x.hypot(y)
    }
}

/// `x * x` as an unevaluated sum `(hi, lo)`, exactly (Veltkamp split; |x| < 2^996).
#[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
#[inline]
fn square(x: f64) -> (f64, f64) {
    let t = 134_217_729.0 * x; // 2^27 + 1
    let h = t - (t - x);
    let l = x - h;
    let p = x * x;
    (p, ((h * h - p) + h * l + l * h) + l * l)
}

/// CORE-MATH's `hypot` fast path (`cr_hypot`), `None` where it defers to its slow paths
/// (zero, subnormal, infinite or NaN operands, a ratio beyond 2^27, a hard rounding
/// case, overflow).
#[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
pub(crate) fn hypot_fast(x: f64, y: f64) -> Option<f64> {
    const EMSK: u64 = 0x7ff << 52;
    let (u, v) = (x.abs().max(y.abs()), x.abs().min(y.abs()));
    let (mut xd, mut yd) = (u.to_bits(), v.to_bits());
    // NaN (max/min drop a NaN, so test the operands), infinity, zero or subnormal.
    if x.is_nan() || y.is_nan() || xd & EMSK == EMSK || yd >> 52 == 0 {
        return None;
    }
    if xd - yd > 27 << 52 {
        return None;
    }
    // Scale u to [1, 2).
    let off = (0x3ff_i64 << 52) - (xd & EMSK) as i64;
    xd = xd.wrapping_add(off as u64);
    yd = yd.wrapping_add(off as u64);
    let (x, y) = (f64::from_bits(xd), f64::from_bits(yd));
    // fma(x, x, -x²) is the exact error of x², and likewise for y.
    let (x2, dx2) = square(x);
    let (y2, dy2) = square(y);
    let r2 = x2 + y2;
    let ir2 = 0.5 / r2;
    let dr2 = ((x2 - r2) + y2) + (dx2 + dy2);
    let th = r2.sqrt();
    let rsqrt = th * ir2;
    // fma(th, th, -r2) rounds th² − r2 once; th² = p + e exactly, and p − r2 is exact
    // (Sterbenz: th = √r2 correctly rounded, so p is within a factor 2 of r2), so
    // (p − r2) + e is the same single rounding.
    let (p, e) = square(th);
    let dz = dr2 - ((p - r2) + e);
    let tl = rsqrt * dz;
    // Fast two-sum.
    let s = th + tl;
    let tl = tl - (s - th);
    let th = s;
    let mut thd = th.to_bits();
    let tld = tl.abs().to_bits();
    let aidr = tld.wrapping_add(0x3fe << 52).wrapping_sub(thd & EMSK);
    let mid = (aidr.wrapping_sub(0x3c90000000000000).wrapping_add(16)) >> 5;
    if mid == 0 || !(0x39b0000000000000..=0x3c9fffffffffff80).contains(&aidr) {
        return None;
    }
    thd = thd.wrapping_sub(off as u64);
    (thd < EMSK).then(|| f64::from_bits(thd))
}

#[cfg(test)]
mod tests {
    use super::*;
    use num_bigint::BigUint;

    /// Whether `r` is `√(x² + y²)` rounded to nearest, by exact integer arithmetic.
    fn correctly_rounded(x: f64, y: f64, r: f64) -> bool {
        // v = m · 2^(e − 1075) for a positive finite double.
        let parts = |v: f64| {
            let b = v.abs().to_bits();
            let (e, m) = ((b >> 52) as i64, b & ((1 << 52) - 1));
            if e == 0 { (m, 1) } else { (m | 1 << 52, e) }
        };
        let ((mx, ex), (my, ey), (mr, er)) = (parts(x), parts(y), parts(r));
        // Everything in units of 2^(2·(e0 − 1075)), e0 the smallest exponent: x², y² and
        // (r ± ulp/2)² = ((2 mr ± 1) · 2^(er − 1075))².
        let e0 = ex.min(ey).min(er) - 1;
        let sq = |m: u64, e: i64| (BigUint::from(m) << (e - e0) as usize).pow(2);
        let s = sq(mx, ex + 1) + sq(my, ey + 1);
        // Below a power of two the ulp is half as large.
        let lo = if mr == 1 << 52 { sq(4 * mr - 1, er - 1) } else { sq(2 * mr - 1, er) };
        let hi = sq(2 * mr + 1, er);
        lo <= s && s <= hi
    }

    /// A deterministic xorshift stream of doubles 2^lo..2^hi, with random mantissas.
    fn doubles(seed: u64, lo: i64, hi: i64) -> impl Iterator<Item = f64> {
        let mut s = seed;
        std::iter::repeat_with(move || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            let e = lo + (s >> 52) as i64 % (hi - lo);
            f64::from_bits(((e + 1023) as u64) << 52 | s & ((1 << 52) - 1))
        })
    }

    #[test]
    fn fast_path_is_correctly_rounded() {
        let (mut fast, mut n) = (0, 0);
        for (x, y) in doubles(1, -40, 40).zip(doubles(2, -40, 40)).take(200_000) {
            n += 1;
            if let Some(r) = hypot_fast(x, y) {
                fast += 1;
                assert!(correctly_rounded(x, y, r), "hypot({x:e}, {y:e}) = {r:e}");
                assert_eq!(hypot_fast(-x, y), Some(r));
                assert_eq!(hypot_fast(y, -x), Some(r));
            }
        }
        // Operands within 2^27 of each other take the fast path almost always.
        assert!(fast > n / 3, "{fast} of {n}");
    }

    #[test]
    fn fast_path_near_equal_and_extreme_operands() {
        for (x, y) in doubles(3, 0, 2).zip(doubles(4, 0, 2)).take(50_000) {
            if let Some(r) = hypot_fast(x, y) {
                assert!(correctly_rounded(x, y, r), "hypot({x:e}, {y:e}) = {r:e}");
            }
        }
        for (x, y) in [(1e300, 1e300), (1.7e308, 1e300), (1e-300, 3e-300), (3.0, 4.0)] {
            if let Some(r) = hypot_fast(x, y) {
                assert!(correctly_rounded(x, y, r), "hypot({x:e}, {y:e}) = {r:e}");
            }
        }
        // Exact results (no rounding error to test against) take the hard path.
        assert_eq!(hypot_fast(3.0, 4.0), None);
        for (x, y) in [(0.0, 1.0), (f64::NAN, 1.0), (1.0, f64::INFINITY), (5e-324, 1.0), (1.0, 1e-10)] {
            assert_eq!(hypot_fast(x, y), None);
            assert_eq!(hypot_fast(y, x), None);
        }
        assert_eq!(hypot(3.0, 4.0), 5.0);
    }
}
