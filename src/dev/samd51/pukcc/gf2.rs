//! Binary polynomials, and the elliptic curves over GF(2ⁿ) the PUKCL's
//! `GF2N*` services work on (DS60001507N §43.3.7).
//!
//! A polynomial is an [`N`] whose bit `i` is the coefficient of `xⁱ`, which
//! is how the library keeps them (§43.3.3.3: "each bit represents a
//! polynomial coefficient", least significant byte first). Addition is XOR,
//! multiplication is carry-less, and reduction is long division by the
//! modulus `P[X]` — schoolbook, which is all a model that takes no time
//! needs.
//!
//! The curves are `y² + xy = x³ + ax² + b`, the form of FIPS 186-4 §D.1.3
//! (and of SEC 1 §2.2.2). Arithmetic is affine with an inversion per step,
//! using the group law of SEC 1 §2.2.2; the services take and return the
//! library's López–Dahab projective points, `(X, Y, Z)` standing for
//! `(X/Z, Y/Z²)` (§43.3.7.1.2), and the conversion happens at the edges.

use alloc::vec;
use alloc::vec::Vec;

use super::mp::N;

fn norm(mut v: Vec<u32>) -> N {
    while v.last() == Some(&0) {
        v.pop();
    }
    N(v)
}

/// `a + b`: coefficient-wise XOR.
pub(super) fn add(a: &N, b: &N) -> N {
    let n = a.0.len().max(b.0.len());
    norm(
        (0..n)
            .map(|i| a.0.get(i).copied().unwrap_or(0) ^ b.0.get(i).copied().unwrap_or(0))
            .collect(),
    )
}

/// XOR `b · x^shift` into `out`, which is long enough.
fn xor_shifted(out: &mut [u32], b: &[u32], shift: usize) {
    let (limb, bit) = (shift / 32, (shift % 32) as u32);
    for (i, w) in b.iter().enumerate() {
        out[limb + i] ^= w << bit;
        if bit != 0 {
            out[limb + i + 1] ^= w >> (32 - bit);
        }
    }
}

/// The carry-less product.
pub(super) fn mul(a: &N, b: &N) -> N {
    if a.is_zero() || b.is_zero() {
        return N::zero();
    }
    let mut out = vec![0u32; a.0.len() + b.0.len() + 1];
    for i in 0..a.bits() {
        if a.bit(i) {
            xor_shifted(&mut out, &b.0, i);
        }
    }
    norm(out)
}

/// Quotient and remainder of polynomial long division; `m` is not zero.
pub(super) fn divrem(a: &N, m: &N) -> (N, N) {
    assert!(!m.is_zero(), "the caller checks for a zero divisor");
    let dm = m.bits();
    let mut r = a.0.clone();
    r.push(0);
    let mut q = vec![0u32; a.0.len() + 1];
    loop {
        let rn = norm(r.clone());
        let dr = rn.bits();
        if dr < dm {
            return (norm(q), rn);
        }
        let s = dr - dm;
        q[s / 32] ^= 1 << (s % 32);
        xor_shifted(&mut r, &m.0, s);
    }
}

pub(super) fn rem(a: &N, m: &N) -> N {
    divrem(a, m).1
}

pub(super) fn mulmod(a: &N, b: &N, m: &N) -> N {
    rem(&mul(a, b), m)
}

/// `(gcd(a, m), t)` with `a·t ≡ gcd (mod m)`: the extended Euclidean
/// algorithm over GF(2)[x].
pub(super) fn gcd_inv(a: &N, m: &N) -> (N, N) {
    let (mut r0, mut r1) = (m.clone(), rem(a, m));
    let (mut t0, mut t1) = (N::zero(), rem(&N::from_u64(1), m));
    while !r1.is_zero() {
        let (q, r) = divrem(&r0, &r1);
        let t = add(&t0, &mulmod(&q, &t1, m));
        r0 = core::mem::replace(&mut r1, r);
        t0 = core::mem::replace(&mut t1, t);
    }
    (r0, t0)
}

/// The inverse modulo `m`, if there is one.
pub(super) fn invmod(a: &N, m: &N) -> Option<N> {
    let (g, t) = gcd_inv(a, m);
    (g == N::from_u64(1)).then_some(t)
}

/// An affine point, `None` being the point at infinity.
pub(super) type Pt = Option<(N, N)>;

/// `y² + xy = x³ + ax² + b` over GF(2)[x] / `p`.
#[derive(Debug, Clone)]
pub(super) struct Bin {
    pub(super) p: N,
    pub(super) a: N,
    pub(super) b: N,
}

impl Bin {
    fn mm(&self, x: &N, y: &N) -> N {
        mulmod(x, y, &self.p)
    }

    pub(super) fn dbl(&self, pt: &Pt) -> Pt {
        let (x, y) = pt.as_ref()?;
        let xi = invmod(x, &self.p)?;
        // λ = x + y/x; x₃ = λ² + λ + a; y₃ = x² + (λ + 1)·x₃.
        let l = add(x, &self.mm(y, &xi));
        let x3 = add(&add(&self.mm(&l, &l), &l), &self.a);
        let y3 = add(&self.mm(x, x), &self.mm(&add(&l, &N::from_u64(1)), &x3));
        Some((x3, y3))
    }

    pub(super) fn add(&self, p1: &Pt, p2: &Pt) -> Pt {
        let Some((x1, y1)) = p1 else { return p2.clone() };
        let Some((x2, y2)) = p2 else { return p1.clone() };
        if x1 == x2 {
            return if y1 == y2 { self.dbl(p1) } else { None };
        }
        // λ = (y₁ + y₂)/(x₁ + x₂); x₃ = λ² + λ + x₁ + x₂ + a;
        // y₃ = λ·(x₁ + x₃) + x₃ + y₁.
        let dx = add(x1, x2);
        let l = self.mm(&add(y1, y2), &invmod(&dx, &self.p)?);
        let x3 = add(&add(&add(&self.mm(&l, &l), &l), &dx), &self.a);
        let y3 = add(&add(&self.mm(&l, &add(x1, &x3)), &x3), y1);
        Some((x3, y3))
    }

    pub(super) fn mul(&self, k: &N, pt: &Pt) -> Pt {
        let mut r: Pt = None;
        for i in (0..k.bits()).rev() {
            r = self.dbl(&r);
            if k.bit(i) {
                r = self.add(&r, pt);
            }
        }
        r
    }

    pub(super) fn on_curve(&self, x: &N, y: &N) -> bool {
        let lhs = add(&self.mm(y, y), &self.mm(x, y));
        let xx = self.mm(x, x);
        let rhs = add(&add(&self.mm(&xx, x), &self.mm(&self.a, &xx)), &self.b);
        lhs == rhs
    }

    /// The affine point a López–Dahab `(X, Y, Z)` stands for; a `Z` that is
    /// zero (or has no inverse) is the point at infinity.
    pub(super) fn ld_to_affine(&self, x: &N, y: &N, z: &N) -> Pt {
        let zi = invmod(z, &self.p)?;
        let zi2 = self.mm(&zi, &zi);
        Some((self.mm(x, &zi), self.mm(y, &zi2)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polynomial_arithmetic() {
        // (x + 1)² = x² + 1; (x³ + 1) / (x + 1) = x² + x + 1, remainder 0.
        assert_eq!(mul(&N::from_u64(3), &N::from_u64(3)), N::from_u64(5));
        assert_eq!(divrem(&N::from_u64(9), &N::from_u64(3)), (N::from_u64(7), N::zero()));
        // In GF(2⁸) mod the AES polynomial, {53}·{CA} = {01} (FIPS 197 §4.2).
        let m = N::from_u64(0x11b);
        assert_eq!(mulmod(&N::from_u64(0x53), &N::from_u64(0xca), &m), N::from_u64(1));
        assert_eq!(invmod(&N::from_u64(0x53), &m), Some(N::from_u64(0xca)));
        assert_eq!(invmod(&N::zero(), &m), None);
    }
}
