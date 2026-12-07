//! The arithmetic kernel: exact integer computation, rounded exactly once.
//!
//! Nothing in this file knows how any format is encoded. A value arrives as
//! [`Parts`] — a sign, an integer significand and the exponent of that
//! significand's last bit — and leaves as [`Outcome`], which the encoding
//! layers ([`super::binary`], [`super::x87`]) turn back into bits. That split
//! is what lets binary32, binary64 and the 80-bit extended format share one
//! implementation of every operation, and it is what makes x87's precision
//! control a [`Spec`] rather than a special case.
//!
//! Sources: IEEE 754-2019 §5 for the operations, §6.2 for NaNs, §7 for the
//! exceptions.

use super::{Env, Flags, InputSubnormal, MinMax, Propagate, Round, Spec, Tininess};

/// How many guard bits the rounding step keeps below the result's last place.
///
/// Three — guard, round and sticky — the classical minimum for a correctly
/// rounded result, and one more than addition strictly needs so a one-bit
/// renormalisation never has to invent a bit.
const EXTRA: u32 = 3;

/// What kind of number a value is (IEEE 754-2019 §3.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Class {
    /// A signed zero.
    Zero,
    /// A non-zero finite number, normal or subnormal.
    Finite,
    /// A signed infinity.
    Inf,
    /// A NaN, quiet or signaling.
    Nan,
}

/// A value taken apart: `(-1)^sign * frac * 2^exp`.
///
/// There is no hidden bit and no bias here — a normal and a subnormal differ
/// only in how big `frac` happens to be, which is what makes alignment in
/// [`add`] a plain exponent difference. For a NaN, `frac` is the trailing
/// significand field as the source format encodes it, because the propagation
/// rules compare and copy exactly that.
#[derive(Debug, Clone, Copy)]
pub(super) struct Parts {
    /// The sign bit.
    pub sign: bool,
    /// The exponent of `frac`'s least significant bit.
    pub exp: i32,
    /// The significand as an integer, or a NaN's payload.
    pub frac: u64,
    /// Which kind of value this is.
    pub class: Class,
    /// Set only for a signaling NaN, which raises invalid wherever it appears.
    pub snan: bool,
}

impl Parts {
    /// A signed zero.
    pub(super) const fn zero(sign: bool) -> Parts {
        Parts {
            sign,
            exp: 0,
            frac: 0,
            class: Class::Zero,
            snan: false,
        }
    }

    /// Shift `frac` up until its top bit is bit 63, leaving the value alone.
    ///
    /// Every operation below normalises its operands first, which is what
    /// bounds the alignment analysis: two normalised significands differ in
    /// value-exponent by exactly their `exp` difference.
    fn normalized(mut self) -> Parts {
        if self.class == Class::Finite && self.frac != 0 {
            let n = self.frac.leading_zeros();
            self.frac <<= n;
            self.exp -= n as i32;
        }
        self
    }
}

/// A rounded result, still without an encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Rounded {
    /// Zero.
    Zero,
    /// `frac * 2^exp`, with `frac` no wider than the [`Spec`]'s precision.
    Finite { exp: i32, frac: u64 },
    /// Infinity.
    Inf,
}

/// What an operation produced, for the encoding layer to assemble.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Outcome {
    /// A number, with its sign.
    Num(bool, Rounded),
    /// The environment's default NaN.
    DefaultNan,
    /// An operand's NaN, to be returned quiet with this payload.
    Nan { sign: bool, payload: u64 },
}

/// Right shift, folding everything shifted out into bit 0.
///
/// The sticky bit is an OR rather than an add precisely so it can never carry
/// into a meaningful bit: it records *that* something was dropped, which is all
/// any rounding rule needs to know about it.
pub(super) fn shr_sticky(v: u128, n: u32) -> u128 {
    if n == 0 {
        return v;
    }
    if n >= 128 {
        return u128::from(v != 0);
    }
    let lost = v & ((1u128 << n) - 1);
    (v >> n) | u128::from(lost != 0)
}

/// A 256-bit unsigned integer, for the one operation that needs one.
///
/// `fma` holds a 128-bit product and a 64-bit addend in a single window wide
/// enough that no alignment shift can lose a bit that later cancellation could
/// expose. Every other operation fits in a `u128` and uses one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct Wide {
    /// The high 128 bits — declared first so the derived ordering is numeric.
    hi: u128,
    /// The low 128 bits.
    lo: u128,
}

impl Wide {
    /// Zero.
    const ZERO: Wide = Wide { hi: 0, lo: 0 };

    /// A 128-bit value, widened.
    fn from_u128(v: u128) -> Wide {
        Wide { hi: 0, lo: v }
    }

    /// `self << n`, for `n < 256`. Bits shifted off the top are lost, which no
    /// caller here allows to happen.
    fn shl(self, n: u32) -> Wide {
        if n == 0 {
            return self;
        }
        if n >= 256 {
            return Wide::ZERO;
        }
        if n >= 128 {
            Wide {
                hi: self.lo << (n - 128),
                lo: 0,
            }
        } else {
            Wide {
                hi: (self.hi << n) | (self.lo >> (128 - n)),
                lo: self.lo << n,
            }
        }
    }

    /// `self >> n`, folding everything shifted out into bit 0.
    fn shr_sticky(self, n: u32) -> Wide {
        if n == 0 {
            return self;
        }
        if n >= 256 {
            return Wide::from_u128(u128::from(self != Wide::ZERO));
        }
        if n >= 128 {
            let lost = self.lo != 0 || (n > 128 && self.hi & ((1u128 << (n - 128)) - 1) != 0);
            Wide {
                hi: 0,
                lo: (self.hi >> (n - 128)) | u128::from(lost),
            }
        } else {
            let lost = self.lo & ((1u128 << n) - 1) != 0;
            Wide {
                hi: self.hi >> n,
                lo: (self.hi << (128 - n)) | (self.lo >> n) | u128::from(lost),
            }
        }
    }

    /// `self + other`, which no caller here lets overflow.
    fn add(self, other: Wide) -> Wide {
        let (lo, carry) = self.lo.overflowing_add(other.lo);
        Wide {
            hi: self
                .hi
                .wrapping_add(other.hi)
                .wrapping_add(u128::from(carry)),
            lo,
        }
    }

    /// `self - other`, which callers only use when `self >= other`.
    fn sub(self, other: Wide) -> Wide {
        let (lo, borrow) = self.lo.overflowing_sub(other.lo);
        Wide {
            hi: self
                .hi
                .wrapping_sub(other.hi)
                .wrapping_sub(u128::from(borrow)),
            lo,
        }
    }

    /// The value as `(sig, shift)` with `value = sig * 2^shift`, everything
    /// below folded into a sticky bit.
    fn narrow(self) -> (u128, u32) {
        if self.hi == 0 {
            return (self.lo, 0);
        }
        let shift = 128 - self.hi.leading_zeros();
        (self.shr_sticky(shift).lo, shift)
    }
}

/// If any operand is a NaN, the result the environment's rules demand.
///
/// IEEE 754-2019 §6.2.3 only *recommends* propagating a payload, so which NaN
/// comes out is [`Propagate`] — see its variants for each guest's rule and its
/// citation. A signaling operand raises invalid under every one of them
/// (§7.2).
pub(super) fn nan_result(ops: &[Parts], env: Env) -> Option<(Outcome, Flags)> {
    let mut any = false;
    let mut signaling = false;
    for p in ops {
        if p.class == Class::Nan {
            any = true;
            signaling |= p.snan;
        }
    }
    if !any {
        return None;
    }
    let flags = if signaling {
        Flags::INVALID
    } else {
        Flags::NONE
    };
    let pick = |p: &Parts| Outcome::Nan {
        sign: p.sign,
        payload: p.frac,
    };
    let first = |want_snan: bool| {
        ops.iter()
            .find(|p| p.class == Class::Nan && p.snan == want_snan)
    };
    let out = match env.nan.propagate {
        Propagate::Default => Outcome::DefaultNan,
        Propagate::FirstNan => pick(ops.iter().find(|p| p.class == Class::Nan)?),
        Propagate::SignalingFirst => pick(first(true).or_else(|| first(false))?),
        Propagate::LargerSignificand => {
            // Table 4-7: a quiet NaN beside a signaling one wins outright, so
            // the significand comparison only ever runs between NaNs of the
            // same kind. Equal significands are decided by sign, the positive
            // NaN winning (measured — see `Propagate::LargerSignificand`), and
            // two NaNs equal in that too are the same NaN.
            let quiet = first(false).is_some();
            pick(
                ops.iter()
                    .filter(|p| p.class == Class::Nan && p.snan != quiet)
                    .max_by_key(|p| (p.frac, !p.sign))?,
            )
        }
    };
    Some((out, flags))
}

/// An operation's flags joined with what its operands raised on the way in —
/// which is only ever the denormal-operand report.
///
/// On ARM that report is unconditional: `FPUnpack` raises `IDC` for an input
/// it flushed before anything else looks at the operand. On x86 it is not.
/// `#D` is one entry in a priority list (SDM Volume 1, §4.9.2,
/// "Floating-Point Exception Priority") that puts it *below* an invalid
/// operation, the handling of a QNaN operand, and a divide-by-zero, and the
/// lower entry is not reported when a higher one applies. Measured on an x86
/// host (AMD Zen 5), `MXCSR` and the x87 status word read back after one
/// instruction with every exception masked:
///
/// | operation | flags |
/// | --- | --- |
/// | `ADDSD` QNaN, subnormal | none |
/// | `ADDSD` SNaN, subnormal | `IE` |
/// | `DIVSD` subnormal, 0 | `ZE` |
/// | `SQRTSD` negative subnormal | `IE` |
/// | `ADDSD` infinity, subnormal | `DE` |
/// | `MULSD` subnormal, 0 | `DE` |
///
/// and `FADD`/`FDIV`/`FSQRT`/`FPREM` the same on the same operands. `nan` is
/// whether the operation delivered a NaN, which covers the first two rows of
/// the priority list at once.
#[inline]
pub(super) fn with_operand_flags(f: Flags, operands: Flags, nan: bool, env: Env) -> Flags {
    if env.subnormal_inputs == InputSubnormal::Flagged
        && (nan || f.contains(Flags::INVALID) || f.contains(Flags::DIV_BY_ZERO))
    {
        f
    } else {
        f | operands
    }
}

/// What a conversion *out of* floating point reports for a subnormal operand.
///
/// x86 reports nothing: `CVTSD2SI` and its family list their exceptions as
/// "Invalid, Precision." (SDM Volume 2, `CVTSD2SI`, "SIMD Floating-Point
/// Exceptions"), with no Denormal, and the x87 stores are the same — measured
/// on the same host, `CVTSD2SI`, `FISTP`, `FBSTP` and `FSTP m64` of a
/// subnormal all leave `DE` clear. ARM's `IDC` is raised by the unpack, so it
/// stays.
#[inline]
pub(super) fn store_operand_flags(operands: Flags, env: Env) -> Flags {
    if env.subnormal_inputs == InputSubnormal::Flagged {
        Flags::NONE
    } else {
        operands
    }
}

impl Outcome {
    /// Whether this is a NaN, propagated or default.
    #[inline]
    pub(super) fn is_nan(&self) -> bool {
        matches!(self, Outcome::DefaultNan | Outcome::Nan { .. })
    }
}

/// Whether a significand rounds up, given the [`EXTRA`] bits below its last
/// kept place and whether that place is odd (IEEE 754-2019 §4.3).
#[inline]
fn rounds_up(round: Round, sign: bool, rem: u128, odd: bool) -> bool {
    let half = 1u128 << (EXTRA - 1);
    match round {
        Round::TiesEven => rem > half || (rem == half && odd),
        Round::TiesAway => rem >= half,
        Round::TowardZero => false,
        Round::TowardNegative => rem != 0 && sign,
        Round::TowardPositive => rem != 0 && !sign,
    }
}

/// Round an exact value to a format and report the exceptions.
///
/// `value = (-1)^sign * sig * 2^exp`, with everything already lost folded into
/// `sig`'s bit 0. This is the only rounding step in the subsystem: every
/// operation hands its exact result here, so no operation can round twice
/// (IEEE 754-2019 §5.1, "as if it first produced an intermediate result
/// correct to infinite precision ... then rounded").
pub(super) fn round_exact(
    sign: bool,
    exp: i32,
    sig: u128,
    spec: Spec,
    env: Env,
) -> (Outcome, Flags) {
    if sig == 0 {
        return (Outcome::Num(sign, Rounded::Zero), Flags::NONE);
    }
    let p = spec.precision;
    // Line the significand up so its top bit is `EXTRA` places above the last
    // bit the format keeps.
    let target = p + EXTRA - 1;
    let msb = 127 - sig.leading_zeros();
    let (mut sig, mut exp) = if msb > target {
        let n = msb - target;
        (shr_sticky(sig, n), exp + n as i32)
    } else {
        let n = target - msb;
        (sig << n, exp - n as i32)
    };
    // The unrounded value is in [2^lead, 2^(lead+1)).
    let lead = exp + target as i32;
    let tiny_before = lead < spec.emin();
    // §7.5 a): tiny after rounding is "when a non-zero result computed as
    // though the exponent range were unbounded would lie strictly between
    // ±b^emin". So the rounding that decides it is the one to `p` digits, done
    // *here* while `sig` still has all of them — not the one on the subnormal
    // grid below, which keeps one digit fewer just under 2^emin and therefore
    // rounds twice as wide a band up to it. Only a significand of all ones
    // that carries out can reach 2^emin, and only from the binade beneath it.
    let tiny_after = tiny_before
        && (lead < spec.emin() - 1 || {
            let keep = sig >> EXTRA;
            let carries = keep == (1u128 << p) - 1
                && rounds_up(env.round, sign, sig & ((1 << EXTRA) - 1), true);
            !carries
        });

    // Below the smallest normal the result lives on the format's fixed
    // subnormal grid: precision is lost here rather than pretended away, and
    // never flushed unless the guest asked for flushing.
    if exp + (EXTRA as i32) < spec.min_ulp {
        let n = (spec.min_ulp - (exp + EXTRA as i32)) as u32;
        sig = shr_sticky(sig, n);
        exp += n as i32;
    }

    let rem = sig & ((1 << EXTRA) - 1);
    let mut keep = sig >> EXTRA;
    let inexact = rem != 0;
    let mut ulp = exp + EXTRA as i32;
    if rounds_up(env.round, sign, rem, keep & 1 != 0) {
        keep += 1;
        if keep >> p != 0 {
            // Carried out of the precision. The bit dropped here is zero —
            // `keep` is exactly 2^p — so this is not a second rounding.
            keep >>= 1;
            ulp += 1;
        }
    }
    if keep == 0 {
        // Everything rounded away; `sig` was non-zero, so this is inexact by
        // construction and tiny under either detection. Tiny means a
        // flushing environment flushes it, and reports it the way it reports
        // every flushed result: ARM's `FPRound` returns the zero with `UFC`
        // alone before it reaches the rounding that would raise `IXC`, and a
        // value too small for even the subnormal grid is no exception to
        // that (see `Env::flush_inexact`).
        let flags = if env.flush_outputs && !env.flush_inexact {
            Flags::UNDERFLOW
        } else {
            Flags::INEXACT | Flags::UNDERFLOW
        };
        return (Outcome::Num(sign, Rounded::Zero), flags);
    }

    let lead_final = ulp + (127 - keep.leading_zeros()) as i32;
    if lead_final > spec.emax {
        // Which way overflow goes is a property of the rounding direction:
        // only the two round-to-nearest attributes always reach infinity
        // (IEEE 754-2019 §7.4).
        let to_inf = match env.round {
            Round::TiesEven | Round::TiesAway => true,
            Round::TowardZero => false,
            Round::TowardNegative => sign,
            Round::TowardPositive => !sign,
        };
        let out = if to_inf {
            Rounded::Inf
        } else {
            Rounded::Finite {
                exp: spec.emax - (p as i32 - 1),
                frac: u64::MAX >> (64 - p),
            }
        };
        return (Outcome::Num(sign, out), Flags::OVERFLOW | Flags::INEXACT);
    }

    let tiny = match env.tininess {
        Tininess::AfterRounding => tiny_after,
        Tininess::BeforeRounding => tiny_before,
    };
    if tiny && env.flush_outputs {
        // x86 `MXCSR.FTZ` and ARM `FPCR.FZ` deliver a zero of the result's
        // sign and report underflow, whether or not the subnormal result was
        // itself exact. x86 reports inexact beside it; ARM returns before
        // the rounding that would (see `Env::flush_inexact`).
        let flags = if env.flush_inexact {
            Flags::INEXACT | Flags::UNDERFLOW
        } else {
            Flags::UNDERFLOW
        };
        return (Outcome::Num(sign, Rounded::Zero), flags);
    }
    let mut flags = if inexact { Flags::INEXACT } else { Flags::NONE };
    if tiny && inexact {
        // §7.5: underflow is signalled when the result is both tiny and
        // inexact. A subnormal that is exact is not an underflow.
        flags |= Flags::UNDERFLOW;
    }
    (
        Outcome::Num(
            sign,
            Rounded::Finite {
                exp: ulp,
                frac: keep as u64,
            },
        ),
        flags,
    )
}

/// The sign a cancelled-to-zero sum takes: `+0` in every direction but
/// round-toward-negative (IEEE 754-2019 §6.3).
fn cancelled_sign(env: Env) -> bool {
    env.round == Round::TowardNegative
}

/// `a + b`, with `b` optionally negated first — which is how `sub` is spelled.
///
/// Both significands are normalised and then widened with 62 fraction bits, so
/// any alignment shift small enough for cancellation to matter is *exact*.
/// A longer shift means the smaller operand cannot reach the top `p + 3` bits
/// of the result at all, and folding it into a sticky bit loses nothing.
pub(super) fn add(a: Parts, b: Parts, negate: bool, spec: Spec, env: Env) -> (Outcome, Flags) {
    // The NaN sweep comes before the negation: a subtraction propagates its
    // second operand's NaN as it stands, sign included, and does not deliver
    // the NaN of the `-b` it is about to add.
    if let Some(r) = nan_result(&[a, b], env) {
        return r;
    }
    let mut b = b;
    if negate {
        b.sign = !b.sign;
    }
    match (a.class, b.class) {
        (Class::Inf, Class::Inf) => {
            if a.sign == b.sign {
                (Outcome::Num(a.sign, Rounded::Inf), Flags::NONE)
            } else {
                // §7.2: the difference of two infinities is invalid.
                (Outcome::DefaultNan, Flags::INVALID)
            }
        }
        (Class::Inf, _) => (Outcome::Num(a.sign, Rounded::Inf), Flags::NONE),
        (_, Class::Inf) => (Outcome::Num(b.sign, Rounded::Inf), Flags::NONE),
        (Class::Zero, Class::Zero) => {
            let sign = if a.sign == b.sign {
                a.sign
            } else {
                cancelled_sign(env)
            };
            (Outcome::Num(sign, Rounded::Zero), Flags::NONE)
        }
        (Class::Zero, _) => round_exact(b.sign, b.exp, u128::from(b.frac), spec, env),
        (_, Class::Zero) => round_exact(a.sign, a.exp, u128::from(a.frac), spec, env),
        _ => {
            let (a, b) = (a.normalized(), b.normalized());
            let (hi, lo) = if a.exp >= b.exp { (a, b) } else { (b, a) };
            const SLACK: u32 = 62;
            let sig_hi = u128::from(hi.frac) << SLACK;
            let sig_lo = shr_sticky(u128::from(lo.frac) << SLACK, (hi.exp - lo.exp) as u32);
            let (sign, sig) = if hi.sign == lo.sign {
                (hi.sign, sig_hi + sig_lo)
            } else if sig_hi >= sig_lo {
                (hi.sign, sig_hi - sig_lo)
            } else {
                (lo.sign, sig_lo - sig_hi)
            };
            if sig == 0 {
                return (
                    Outcome::Num(cancelled_sign(env), Rounded::Zero),
                    Flags::NONE,
                );
            }
            round_exact(sign, hi.exp - SLACK as i32, sig, spec, env)
        }
    }
}

/// `a * b`. The full product is kept — two 64-bit significands fit a `u128`
/// exactly — so nothing is dropped before the single rounding step.
pub(super) fn mul(a: Parts, b: Parts, spec: Spec, env: Env) -> (Outcome, Flags) {
    if let Some(r) = nan_result(&[a, b], env) {
        return r;
    }
    let sign = a.sign ^ b.sign;
    match (a.class, b.class) {
        // §7.2: zero times infinity, in either order, is the only way
        // multiplication produces a NaN.
        (Class::Inf, Class::Zero) | (Class::Zero, Class::Inf) => {
            (Outcome::DefaultNan, Flags::INVALID)
        }
        (Class::Inf, _) | (_, Class::Inf) => (Outcome::Num(sign, Rounded::Inf), Flags::NONE),
        (Class::Zero, _) | (_, Class::Zero) => (Outcome::Num(sign, Rounded::Zero), Flags::NONE),
        _ => {
            let sig = u128::from(a.frac) * u128::from(b.frac);
            round_exact(sign, a.exp + b.exp, sig, spec, env)
        }
    }
}

/// `a / b`.
///
/// The quotient is developed to 71 bits before rounding — more than the widest
/// format's precision plus its guard bits — and the remainder becomes a sticky
/// bit, so the rounding step sees an exact position.
pub(super) fn div(a: Parts, b: Parts, spec: Spec, env: Env) -> (Outcome, Flags) {
    if let Some(r) = nan_result(&[a, b], env) {
        return r;
    }
    let sign = a.sign ^ b.sign;
    match (a.class, b.class) {
        // §7.2: infinity over infinity and zero over zero are invalid.
        (Class::Inf, Class::Inf) | (Class::Zero, Class::Zero) => {
            (Outcome::DefaultNan, Flags::INVALID)
        }
        (Class::Inf, _) => (Outcome::Num(sign, Rounded::Inf), Flags::NONE),
        (_, Class::Inf) => (Outcome::Num(sign, Rounded::Zero), Flags::NONE),
        // §7.3: a finite non-zero over zero is the divideByZero exception, and
        // its result is an exactly infinite value.
        (_, Class::Zero) => (Outcome::Num(sign, Rounded::Inf), Flags::DIV_BY_ZERO),
        (Class::Zero, _) => (Outcome::Num(sign, Rounded::Zero), Flags::NONE),
        _ => {
            let (a, b) = (a.normalized(), b.normalized());
            let den = u128::from(b.frac);
            let n1 = u128::from(a.frac) << 63;
            let (q1, r1) = (n1 / den, n1 % den);
            let n2 = r1 << 8;
            let (q2, r2) = (n2 / den, n2 % den);
            let mut q = (q1 << 8) | q2;
            if r2 != 0 {
                q |= 1;
            }
            round_exact(sign, a.exp - b.exp - 71, q, spec, env)
        }
    }
}

/// The integer square root of `radicand * 4^(31 + extra)` and whether anything
/// was left over, for a radicand of at most 66 bits.
///
/// The first 31 bit-pairs are one call to the standard library's integer
/// square root — the radicand shifted up by 62 still fits a `u128` — which
/// yields the leading 63 or 64 bits of the root. The remaining `extra` pairs
/// are restoring steps continued from its remainder, two bits of radicand
/// (all zero by now) per bit of root, so the result is the same floor a
/// restoring loop over every pair would reach. No floating point anywhere,
/// which is the whole point of the subsystem.
fn isqrt(radicand: u128, extra: u32) -> (u128, bool) {
    let wide = radicand << 62;
    let mut root = wide.isqrt();
    let mut rem = wide - root * root;
    for _ in 0..extra {
        rem <<= 2;
        root <<= 1;
        let trial = (root << 1) | 1;
        if rem >= trial {
            rem -= trial;
            root |= 1;
        }
    }
    (root, rem != 0)
}

/// The square root of `a` (IEEE 754-2019 §5.4.1).
pub(super) fn sqrt(a: Parts, spec: Spec, env: Env) -> (Outcome, Flags) {
    if let Some(r) = nan_result(&[a], env) {
        return r;
    }
    match a.class {
        // sqrt(-0) is -0 and is not an invalid operation; every other negative
        // is, including -inf.
        Class::Zero => (Outcome::Num(a.sign, Rounded::Zero), Flags::NONE),
        _ if a.sign => (Outcome::DefaultNan, Flags::INVALID),
        Class::Inf => (Outcome::Num(false, Rounded::Inf), Flags::NONE),
        _ => {
            let a = a.normalized();
            let mut frac = u128::from(a.frac);
            let mut exp = a.exp;
            if exp & 1 != 0 {
                // The exponent has to be even to halve it; moving one power of
                // two into the significand keeps the value identical.
                frac <<= 1;
                exp -= 1;
            }
            // The normalised radicand has its top bit at 63 or 64, so the
            // library call alone gives a root of 63 or 64 bits: enough for
            // any precision up to 60 once two guard bits and the sticky bit
            // are counted. The 80-bit format's 64 needs nine pairs more.
            let extra: u32 = if spec.precision <= 60 { 0 } else { 9 };
            let (root, rest) = isqrt(frac, extra);
            let sig = if rest { root | 1 } else { root };
            round_exact(false, exp / 2 - 31 - extra as i32, sig, spec, env)
        }
    }
}

/// `a * b + c` with one rounding at the end — a true fused multiply-add
/// (IEEE 754-2019 §5.4.1).
///
/// The exact product and the addend share one 256-bit window, placed so that
/// every exponent difference small enough for cancellation to matter is
/// aligned without loss. A larger difference means one term dominates by more
/// than the format's precision, and what falls out of the window can then only
/// ever be a sticky bit.
pub(super) fn fma(a: Parts, b: Parts, c: Parts, spec: Spec, env: Env) -> (Outcome, Flags) {
    // 0 * inf is invalid even when the addend is a NaN, so the multiply is
    // checked before the NaN sweep (§7.2).
    if matches!(
        (a.class, b.class),
        (Class::Inf, Class::Zero) | (Class::Zero, Class::Inf)
    ) {
        return (Outcome::DefaultNan, Flags::INVALID);
    }
    if let Some(r) = nan_result(&[a, b, c], env) {
        return r;
    }
    let psign = a.sign ^ b.sign;
    if a.class == Class::Inf || b.class == Class::Inf {
        if c.class == Class::Inf && c.sign != psign {
            return (Outcome::DefaultNan, Flags::INVALID);
        }
        return (Outcome::Num(psign, Rounded::Inf), Flags::NONE);
    }
    if c.class == Class::Inf {
        return (Outcome::Num(c.sign, Rounded::Inf), Flags::NONE);
    }
    if a.class == Class::Zero || b.class == Class::Zero {
        if c.class == Class::Zero {
            let sign = if psign == c.sign {
                psign
            } else {
                cancelled_sign(env)
            };
            return (Outcome::Num(sign, Rounded::Zero), Flags::NONE);
        }
        return round_exact(c.sign, c.exp, u128::from(c.frac), spec, env);
    }
    if c.class == Class::Zero {
        return mul(a, b, spec, env);
    }

    let (a, b, c) = (a.normalized(), b.normalized(), c.normalized());
    let prod = u128::from(a.frac) * u128::from(b.frac);
    let pexp = a.exp + b.exp;
    // A 256-bit window whose top is just above whichever term leads. The
    // product's top bit lands at 249 when it leads and the addend's at 249 when
    // it does, so the sum needs 251 bits and has 256.
    let base = core::cmp::max(pexp + 128, c.exp + 64) - 250;
    let place = |v: u128, exp: i32| {
        let shift = exp - base;
        if shift >= 0 {
            Wide::from_u128(v).shl(shift as u32)
        } else {
            Wide::from_u128(v).shr_sticky((-shift) as u32)
        }
    };
    let psig = place(prod, pexp);
    let csig = place(u128::from(c.frac), c.exp);
    let (sign, sum) = if psign == c.sign {
        (psign, psig.add(csig))
    } else if psig >= csig {
        (psign, psig.sub(csig))
    } else {
        (c.sign, csig.sub(psig))
    };
    if sum == Wide::ZERO {
        return (
            Outcome::Num(cancelled_sign(env), Rounded::Zero),
            Flags::NONE,
        );
    }
    let (sig, shift) = sum.narrow();
    round_exact(sign, base + shift as i32, sig, spec, env)
}

/// The ordering of two non-NaN values.
pub(super) fn compare(a: Parts, b: Parts) -> core::cmp::Ordering {
    use core::cmp::Ordering;
    // A normalised significand always has its top bit at 63, so `(exp, frac)`
    // orders finite magnitudes lexicographically. Zero sorts below every one
    // of them and infinity above.
    let magnitude = |p: &Parts| match p.class {
        Class::Zero => (i32::MIN, 0u64),
        Class::Inf => (i32::MAX, u64::MAX),
        _ => {
            let n = p.normalized();
            (n.exp, n.frac)
        }
    };
    // +0 and -0 compare equal, which is the one place the sign is ignored
    // (IEEE 754-2019 §5.11).
    if a.class == Class::Zero && b.class == Class::Zero {
        return Ordering::Equal;
    }
    match (a.sign, b.sign) {
        (false, true) => Ordering::Greater,
        (true, false) => Ordering::Less,
        (false, false) => magnitude(&a).cmp(&magnitude(&b)),
        (true, true) => magnitude(&b).cmp(&magnitude(&a)),
    }
}

/// `min` or `max` of two values, under the environment's rule.
///
/// Returns the index of the winning operand, or an [`Outcome`] when the answer
/// is a NaN that no operand supplies verbatim. A signaling operand raises
/// invalid under every rule (IEEE 754-2019 §7.2), whichever value wins; under
/// x86's rule a quiet one does too.
pub(super) fn min_max(
    a: Parts,
    b: Parts,
    want_min: bool,
    env: Env,
) -> (Result<usize, Outcome>, Flags) {
    use core::cmp::Ordering;
    let nan_a = a.class == Class::Nan;
    let nan_b = b.class == Class::Nan;
    let flags = if a.snan || b.snan {
        Flags::INVALID
    } else {
        Flags::NONE
    };
    match env.min_max {
        MinMax::NonNan => match (nan_a, nan_b) {
            (true, true) => return (Err(Outcome::DefaultNan), flags),
            (true, false) => return (Ok(1), flags),
            (false, true) => return (Ok(0), flags),
            (false, false) => {}
        },
        // x86 returns the second source for any NaN and for equal operands,
        // which is why min(-0, +0) and min(+0, -0) both give the second.
        MinMax::SecondOperand => {
            if nan_a || nan_b {
                // Unlike every other operation, a *quiet* NaN is an invalid
                // operand here: `MINSD` lists "Invalid (including QNaN Source
                // Operand), Denormal." (SDM Volume 2, `MINSD`, "SIMD
                // Floating-Point Exceptions").
                return (Ok(1), Flags::INVALID);
            }
            let ord = compare(a, b);
            let first_wins = if want_min {
                ord == Ordering::Less
            } else {
                ord == Ordering::Greater
            };
            return (Ok(usize::from(!first_wins)), flags);
        }
        MinMax::PropagateNan => {
            if let Some((out, f)) = nan_result(&[a, b], env) {
                return (Err(out), f);
            }
        }
    }
    // Signed zeros: -0 is smaller than +0, which a magnitude comparison alone
    // would call equal.
    let ord = if a.class == Class::Zero && b.class == Class::Zero {
        match (a.sign, b.sign) {
            (true, false) => Ordering::Less,
            (false, true) => Ordering::Greater,
            _ => Ordering::Equal,
        }
    } else {
        compare(a, b)
    };
    let take_a = if want_min {
        ord != Ordering::Greater
    } else {
        ord != Ordering::Less
    };
    (Ok(usize::from(!take_a)), flags)
}

/// A value rounded to an integer, as sign, magnitude and inexactness.
///
/// The magnitude comes back as a `u128` so the range check belongs to the
/// caller, which is the only part that differs between integer widths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum IntValue {
    /// The input was a NaN.
    Nan,
    /// The input was an infinity of this sign.
    Inf(bool),
    /// A rounded magnitude, with its sign and whether rounding lost anything.
    Value {
        sign: bool,
        magnitude: u128,
        inexact: bool,
    },
}

/// Round a value to an integer, in the environment's direction.
pub(super) fn to_integer(p: Parts, env: Env) -> IntValue {
    match p.class {
        Class::Nan => IntValue::Nan,
        Class::Inf => IntValue::Inf(p.sign),
        Class::Zero => IntValue::Value {
            sign: p.sign,
            magnitude: 0,
            inexact: false,
        },
        Class::Finite => {
            // Scale by 2^EXTRA so the same rounding rules as `round_exact`
            // apply, then shift the guard bits away.
            let shift = p.exp + EXTRA as i32;
            let scaled: u128 = if shift >= 0 {
                if shift > 63 {
                    // Far past any integer width; the caller saturates.
                    return IntValue::Value {
                        sign: p.sign,
                        magnitude: u128::MAX,
                        inexact: false,
                    };
                }
                u128::from(p.frac) << shift
            } else {
                shr_sticky(u128::from(p.frac), (-shift) as u32)
            };
            let rem = scaled & ((1 << EXTRA) - 1);
            let mut magnitude = scaled >> EXTRA;
            let inexact = rem != 0;
            if rounds_up(env.round, p.sign, rem, magnitude & 1 != 0) {
                magnitude += 1;
            }
            IntValue::Value {
                sign: p.sign,
                magnitude,
                inexact,
            }
        }
    }
}
