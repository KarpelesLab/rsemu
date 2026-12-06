//! The Floating-Point Coprocessor Option: single precision on `crate::float`.
//!
//! Guest arithmetic never touches a host float (`ROADMAP.md` §9.1): every
//! operation below is `crate::float`'s integer implementation of IEEE
//! 754-2019, rounded once, with the sticky flags it reports or-ed into
//! `FSR`.
//!
//! # The environment
//!
//! * **Rounding** is `FCR.RM`: 0 nearest-even, 1 toward zero, 2 toward
//!   +infinity, 3 toward -infinity (*ISA Summary*, Table 47).
//! * **Tininess** is detected after rounding, and underflow needs inexact as
//!   well (*ISA Summary*, Table 48, footnote 1).
//! * **Subnormals** are exact on input and output: "The Xtensa ISA includes
//!   IEEE754 signed-zero, infinity, NaN, and denormalized numbers and
//!   processing rules implemented in hardware" (§4.3.11.2).
//! * **NaNs.** The manual does not say which NaN an operation delivers. This
//!   core delivers the positive default NaN, `0x7fc0_0000`, for every NaN
//!   result. That is a choice, recorded here and in the known-gaps list, not
//!   a measurement of an ESP32.
//! * **Conversions** to integer saturate: `0x7fff_ffff` for positive overflow,
//!   +infinity and NaN, `0x8000_0000` for negative overflow (`TRUNC.S`);
//!   `UTRUNC.S` gives `0xffff_ffff` above the range and behaves as
//!   `TRUNC.S` for a negative argument (*ISA Summary* §8.3.340).
//! * **Traps** are not raised. The 2010 manual says current implementations
//!   neither trap on the `FCR` enables nor fault on its reserved bits
//!   (§4.3.11.4); the enables are stored and read back.
//!
//! # The divide and square-root sequences
//!
//! The ESP32's unit has no divide or square-root instruction. It has the
//! helpers from which a compiler builds both (*ISA Summary* §4.3.11.5):
//! `DIV0.S`/`SQRT0.S` start a Newton–Raphson iteration on an argument whose
//! exponent `NEXP01.S` has narrowed to `[1, 4)`, `MADDN.S` iterates,
//! `MKDADJ.S`/`MKSADJ.S` work out how far the narrowed answer has to be
//! scaled back, `ADDEXP.S`/`ADDEXPM.S` fold that adjustment into two of the
//! final operands' exponents, and `DIVN.S` does the last multiply-add with
//! the adjustment applied, rounding once.
//!
//! The manual specifies `NEXP01.S`, `ADDEXP.S`, `ADDEXPM.S` and `MADDN.S`
//! bit for bit, and this file follows it. It does **not** specify the
//! encoding `MKDADJ.S`/`MKSADJ.S` put the adjustment in, nor how `DIVN.S`
//! reads it back ("special exp interpretation"), nor the reciprocal table
//! `DIV0.S` and `SQRT0.S` look their first approximation up in. Those are
//! therefore this core's own, and are designed so that the published
//! sequences deliver the **correctly rounded IEEE result, with IEEE flags,
//! in all four rounding modes** — which is the one property the manual does
//! promise and the only one software can rely on:
//!
//! * `DIV0.S`, `SQRT0.S`, `RECIP0.S` and `RSQRT0.S` return a correctly
//!   rounded first approximation rather than a table lookup. Newton's
//!   iteration only converges faster from a better start.
//! * `MKDADJ.S` and `MKSADJ.S` encode the power-of-two scale `D` of the final
//!   answer (`2 * (Na - Nb)` for a divide, `Na` for a square root, where
//!   `NEXP01.S` scaled each argument by `4^-N`), or one of five special
//!   outcomes (NaN, ±infinity, ±0), as a ten-bit code split into two
//!   five-bit halves. The high half sits in the exponent field as
//!   `127 + 8 * hi` (so `ADDEXP.S` adds `8 * hi` to its target's exponent)
//!   and the low half in mantissa bits 21..14 as `127 + 8 * lo` (so
//!   `ADDEXPM.S` adds `8 * lo`). The adjustment's own flags — invalid for
//!   `0/0`, `inf/inf` and a negative square root, divide-by-zero for `x/0` —
//!   are raised here, as the manual says `MKDADJ.S` raises `V` and `Z`.
//! * `DIVN.S` recovers the code from the low three bits and high five bits
//!   of the two adjusted exponents — every value the sequences feed it has
//!   an unadjusted exponent in `124..=131` — and computes
//!   `(fr + fs * ft) * 2^D` exactly, rounding once to binary32's range and
//!   grid with `FCR.RM` (`crate::float::x87::fma_to`).
//!
//! Intermediate registers therefore hold values that differ from an
//! ESP32's in the low bits of the first approximations and in the encoding
//! of the adjustment; the end of each sequence does not. Tests run both
//! published sequences against `crate::float`'s own `div` and `sqrt` across
//! ordinary, subnormal, overflowing and special operands in every rounding
//! mode.

use crate::float::{
    self, B32, B64, Category, Env, Flags, InputSubnormal, IntOverflow, MinMax, Nan, Propagate,
    Round, Tininess,
};

use super::exec::{Exec, Flow, Trap, cause};
use super::isa::{self, Insn, Op};

/// The Xtensa floating-point personality, rounding to nearest.
pub(super) const ENV: Env = Env {
    round: Round::TiesEven,
    nan: Nan {
        propagate: Propagate::Default,
        default_sign: false,
    },
    tininess: Tininess::AfterRounding,
    subnormal_inputs: InputSubnormal::Exact,
    flush_outputs: false,
    flush_inexact: true,
    min_max: MinMax::NonNan,
    int_overflow: IntOverflow::SaturateNanMax,
};

/// The environment `FCR.RM` selects.
pub(super) const fn env(fcr: u32) -> Env {
    ENV.round(match fcr & 3 {
        0 => Round::TiesEven,
        1 => Round::TowardZero,
        2 => Round::TowardPositive,
        _ => Round::TowardNegative,
    })
}

/// `FSR`'s flag bits (2010 manual, §4.3.11.3): I at 7, U at 8, O at 9, Z at
/// 10, V at 11.
pub(super) const fn fsr_bits(f: Flags) -> u32 {
    let mut v = 0;
    if f.contains(Flags::INEXACT) {
        v |= 1 << 7;
    }
    if f.contains(Flags::UNDERFLOW) {
        v |= 1 << 8;
    }
    if f.contains(Flags::OVERFLOW) {
        v |= 1 << 9;
    }
    if f.contains(Flags::DIV_BY_ZERO) {
        v |= 1 << 10;
    }
    if f.contains(Flags::INVALID) {
        v |= 1 << 11;
    }
    v
}

const SIGN: u32 = 0x8000_0000;
const ONE: u32 = 0x3f80_0000;
/// The default NaN this core delivers.
pub(super) const DEFAULT_NAN: u32 = 0x7fc0_0000;

fn is_nan(x: u32) -> bool {
    x & 0x7fff_ffff > 0x7f80_0000
}

fn is_snan(x: u32) -> bool {
    float::classify::<B32>(u64::from(x)) == Category::SignalingNan
}

/// Exponent field.
const fn exp(x: u32) -> u32 {
    (x >> 23) & 0xff
}

/// Narrow `x` into `[1, 4)` by a power of four, keeping its sign
/// (`NEXP01.S`'s operation, without the negation). Returns the narrowed
/// value and the `N` with `x = narrowed * 4^N` for a finite non-zero `x`.
///
/// Infinities and NaNs keep their mantissa under exponent 127, and zeros
/// become 2.0 — the manual's "special values".
fn narrow(x: u32) -> (u32, i32) {
    let sign = x & SIGN;
    let mag = x & 0x7fff_ffff;
    if exp(x) == 0xff {
        return (sign | (127 << 23) | (x & 0x7f_ffff), 0);
    }
    if mag == 0 {
        return (sign | (128 << 23), 0);
    }
    // Normalize: the significand with its leading one at bit 23, and the
    // unbiased exponent of that leading one.
    let (sig, e) = if exp(x) == 0 {
        let shift = mag.leading_zeros() - 8;
        (mag << shift, -126 - shift as i32)
    } else {
        (mag & 0x7f_ffff | 0x80_0000, exp(x) as i32 - 127)
    };
    let n = e.div_euclid(2);
    let e2 = e - 2 * n;
    (sign | (((127 + e2) as u32) << 23) | (sig & 0x7f_ffff), n)
}

/// A ten-bit adjustment code ([module docs](self)).
mod code {
    pub(super) const NAN: u32 = 0;
    pub(super) const POS_INF: u32 = 1;
    pub(super) const NEG_INF: u32 = 2;
    pub(super) const POS_ZERO: u32 = 3;
    pub(super) const NEG_ZERO: u32 = 4;
    /// A scale `D` is coded as `D + BIAS`.
    pub(super) const BIAS: i32 = 512;
}

/// Pack a code into the `MKDADJ.S`/`MKSADJ.S` result.
fn pack_code(v: u32) -> u32 {
    let hi = (v >> 5) & 31;
    let lo = v & 31;
    let e = (127 + 8 * hi) & 0xff;
    let m = (127 + 8 * lo) & 0xff;
    (e << 23) | (m << 14)
}

/// Undo `ADDEXP`'s and `ADDEXPM`'s additions: the unadjusted exponent of a
/// value the sequence fed `DIVN.S` lies in `124..=131`.
fn unpack_adjusted(x: u32) -> (u32, u32) {
    let field = exp(x).wrapping_sub(124) & 0xff;
    let base = 124 + (field & 7);
    ((x & !(0xff << 23)) | (base << 23), field >> 3)
}

/// The code for a divide `a / b`, and the flags it raises.
fn divide_code(a: u32, b: u32) -> (u32, Flags) {
    let sign = (a ^ b) & SIGN != 0;
    let (inf, zero) = if sign {
        (code::NEG_INF, code::NEG_ZERO)
    } else {
        (code::POS_INF, code::POS_ZERO)
    };
    let a_inf = a & 0x7fff_ffff == 0x7f80_0000;
    let b_inf = b & 0x7fff_ffff == 0x7f80_0000;
    let a_zero = a & 0x7fff_ffff == 0;
    let b_zero = b & 0x7fff_ffff == 0;
    if is_nan(a) || is_nan(b) {
        let f = if is_snan(a) || is_snan(b) {
            Flags::INVALID
        } else {
            Flags::NONE
        };
        return (code::NAN, f);
    }
    if (a_zero && b_zero) || (a_inf && b_inf) {
        return (code::NAN, Flags::INVALID);
    }
    if a_inf {
        return (inf, Flags::NONE);
    }
    if b_zero {
        return (inf, Flags::DIV_BY_ZERO);
    }
    if a_zero || b_inf {
        return (zero, Flags::NONE);
    }
    let (_, na) = narrow(a);
    let (_, nb) = narrow(b);
    ((2 * (na - nb) + code::BIAS) as u32, Flags::NONE)
}

/// The code for `sqrt(a)`, and the flags it raises.
fn sqrt_code(a: u32) -> (u32, Flags) {
    if is_nan(a) {
        let f = if is_snan(a) {
            Flags::INVALID
        } else {
            Flags::NONE
        };
        return (code::NAN, f);
    }
    if a & 0x7fff_ffff == 0 {
        let z = if a & SIGN != 0 {
            code::NEG_ZERO
        } else {
            code::POS_ZERO
        };
        return (z, Flags::NONE);
    }
    if a & SIGN != 0 {
        return (code::NAN, Flags::INVALID);
    }
    if a == 0x7f80_0000 {
        return (code::POS_INF, Flags::NONE);
    }
    let (_, n) = narrow(a);
    ((n + code::BIAS) as u32, Flags::NONE)
}

/// `DIVN.S`: `(fr + fs * ft) * 2^D`, rounded once ([module docs](self)).
fn divn(fr: u32, fs: u32, ft: u32, env: Env) -> (u32, Flags) {
    let (q, lo) = unpack_adjusted(fr);
    let (y, hi) = unpack_adjusted(ft);
    let v = (hi << 5) | lo;
    match v {
        code::NAN => return (DEFAULT_NAN, Flags::NONE),
        code::POS_INF => return (0x7f80_0000, Flags::NONE),
        code::NEG_INF => return (0xff80_0000, Flags::NONE),
        code::POS_ZERO => return (0, Flags::NONE),
        code::NEG_ZERO => return (SIGN, Flags::NONE),
        _ => {}
    }
    let d = i64::from(v as i32 - code::BIAS);
    let wide = |x: u32| float::x87::from_binary::<B32>(u64::from(x), env).0;
    let qd = float::x87::scale(wide(q), d, env).0;
    let yd = float::x87::scale(wide(y), d, env).0;
    let (out, f) = float::x87::fma_to(wide(fs), yd, qd, <B32 as float::Format>::SPEC, env);
    let (bits, _) = float::x87::to_binary::<B32>(out, env);
    let f = Flags(f.0 & (Flags::OVERFLOW.0 | Flags::UNDERFLOW.0 | Flags::INEXACT.0));
    (bits as u32, f)
}

/// A correctly rounded `1 / x` at nearest, for the first-approximation
/// helpers.
fn recip(x: u32) -> (u32, Flags) {
    let (v, f) = float::div::<B32>(u64::from(ONE), u64::from(x), ENV);
    (v as u32, f)
}

/// `1 / sqrt(x)`, through binary64 and rounded to binary32 at nearest.
fn rsqrt(x: u32) -> (u32, Flags) {
    let (wide, f0) = float::convert::<B32, B64>(u64::from(x), ENV);
    let (root, f1) = float::sqrt::<B64>(wide, ENV);
    let (inv, f2) = float::div::<B64>(0x3ff0_0000_0000_0000, root, ENV);
    let (v, f3) = float::convert::<B64, B32>(inv, ENV);
    (v as u32, f0 | f1 | f2 | f3)
}

/// Execute one floating-point instruction.
#[allow(clippy::too_many_lines)]
pub(super) fn execute(ex: &mut Exec<'_>, insn: &Insn, w: u32) -> Result<Flow, Trap> {
    let (r, s, t) = (isa::r(w), isa::s(w), isa::t(w));
    let e = env(ex.st.fcr);
    let fr = ex.st.fr[r as usize];
    let fs = ex.st.fr[s as usize];
    let ft = ex.st.fr[t as usize];
    let mut flags = Flags::NONE;
    match insn.op {
        // -- arithmetic --------------------------------------------------
        Op::AddS | Op::SubS | Op::MulS => {
            let (a, b) = (u64::from(fs), u64::from(ft));
            let (v, f) = match insn.op {
                Op::AddS => float::add::<B32>(a, b, e),
                Op::SubS => float::sub::<B32>(a, b, e),
                _ => float::mul::<B32>(a, b, e),
            };
            ex.st.fr[r as usize] = v as u32;
            flags = f;
        }
        Op::MaddS | Op::MsubS | Op::MaddnS => {
            // `fr ± fs * ft` with no intermediate rounding. `MSUB.S` negates
            // the product, which is the same as negating `fs`.
            let a = if insn.op == Op::MsubS { fs ^ SIGN } else { fs };
            let env = if insn.op == Op::MaddnS { ENV } else { e };
            let (v, f) = float::fma::<B32>(u64::from(a), u64::from(ft), u64::from(fr), env);
            ex.st.fr[r as usize] = v as u32;
            if insn.op != Op::MaddnS {
                flags = f;
            }
        }
        Op::DivnS => {
            let (v, f) = divn(fr, fs, ft, e);
            ex.st.fr[r as usize] = v;
            flags = f;
        }

        // -- conversions -------------------------------------------------
        Op::RoundS | Op::TruncS | Op::FloorS | Op::CeilS | Op::UtruncS => {
            let round = match insn.op {
                Op::RoundS => Round::TiesEven,
                Op::FloorS => Round::TowardNegative,
                Op::CeilS => Round::TowardPositive,
                _ => Round::TowardZero,
            };
            let env = ENV.round(round);
            let unsigned = insn.op == Op::UtruncS && (fs & SIGN == 0 || is_nan(fs));
            let (v, f) = if unsigned {
                let (v, f) = float::to_unsigned_fixed::<B32>(u64::from(fs), 32, t, env);
                (v as u32, f)
            } else {
                let (v, f) = float::to_signed_fixed::<B32>(u64::from(fs), 32, t, env);
                (v as u32, f)
            };
            ex.st.set_a(r, v);
            flags = Flags(f.0 & (Flags::INVALID.0 | Flags::INEXACT.0));
        }
        Op::FloatS | Op::UfloatS => {
            let x = ex.st.a(s);
            let (v, f) = if insn.op == Op::FloatS {
                float::from_signed_fixed::<B32>(i64::from(x as i32), 32, t, e)
            } else {
                float::from_unsigned_fixed::<B32>(u64::from(x), 32, t, e)
            };
            ex.st.fr[r as usize] = v as u32;
            flags = f;
        }

        // -- moves -------------------------------------------------------
        Op::MovS => ex.st.fr[r as usize] = fs,
        Op::AbsS => ex.st.fr[r as usize] = fs & !SIGN,
        Op::NegS => ex.st.fr[r as usize] = fs ^ SIGN,
        Op::Rfr => ex.st.set_a(r, fs),
        Op::Wfr => ex.st.fr[r as usize] = ex.st.a(s),
        Op::ConstS => {
            // *ISA Summary* §8.3.68: 0.0, 1.0, 2.0, 0.5; 4..15 reserved.
            ex.st.fr[r as usize] = match s {
                0 => 0,
                1 => ONE,
                2 => 0x4000_0000,
                3 => 0x3f00_0000,
                _ => return Err(Trap::cause(cause::ILLEGAL)),
            };
        }
        Op::MoveqzS | Op::MovnezS | Op::MovltzS | Op::MovgezS => {
            let test = ex.st.a(t) as i32;
            let take = match insn.op {
                Op::MoveqzS => test == 0,
                Op::MovnezS => test != 0,
                Op::MovltzS => test < 0,
                _ => test >= 0,
            };
            if take {
                ex.st.fr[r as usize] = fs;
            }
        }
        Op::MovfS | Op::MovtS => {
            if ex.b(t) == (insn.op == Op::MovtS) {
                ex.st.fr[r as usize] = fs;
            }
        }

        // -- comparisons -------------------------------------------------
        Op::UnS | Op::OeqS | Op::UeqS | Op::OltS | Op::UltS | Op::OleS | Op::UleS => {
            let unordered = is_nan(fs) || is_nan(ft);
            let ord = float::compare::<B32>(u64::from(fs), u64::from(ft));
            use core::cmp::Ordering::{Equal, Less};
            let v = match insn.op {
                Op::UnS => unordered,
                Op::OeqS => ord == Some(Equal),
                Op::UeqS => unordered || ord == Some(Equal),
                Op::OltS => ord == Some(Less),
                Op::UltS => unordered || ord == Some(Less),
                Op::OleS => matches!(ord, Some(Less | Equal)),
                _ => unordered || matches!(ord, Some(Less | Equal)),
            };
            // OLT.S and OLE.S signal on any NaN; the others only on a
            // signalling one (*ISA Summary*, OEQ.S and OLT.S).
            let signals = if matches!(insn.op, Op::OltS | Op::OleS) {
                unordered
            } else {
                is_snan(fs) || is_snan(ft)
            };
            if signals {
                flags = Flags::INVALID;
            }
            ex.set_b(r, v);
        }

        // -- loads and stores --------------------------------------------
        Op::Lsi | Op::Ssi | Op::Lsip | Op::Ssip => {
            let base = ex.st.a(s);
            let off = isa::imm8(w) << 2;
            let post = ex.cfg_fp_post_increment();
            let updates = matches!(insn.op, Op::Lsip | Op::Ssip);
            // LSIP/SSIP access the base and then add the offset; the older
            // option's LSIU/SSIU, in the same encoding slot, access
            // `base + offset` and write that back.
            let addr = if updates && post {
                base
            } else {
                base.wrapping_add(off)
            };
            if matches!(insn.op, Op::Lsi | Op::Lsip) {
                let v = ex.load(addr, 4)?;
                ex.st.fr[t as usize] = v;
            } else {
                ex.store(addr, 4, ft)?;
            }
            if updates {
                ex.st.set_a(s, base.wrapping_add(off));
            }
        }
        Op::Lsx | Op::Ssx | Op::Lsxp | Op::Ssxp => {
            let base = ex.st.a(s);
            let off = ex.st.a(t);
            let post = ex.cfg_fp_post_increment();
            let updates = matches!(insn.op, Op::Lsxp | Op::Ssxp);
            let addr = if updates && post {
                base
            } else {
                base.wrapping_add(off)
            };
            if matches!(insn.op, Op::Lsx | Op::Lsxp) {
                let v = ex.load(addr, 4)?;
                ex.st.fr[r as usize] = v;
            } else {
                ex.store(addr, 4, fr)?;
            }
            if updates {
                ex.st.set_a(s, base.wrapping_add(off));
            }
        }

        // -- the divide and square-root helpers --------------------------
        Op::Nexp01S => ex.st.fr[r as usize] = narrow(fs).0 ^ SIGN,
        Op::Div0S => ex.st.fr[r as usize] = recip(narrow(fs).0).0,
        Op::Sqrt0S => ex.st.fr[r as usize] = rsqrt(narrow(fs).0 & !SIGN).0,
        Op::Recip0S => {
            let (v, f) = recip(fs);
            ex.st.fr[r as usize] = v;
            flags = f;
        }
        Op::Rsqrt0S => {
            let (v, f) = rsqrt(fs);
            ex.st.fr[r as usize] = v;
            flags = Flags(f.0 & (Flags::INVALID.0 | Flags::DIV_BY_ZERO.0 | Flags::INEXACT.0));
        }
        Op::MkdadjS => {
            let (v, f) = divide_code(fs, fr);
            ex.st.fr[r as usize] = pack_code(v);
            flags = f;
        }
        Op::MksadjS => {
            let (v, f) = sqrt_code(fs);
            ex.st.fr[r as usize] = pack_code(v);
            flags = f;
        }
        Op::AddexpS => {
            // *ISA Summary* §8.3.3: sign xor, exponent sum less the bias,
            // mantissa unchanged.
            let sign = (fr ^ fs) & SIGN;
            let e = (exp(fr) + exp(fs)).wrapping_sub(127) & 0xff;
            ex.st.fr[r as usize] = sign | (e << 23) | (fr & 0x7f_ffff);
        }
        Op::AddexpmS => {
            // §8.3.5: the same, with fs[22] as the sign and fs[21..14] as
            // the exponent.
            let sign = (fr ^ (fs << 9)) & SIGN;
            let e = (exp(fr) + ((fs >> 14) & 0xff)).wrapping_sub(127) & 0xff;
            ex.st.fr[r as usize] = sign | (e << 23) | (fr & 0x7f_ffff);
        }
        _ => return Err(Trap::cause(cause::ILLEGAL)),
    }
    ex.st.fsr |= fsr_bits(flags);
    Ok(Flow::Next)
}

#[cfg(test)]
mod tests;
