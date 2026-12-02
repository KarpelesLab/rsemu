//! The RP2350 double-precision coprocessor (`DCP`, datasheet §3.6.2):
//! coprocessors 4 and 5 of one Cortex-M33.
//!
//! The DCP is not an FPU. It is a few thousand gates of *integer* datapath —
//! two unpacked operands, a wide adder, a shifter-normaliser, a rounder and
//! two small approximation tables — that the processor drives through
//! "canned" instruction sequences, doing the multiplications itself with
//! `UMULL`. pico-sdk routes every `double` operation through it by default
//! (`pico_double`: `__aeabi_dadd`, `__aeabi_dmul`, `__aeabi_ddiv`, `sqrt`,
//! `fma`, the comparisons and the conversions), so a stock image executes a
//! coprocessor-4 instruction at its first `double`.
//!
//! Everything here is integer arithmetic on the registers below. There is no
//! host floating point, so results are the same on every host.
//!
//! # State (§3.6.2.3)
//!
//! | Register | Width | |
//! | --- | --- | --- |
//! | `xm`, `ym` | 64 | mantissas. A "write unpacked" sets the top two bits to `01`, the fraction below them and the rest to zero: Q62, `1 ≤ m < 2` |
//! | `xe`, `ye` | 14 | exponents, two's complement, biased as a `double`'s field is (a single is rebiased by +896 on the way in) |
//! | `xf`, `yf` | 4 | sign, zero, infinity, NaN |
//! | status | 9 | the alignment shift (6), the magnitude comparison (2), "engaged" (1) |
//!
//! Six 32-bit words in all, per instance. Each core has **two** instances,
//! one per security state: coprocessor 4 is the instance of the state the
//! processor is in, coprocessor 5 the Non-secure one, reachable only from
//! Secure code. One `rp.dcp` object is one core's pair; bind it as `cp4`
//! (and as `cp5` for firmware that manages a Non-secure world's context).
//!
//! # The instructions (§3.6.2.5, tables 114–116)
//!
//! The mnemonics and encodings are pico-sdk's `dcp_instr.inc.S`. Every one
//! takes a single cycle; none stalls.
//!
//! * **`MCRR`** — `WXUP`/`WYUP` unpack a double into X or Y, `WXYU` two
//!   singles into both; `WXMD`/`WYMD`/`WEFD` restore saved state; `WXMS`,
//!   `WXMO`, `WXDD`, `WXDQ`, `WXFM`, `WXFD`, `WXFQ` take a product, quotient
//!   or root the processor computed and combine the exponents and signs;
//!   `WXIC`/`WXUC`/`WXDC`/`WXFC` set up a conversion against the constant
//!   2⁵²+2³².
//! * **`CDP`** — `INIT`; `ADD0` (compare, set the status); `ADD1`/`SUB1`
//!   (align and add); `SQR0` (halve the exponent); `NORM`, `NRDD`, `NRDF`
//!   (normalise, and round to 53 or 24 bits, to nearest, ties to even);
//!   `NTDC`/`NRDC` (normalise and truncate or round to an integer).
//! * **`MRC`/`MRRC`** — `RDDA/S/M/D/Q/G` and `RDFA/S/M/D/Q/G` pack X as the
//!   result of an add, subtract, multiply, divide, square root or
//!   conversion, with that operation's rules for zeroes, infinities and
//!   NaNs; `RDIC`/`RDUC` read a saturated integer; `RCMP` the comparison as
//!   `NZCV`; `RXVD` the X flags; `RXMD`/`RYMD`/`REFD` the raw state;
//!   `RXMS`/`RYMS`/`RXYH` mantissas for the processor to multiply; `RYMR`
//!   and `RXMQ` a mantissa with a reciprocal or reciprocal-square-root
//!   estimate. The `2` form of each (`mrc2`, `mrrc2`: the `P` mnemonics)
//!   reads the same thing and leaves "engaged" alone.
//!
//! Anything else on the coprocessor — an unlisted encoding, a `2` form of a
//! write or a `CDP`, `MCR`, coprocessor 5 from Non-secure state — is
//! UNDEFINED here; the datasheet does not say what silicon does with them.
//!
//! # IEEE 754 (§3.6.2.9)
//!
//! With pico-sdk's sequences the results are correctly rounded (to nearest,
//! ties to even) "with the exception that denormals are flushed to zero on
//! input and output": an operand with a zero exponent field *is* a zero of
//! its sign, and a result whose rounded exponent falls below the smallest
//! normal is a zero of its sign. Overflow gives an infinity. A NaN result is
//! the positive quiet NaN `0x7ff8_0000_0000_0000` (`0x7fc0_0000`); payloads
//! do not propagate.
//!
//! # What the datasheet says, and what this model had to decide
//!
//! The datasheet gives the registers, the one-line effect of each
//! instruction and one worked sequence, and says the coprocessor "is only
//! meant to be used with the canned instruction sequences". It does not
//! give the datapath bit for bit. Where it is silent, the semantics here are
//! the ones pico-sdk's sequences (`dcp_canned.inc.S`, `double_aeabi_dcp.S`,
//! `double_fma_dcp.S`, `float_aeabi_dcp.S`; BSD-3-Clause) *require* in order
//! to produce correctly rounded results, and the unit tests run
//! transcriptions of those sequences against this model to hold them there.
//! The consequence to be plain about: **the value a canned sequence returns
//! is right; the contents of the registers part-way through one are this
//! model's, and need not be silicon's.** Only an interrupt handler that
//! saves the state (`PXMD`/`PYMD`/`REFD`) sees those, and it gets back
//! exactly what it saved. The decisions:
//!
//! * **Formats the processor sees.** `RXMS`/`RYMS` with shift `s` return the
//!   mantissa shifted right `s` places (Q62−s, the datasheet's words).
//!   `RXYH` returns `xm[63:32]` low and `ym[63:32]` high. `RXMQ` returns the
//!   estimate low and `xm[63:32]` high. `RYMR` returns the estimate low and
//!   **`ym[62:31]`** high — Q31, not the Q30 that "ym hi" suggests: the
//!   Newton step that follows (`umull`, `mvn …, lsl #2`, `smmlar`) converges
//!   only for a Q31 estimate against a Q31 divisor, and a Q30 divisor gives
//!   garbage for every input.
//! * **The two tables** "implemented as random logic" are not published.
//!   Here the reciprocal estimate is the Q31 reciprocal of the midpoint of
//!   the divisor's top eight fraction bits, and the root estimate the Q31
//!   reciprocal square root at a fixed point inside the interval the
//!   radicand's top eight bits select. The sequences refine either by Newton
//!   steps and then correct against an exact remainder, so the correctly
//!   rounded results do not depend on the table. `ddiv_fast`, `sqrt_fast`,
//!   `fdiv_fast` and `sqrtf_fast` skip that correction and are documented as
//!   "do not round correctly": their last bit can differ from silicon's.
//! * **Sticky bits.** The adder is 64 bits wide and an alignment shift is at
//!   most 63, so `ADD1`/`SUB1` OR the bits a shift loses into bit 0 of the
//!   shifted operand. That is sufficient for correct rounding of a sum or a
//!   difference and is the least hardware that is.
//! * **Signs and special values are resolved when the result is read**, from
//!   the two flag registers, the comparison and which read it is (`RDDA` or
//!   `RDDS`, and so on) — which is why there is a read per operation. `WXMO`,
//!   `WXDD`, `WXFM` and `WXFD` XOR the signs into `xf`, as the datasheet
//!   says.
//! * **Exponent offsets.** A product written by `WXMO`/`WXFM` is Q60, a
//!   quotient by `WXDD` Q57 and by `WXFD` Q61, a root by `WXDQ` Q60 and by
//!   `WXFQ` Q61; each write adjusts `xe` so that `xm` reads as Q62 again.
//!   `SQR0` halves the unbiased exponent, doubling the mantissa when it was
//!   odd.
//! * **Conversions to an integer** saturate, and take an infinity or a NaN
//!   by its sign — what pico-sdk's own software paths do with them.
//!   `NRDC` rounds to nearest, ties to even.
//! * **`RCMP`** returns `N` = engaged (as it was before the read; `PCMP;
//!   bmi` is how the SDK tests it), `Z` = equal, `C` = X ≥ Y, `V` =
//!   unordered, in bits 31–28; `C` and `Z` are clear when unordered. Zeroes
//!   of either sign are equal.
//! * **`RXVD`** returns `xf` in bits 31–28 — sign, zero, infinity, NaN, so
//!   that `N` is the sign and `Z` "is zero" when moved to the flags — and
//!   zero for the `VERSION` field, whose value the datasheet does not give.
//! * **`REFD`/`WEFD`** carry `xe` in bits 13:0 and `xf` in bits 31:28 of the
//!   low word, `ye` and `yf` likewise in the high word, and the status in
//!   bits 24:16 of the high word. Only the flag positions are fixed by the
//!   SDK (`fma` tests `0x7000_0000` of each word); the rest is this model's
//!   layout.
//! * **Engaged.** Set by every write and operation and by the mid-sequence
//!   reads (`RXMS`, `RYMS`, `RXYH`, `RYMR`, `RXMQ`), cleared by `INIT` and by
//!   the reads that end a sequence. Of the three state reads the instruction
//!   table says `RYMD` clears it and `RXMD`/`REFD` are identical to their
//!   `P` forms, while §3.6.2.4's prose says "the last" clears it; the table
//!   is followed. `WXMD`/`WYMD` leave it alone and `WEFD` restores it.
//!
//! # Reset
//!
//! Every reset zeroes both instances, as `INIT` does.
//!
//! ```text
//! object dcp0 "rp.dcp" { }
//! object cpu0 "cpu.arm.v7m" { part = "cortex-m33f", cp4 = dcp0, cp5 = dcp0, ... }
//! ```
//!
//! # Sources
//!
//! RP2350 datasheet §3.6.2; pico-sdk (BSD-3-Clause)
//! `hardware_dcp/include/hardware/dcp_instr.inc.S` for the encodings and
//! `dcp_canned.inc.S`, `pico_double/double_aeabi_dcp.S`,
//! `pico_double/double_fma_dcp.S` and `pico_float/float_aeabi_dcp.S` for how
//! each instruction is used; IEEE 754 for what the results must be. No
//! emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::cmp::Ordering;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::rp2::rcp::{Encoding, Form};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::machine::realize::Instance;
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "rp.dcp";
/// Still 1: the stub this replaced saved nothing, and a machine that gains
/// this model also gains `rp.gpioc`, which changes its shape — no snapshot
/// from before can be resumed either way, so there is nothing to migrate.
const STATE_VERSION: u32 = 1;

/// Flag register: the value is negative.
pub const F_SIGN: u8 = 8;
/// Flag register: the value is a zero (or a denormal, which is flushed).
pub const F_ZERO: u8 = 4;
/// Flag register: the value is an infinity.
pub const F_INF: u8 = 2;
/// Flag register: the value is a NaN.
pub const F_NAN: u8 = 1;

/// Status: the alignment shift.
pub const ST_SHIFT: u16 = 0x3f;
/// Status: the magnitudes are equal.
pub const ST_EQ: u16 = 0x40;
/// Status: X's magnitude is the greater.
pub const ST_GT: u16 = 0x80;
/// Status: a canned sequence is in progress.
pub const ST_ENGAGED: u16 = 0x100;

const EXP_MASK: u16 = 0x3fff;
/// The exponent bias of a double, and of `xe`/`ye`.
const BIAS: i32 = 1023;
/// What rebiases a single's exponent field as a double's.
const SINGLE_REBIAS: i32 = 1023 - 127;
/// A normalised mantissa's leading one.
const ONE: u64 = 1 << 62;
/// The mantissa of 2⁵²+2³², the constant the conversions add or subtract.
const CONV_M: u64 = ONE | 1 << 42;
/// Its exponent.
const CONV_E: u16 = 1075;
const NAN_D: u64 = 0x7ff8_0000_0000_0000;
const NAN_F: u32 = 0x7fc0_0000;

/// A DCP instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(missing_docs)] // The variants are the datasheet's mnemonics.
pub enum Op {
    Init,
    Add0,
    Add1,
    Sub1,
    Sqr0,
    Norm,
    Nrdf,
    Nrdd,
    Ntdc,
    Nrdc,
    Wxmd,
    Wymd,
    Wefd,
    Wxup,
    Wyup,
    Wxyu,
    Wxms,
    Wxmo,
    Wxdd,
    Wxdq,
    Wxuc,
    Wxic,
    Wxdc,
    Wxfc,
    Wxfm,
    Wxfd,
    Wxfq,
    Rxvd,
    Rcmp,
    Rdfa,
    Rdfs,
    Rdfm,
    Rdfd,
    Rdfq,
    Rdfg,
    Rdic,
    Rduc,
    Rxmd,
    Rymd,
    Refd,
    /// `RXMS` with its shift.
    Rxms(u8),
    /// `RYMS` with its shift.
    Ryms(u8),
    Rxyh,
    Rymr,
    Rxmq,
    Rdda,
    Rdds,
    Rddm,
    Rddd,
    Rddq,
    Rddg,
}

impl Op {
    /// Decode an instruction on coprocessor 4 or 5, or `None` for one the
    /// DCP does not have.
    #[must_use]
    pub const fn decode(e: Encoding) -> Option<Op> {
        Some(match (e.form, e.opc1, e.crm, e.opc2) {
            (Form::Cdp, ..) if e.crn != 0 || e.crd != 0 => return None,
            (Form::Cdp, 0, 0, 0) => Op::Init,
            (Form::Cdp, 0, 1, 0) => Op::Add0,
            (Form::Cdp, 1, 1, 0) => Op::Add1,
            (Form::Cdp, 1, 1, 1) => Op::Sub1,
            (Form::Cdp, 2, 1, 0) => Op::Sqr0,
            (Form::Cdp, 8, 2, 0) => Op::Norm,
            (Form::Cdp, 8, 2, 1) => Op::Nrdf,
            (Form::Cdp, 8, 0, 1) => Op::Nrdd,
            (Form::Cdp, 8, 0, 2) => Op::Ntdc,
            (Form::Cdp, 8, 0, 3) => Op::Nrdc,
            (Form::Mcrr, 0, 0, _) => Op::Wxmd,
            (Form::Mcrr, 0, 1, _) => Op::Wymd,
            (Form::Mcrr, 0, 2, _) => Op::Wefd,
            (Form::Mcrr, 1, 0, _) => Op::Wxup,
            (Form::Mcrr, 1, 1, _) => Op::Wyup,
            (Form::Mcrr, 1, 2, _) => Op::Wxyu,
            (Form::Mcrr, 2, 0, _) => Op::Wxms,
            (Form::Mcrr, 3, 0, _) => Op::Wxmo,
            (Form::Mcrr, 4, 0, _) => Op::Wxdd,
            (Form::Mcrr, 5, 0, _) => Op::Wxdq,
            (Form::Mcrr, 6, 0, _) => Op::Wxuc,
            (Form::Mcrr, 7, 0, _) => Op::Wxic,
            (Form::Mcrr, 8, 0, _) => Op::Wxdc,
            (Form::Mcrr, 9, 2, _) => Op::Wxfc,
            (Form::Mcrr, 10, 0, _) => Op::Wxfm,
            (Form::Mcrr, 11, 0, _) => Op::Wxfd,
            (Form::Mcrr, 12, 0, _) => Op::Wxfq,
            (Form::Mrc, ..) if e.crn != 0 || e.opc1 != 0 => return None,
            (Form::Mrc, _, 0, 0) => Op::Rxvd,
            (Form::Mrc, _, 0, 1) => Op::Rcmp,
            (Form::Mrc, _, 2, 0) => Op::Rdfa,
            (Form::Mrc, _, 2, 1) => Op::Rdfs,
            (Form::Mrc, _, 2, 2) => Op::Rdfm,
            (Form::Mrc, _, 2, 3) => Op::Rdfd,
            (Form::Mrc, _, 2, 4) => Op::Rdfq,
            (Form::Mrc, _, 2, 5) => Op::Rdfg,
            (Form::Mrc, _, 3, 0) => Op::Rdic,
            (Form::Mrc, _, 3, 1) => Op::Rduc,
            (Form::Mrrc, 0, 8, _) => Op::Rxmd,
            (Form::Mrrc, 0, 9, _) => Op::Rymd,
            (Form::Mrrc, 0, 10, _) => Op::Refd,
            (Form::Mrrc, s, 4, _) => Op::Rxms(s),
            (Form::Mrrc, s, 5, _) => Op::Ryms(s),
            (Form::Mrrc, 1, 1, _) => Op::Rxyh,
            (Form::Mrrc, 2, 1, _) => Op::Rymr,
            (Form::Mrrc, 4, 1, _) => Op::Rxmq,
            (Form::Mrrc, 1, 0, _) => Op::Rdda,
            (Form::Mrrc, 3, 0, _) => Op::Rdds,
            (Form::Mrrc, 5, 0, _) => Op::Rddm,
            (Form::Mrrc, 7, 0, _) => Op::Rddd,
            (Form::Mrrc, 9, 0, _) => Op::Rddq,
            (Form::Mrrc, 11, 0, _) => Op::Rddg,
            _ => return None,
        })
    }
}

/// How a result read treats zeroes, infinities and NaNs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Add,
    Sub,
    Mul,
    Div,
    Sqrt,
    General,
}

/// A result before it is packed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Value {
    Nan,
    Inf(bool),
    Zero(bool),
    /// `xm`/`xe`, with this sign.
    Finite(bool),
}

/// Integer square root, rounded down.
const fn isqrt(n: u128) -> u128 {
    let mut root = 0u128;
    let mut bit = 1u128 << 126;
    let mut n = n;
    while bit > n {
        bit >>= 2;
    }
    while bit != 0 {
        if n >= root + bit {
            n -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    root
}

/// The reciprocal estimates: entry `i` is the Q31 reciprocal of the midpoint
/// of `[1 + i/256, 1 + (i+1)/256)`. Always below 2³¹, which the sequence's
/// signed multiplies need.
const RECIP: [u32; 256] = {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        table[i] = ((1u64 << 40) / (2 * (256 + i as u64) + 1)) as u32;
        i += 1;
    }
    table
};

/// Where in its interval a root estimate is taken, in quarters: the middle.
///
/// This is not a free choice. pico-sdk's square root does signed multiplies
/// by the refined estimate, so two Newton steps from here must stay below
/// 2³¹ for a radicand of exactly 1, which needs the first entry to err low
/// by enough; and its remainder must fit 32 bits, which needs it not to err
/// by much. Against the tests, the quarter points 2 and 3 give correctly
/// rounded roots everywhere and 1 and 4 do not — the real table, whatever it
/// holds, is under the same two constraints.
const RSQRT_POINT: u128 = 2;

/// The reciprocal-square-root estimates for a radicand in `[1, 4)`: entry
/// `i - 64` is Q31 `1/sqrt((i + RSQRT_POINT/4) / 64)`.
const RSQRT: [u32; 192] = {
    let mut table = [0u32; 192];
    let mut i = 64;
    while i < 256 {
        table[i - 64] = isqrt((1u128 << 70) / (4 * i as u128 + RSQRT_POINT)) as u32;
        i += 1;
    }
    table
};

/// One DCP instance: the six words of §3.6.2.3.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Engine {
    /// The X mantissa.
    pub xm: u64,
    /// The Y mantissa.
    pub ym: u64,
    /// The X exponent, 14 bits.
    pub xe: u16,
    /// The Y exponent, 14 bits.
    pub ye: u16,
    /// The X flags, 4 bits.
    pub xf: u8,
    /// The Y flags, 4 bits.
    pub yf: u8,
    /// The status register, 9 bits.
    pub status: u16,
}

/// A 14-bit exponent register as a number.
const fn exp(e: u16) -> i32 {
    ((e as i32) << 18) >> 18
}

/// A number as a 14-bit exponent register.
const fn exp_reg(e: i32) -> u16 {
    e as u16 & EXP_MASK
}

/// Unpack a double: mantissa, exponent, flags.
const fn unpack_double(bits: u64) -> (u64, u16, u8) {
    let field = ((bits >> 52) & 0x7ff) as u16;
    let frac = bits & ((1 << 52) - 1);
    let mut flags = if bits >> 63 != 0 { F_SIGN } else { 0 };
    if field == 0 {
        flags |= F_ZERO;
    } else if field == 0x7ff {
        flags |= if frac == 0 { F_INF } else { F_NAN };
    }
    (ONE | frac << 10, field, flags)
}

/// Unpack a single, rebiasing its exponent as a double's.
const fn unpack_single(bits: u32) -> (u64, u16, u8) {
    let field = ((bits >> 23) & 0xff) as i32;
    let frac = (bits & 0x7f_ffff) as u64;
    let mut flags = if bits >> 31 != 0 { F_SIGN } else { 0 };
    let mut e = field + SINGLE_REBIAS;
    if field == 0 {
        flags |= F_ZERO;
        e = 0;
    } else if field == 0xff {
        flags |= if frac == 0 { F_INF } else { F_NAN };
        e = 0x7ff;
    }
    (ONE | frac << 39, e as u16, flags)
}

impl Engine {
    fn x_is(&self, flag: u8) -> bool {
        self.xf & flag != 0
    }

    fn y_is(&self, flag: u8) -> bool {
        self.yf & flag != 0
    }

    /// Whether `ADD0` found X's magnitude at least Y's.
    fn x_larger(&self) -> bool {
        self.status & (ST_GT | ST_EQ) != 0
    }

    fn set_xe(&mut self, e: i32) {
        self.xe = exp_reg(e);
    }

    // -- the operations ------------------------------------------------------

    /// `ADD0`: compare the magnitudes and find the alignment shift.
    fn add0(&mut self) {
        let (xz, yz) = (self.x_is(F_ZERO), self.y_is(F_ZERO));
        let order = match (xz, yz) {
            (true, true) => Ordering::Equal,
            (true, false) => Ordering::Less,
            (false, true) => Ordering::Greater,
            (false, false) => (exp(self.xe), self.xm).cmp(&(exp(self.ye), self.ym)),
        };
        let shift = (exp(self.xe) - exp(self.ye)).unsigned_abs().min(63) as u16;
        self.status = shift
            | match order {
                Ordering::Greater => ST_GT,
                Ordering::Equal => ST_EQ,
                Ordering::Less => 0,
            };
    }

    /// `ADD1` and `SUB1`: shift the smaller operand into line and add or
    /// subtract the magnitudes, as the signs and the instruction say.
    fn add1(&mut self, subtract: bool) {
        let xm = if self.x_is(F_ZERO) { 0 } else { self.xm };
        let ym = if self.y_is(F_ZERO) { 0 } else { self.ym };
        let (large, small, e) = if self.x_larger() {
            (xm, ym, self.xe)
        } else {
            (ym, xm, self.ye)
        };
        let shift = u32::from(self.status & ST_SHIFT);
        let aligned = if shift == 0 {
            small
        } else {
            // What the shift loses is kept as a sticky bit.
            small >> shift | u64::from(small << (64 - shift) != 0)
        };
        let differ = self.x_is(F_SIGN) != (self.y_is(F_SIGN) != subtract);
        self.xm = if differ {
            large.wrapping_sub(aligned)
        } else {
            large.wrapping_add(aligned)
        };
        self.xe = e;
    }

    /// `SQR0`: make the unbiased exponent even and halve it.
    fn sqr0(&mut self) {
        let e = exp(self.xe) - BIAS;
        if e & 1 != 0 {
            self.xm = self.xm.wrapping_shl(1);
        }
        self.set_xe((e >> 1) + BIAS);
    }

    /// Bring the leading one of `xm` to bit 62, keeping what a right shift
    /// loses as a sticky bit.
    fn normalise(&mut self) {
        if self.xm == 0 {
            return;
        }
        let lz = self.xm.leading_zeros() as i32;
        if lz == 0 {
            self.xm = self.xm >> 1 | self.xm & 1;
        } else {
            self.xm <<= lz - 1;
        }
        self.set_xe(exp(self.xe) - (lz - 1));
    }

    /// Round a normalised `xm` to nearest, ties to even, dropping its low
    /// `drop` bits.
    fn round(&mut self, drop: u32) {
        let unit = 1u64 << drop;
        let frac = self.xm & (unit - 1);
        self.xm &= !(unit - 1);
        let half = unit >> 1;
        if frac > half || (frac == half && self.xm & unit != 0) {
            self.bump(unit);
        }
    }

    /// Add one unit to a normalised `xm`, renormalising on a carry out.
    fn bump(&mut self, unit: u64) {
        self.xm = self.xm.wrapping_add(unit);
        if self.xm >> 63 != 0 {
            self.xm >>= 1;
            self.set_xe(exp(self.xe) + 1);
        }
    }

    /// `NTDC` and `NRDC`: normalise, then make `xm` an integer — truncating
    /// the value that was converted towards zero, or rounding it to nearest.
    fn integerise(&mut self, nearest: bool) {
        self.normalise();
        if self.xm == 0 {
            return;
        }
        // The bit of `xm` that is worth one.
        let units = BIAS + 62 - exp(self.xe);
        if units <= 0 {
            return;
        }
        // X was added to a positive integer. Where that left a positive sum
        // of unlike signs, the sum shrinks as X grows, so truncating X
        // towards zero rounds the sum up.
        let up = !self.x_larger() && self.x_is(F_SIGN) != self.y_is(F_SIGN);
        if units > 63 {
            // All fraction, and less than a half.
            if up && !nearest {
                self.xm = ONE;
                self.set_xe(BIAS);
            } else {
                self.xm = 0;
            }
            return;
        }
        if nearest {
            self.round(units as u32);
        } else {
            let unit = 1u64 << units;
            let frac = self.xm & (unit - 1);
            self.xm &= !(unit - 1);
            if up && frac != 0 {
                self.bump(unit);
            }
        }
    }

    // -- the reads -----------------------------------------------------------

    /// What X holds, as the result of a `kind` operation.
    fn value(&self, kind: Kind) -> Value {
        let (xs, xz, xi, xn) = (
            self.x_is(F_SIGN),
            self.x_is(F_ZERO),
            self.x_is(F_INF),
            self.x_is(F_NAN),
        );
        let (ys, yz, yi, yn) = (
            self.y_is(F_SIGN),
            self.y_is(F_ZERO),
            self.y_is(F_INF),
            self.y_is(F_NAN),
        );
        let finite = |sign: bool| {
            if self.xm == 0 {
                Value::Zero(sign)
            } else {
                Value::Finite(sign)
            }
        };
        match kind {
            Kind::Add | Kind::Sub => {
                let ys = ys != (kind == Kind::Sub);
                if xn || yn || (xi && yi && xs != ys) {
                    Value::Nan
                } else if xi {
                    Value::Inf(xs)
                } else if yi {
                    Value::Inf(ys)
                } else if xz && yz {
                    Value::Zero(xs && ys)
                } else if self.xm == 0 {
                    // An exact cancellation is +0 when rounding to nearest.
                    Value::Zero(false)
                } else {
                    Value::Finite(if self.x_larger() { xs } else { ys })
                }
            }
            // `xs` is already the XOR of the two signs.
            Kind::Mul => {
                if xn || yn || (xz && yi) || (xi && yz) {
                    Value::Nan
                } else if xi || yi {
                    Value::Inf(xs)
                } else if xz || yz {
                    Value::Zero(xs)
                } else {
                    finite(xs)
                }
            }
            Kind::Div => {
                if xn || yn || (xz && yz) || (xi && yi) {
                    Value::Nan
                } else if xi || yz {
                    Value::Inf(xs)
                } else if xz || yi {
                    Value::Zero(xs)
                } else {
                    finite(xs)
                }
            }
            Kind::Sqrt => {
                if xn {
                    Value::Nan
                } else if xz {
                    Value::Zero(xs)
                } else if xs {
                    Value::Nan
                } else if xi {
                    Value::Inf(false)
                } else {
                    finite(false)
                }
            }
            Kind::General => {
                if xn {
                    Value::Nan
                } else if xi {
                    Value::Inf(xs)
                } else if xz {
                    Value::Zero(xs)
                } else {
                    finite(xs)
                }
            }
        }
    }

    /// Pack X as a double.
    fn double(&self, kind: Kind) -> u64 {
        let signed = |sign: bool, rest: u64| u64::from(sign) << 63 | rest;
        match self.value(kind) {
            Value::Nan => NAN_D,
            Value::Inf(s) => signed(s, 0x7ff << 52),
            Value::Zero(s) => signed(s, 0),
            Value::Finite(s) => {
                let e = exp(self.xe);
                if e >= 0x7ff {
                    signed(s, 0x7ff << 52)
                } else if e <= 0 {
                    signed(s, 0)
                } else {
                    signed(s, (e as u64) << 52 | (self.xm >> 10) & ((1 << 52) - 1))
                }
            }
        }
    }

    /// Pack X as a single.
    fn single(&self, kind: Kind) -> u32 {
        let signed = |sign: bool, rest: u32| u32::from(sign) << 31 | rest;
        match self.value(kind) {
            Value::Nan => NAN_F,
            Value::Inf(s) => signed(s, 0xff << 23),
            Value::Zero(s) => signed(s, 0),
            Value::Finite(s) => {
                let e = exp(self.xe) - SINGLE_REBIAS;
                if e >= 0xff {
                    signed(s, 0xff << 23)
                } else if e <= 0 {
                    signed(s, 0)
                } else {
                    signed(s, (e as u32) << 23 | (self.xm >> 39) as u32 & 0x7f_ffff)
                }
            }
        }
    }

    /// `RDIC` and `RDUC`: X less 2⁵²+2³², saturated to an `int32_t` or a
    /// `uint32_t`.
    fn integer(&self, signed: bool) -> u32 {
        let negative = if self.x_larger() {
            self.x_is(F_SIGN)
        } else {
            self.y_is(F_SIGN)
        };
        let units = BIAS + 62 - exp(self.xe);
        let magnitude: i128 = if self.xm == 0 || units > 63 {
            0
        } else if units < 0 {
            // Far past any integer this can return.
            1 << 100
        } else {
            i128::from(self.xm >> units)
        };
        let sum = if negative { -magnitude } else { magnitude };
        let value = sum - ((1 << 52) + (1 << 32));
        if signed {
            value.clamp(i128::from(i32::MIN), i128::from(i32::MAX)) as i32 as u32
        } else {
            value.clamp(0, i128::from(u32::MAX)) as u32
        }
    }

    /// `RCMP`: the comparison of X with Y as `NZCV`.
    fn compare(&self) -> u32 {
        let engaged = u32::from(self.status & ST_ENGAGED != 0) << 31;
        if self.x_is(F_NAN) || self.y_is(F_NAN) {
            return engaged | 1 << 28;
        }
        let magnitude = if self.status & ST_EQ != 0 {
            Ordering::Equal
        } else if self.status & ST_GT != 0 {
            Ordering::Greater
        } else {
            Ordering::Less
        };
        let below = |negative: bool| {
            if negative {
                Ordering::Less
            } else {
                Ordering::Greater
            }
        };
        let (xs, ys) = (self.x_is(F_SIGN), self.y_is(F_SIGN));
        let order = match (self.x_is(F_ZERO), self.y_is(F_ZERO)) {
            (true, true) => Ordering::Equal,
            (true, false) => below(!ys),
            (false, true) => below(xs),
            (false, false) if xs != ys => below(xs),
            (false, false) if xs => magnitude.reverse(),
            (false, false) => magnitude,
        };
        engaged
            | u32::from(order == Ordering::Equal) << 30
            | u32::from(order != Ordering::Less) << 29
    }

    /// The reciprocal estimate for `ym`.
    fn recip(&self) -> u32 {
        RECIP[(self.ym >> 54) as usize & 0xff]
    }

    /// The reciprocal-square-root estimate for `xm`, a radicand in `[1, 4)`.
    fn rsqrt(&self) -> u32 {
        RSQRT[((self.xm >> 56) as usize).max(64) - 64]
    }

    /// Execute one instruction. `data` is what an `MCRR` writes, `Rt` in the
    /// low word; the result is what a read returns, `Rt` in the low word.
    /// `peek` is the `2` form of a read.
    pub fn execute(&mut self, op: Op, peek: bool, data: u64) -> u64 {
        let lo = data as u32;
        let hi = (data >> 32) as u32;
        let engaged = self.status & ST_ENGAGED;
        // What "engaged" becomes: set, unless the arm says otherwise.
        let mut next = ST_ENGAGED;
        // A read that ends a sequence clears it; its peek leaves it alone.
        let ending = if peek { engaged } else { 0 };
        let mut out = 0u64;
        let mut last = |value: u64| {
            out = value;
            ending
        };
        match op {
            Op::Init => {
                *self = Engine::default();
                next = 0;
            }
            Op::Add0 => self.add0(),
            Op::Add1 => self.add1(false),
            Op::Sub1 => self.add1(true),
            Op::Sqr0 => self.sqr0(),
            Op::Norm => self.normalise(),
            Op::Nrdd => {
                self.normalise();
                self.round(10);
            }
            Op::Nrdf => {
                self.normalise();
                self.round(39);
            }
            Op::Ntdc => self.integerise(false),
            Op::Nrdc => self.integerise(true),
            Op::Wxmd => {
                self.xm = data;
                next = engaged;
            }
            Op::Wymd => {
                self.ym = data;
                next = engaged;
            }
            Op::Wefd => {
                self.xe = lo as u16 & EXP_MASK;
                self.xf = (lo >> 28) as u8;
                self.ye = hi as u16 & EXP_MASK;
                self.yf = (hi >> 28) as u8;
                self.status = (hi >> 16) as u16 & (ST_ENGAGED | ST_GT | ST_EQ | ST_SHIFT);
                next = self.status & ST_ENGAGED;
            }
            Op::Wxup => (self.xm, self.xe, self.xf) = unpack_double(data),
            Op::Wyup => (self.ym, self.ye, self.yf) = unpack_double(data),
            Op::Wxyu => {
                (self.xm, self.xe, self.xf) = unpack_single(lo);
                (self.ym, self.ye, self.yf) = unpack_single(hi);
            }
            Op::Wxms => self.xm = u64::from(data != 0),
            Op::Wxmo | Op::Wxfm => {
                self.xm = if op == Op::Wxmo {
                    data | self.xm & 1
                } else {
                    data
                };
                self.set_xe(exp(self.xe) + exp(self.ye) - BIAS + 2);
                self.xf ^= self.yf & F_SIGN;
            }
            Op::Wxdd | Op::Wxfd => {
                self.xm = data;
                let q = if op == Op::Wxdd { 5 } else { 1 };
                self.set_xe(exp(self.xe) - exp(self.ye) + BIAS + q);
                self.xf ^= self.yf & F_SIGN;
            }
            Op::Wxdq | Op::Wxfq => {
                self.xm = data;
                let q = if op == Op::Wxdq { 2 } else { 1 };
                self.set_xe(exp(self.xe) + q);
            }
            Op::Wxuc | Op::Wxic => {
                let value = if op == Op::Wxic {
                    i64::from(lo as i32)
                } else {
                    i64::from(lo)
                };
                self.xm = ONE | (((1i64 << 32) + value) as u64) << 10;
                self.xe = CONV_E;
                self.xf = 0;
                (self.ym, self.ye, self.yf) = (CONV_M, CONV_E, 0);
            }
            Op::Wxdc => {
                (self.xm, self.xe, self.xf) = unpack_double(data);
                (self.ym, self.ye, self.yf) = (CONV_M, CONV_E, 0);
            }
            Op::Wxfc => {
                (self.xm, self.xe, self.xf) = unpack_single(lo);
                (self.ym, self.ye, self.yf) = (CONV_M, CONV_E, 0);
            }
            Op::Rxvd => next = last(u64::from(self.xf) << 28),
            Op::Rcmp => next = last(u64::from(self.compare())),
            Op::Rdfa => next = last(u64::from(self.single(Kind::Add))),
            Op::Rdfs => next = last(u64::from(self.single(Kind::Sub))),
            Op::Rdfm => next = last(u64::from(self.single(Kind::Mul))),
            Op::Rdfd => next = last(u64::from(self.single(Kind::Div))),
            Op::Rdfq => next = last(u64::from(self.single(Kind::Sqrt))),
            Op::Rdfg => next = last(u64::from(self.single(Kind::General))),
            Op::Rdic => next = last(u64::from(self.integer(true))),
            Op::Rduc => next = last(u64::from(self.integer(false))),
            Op::Rdda => next = last(self.double(Kind::Add)),
            Op::Rdds => next = last(self.double(Kind::Sub)),
            Op::Rddm => next = last(self.double(Kind::Mul)),
            Op::Rddd => next = last(self.double(Kind::Div)),
            Op::Rddq => next = last(self.double(Kind::Sqrt)),
            Op::Rddg => next = last(self.double(Kind::General)),
            Op::Rymd => next = last(self.ym),
            // Identical to their peeks (table 116).
            Op::Rxmd => {
                last(self.xm);
                next = engaged;
            }
            Op::Refd => {
                last(
                    u64::from(self.xe)
                        | u64::from(self.xf) << 28
                        | (u64::from(self.ye)
                            | u64::from(self.status) << 16
                            | u64::from(self.yf) << 28)
                            << 32,
                );
                next = engaged;
            }
            // The reads in the middle of a sequence.
            Op::Rxms(_) | Op::Ryms(_) | Op::Rxyh | Op::Rymr | Op::Rxmq => {
                last(match op {
                    Op::Rxms(s) => self.xm >> s,
                    Op::Ryms(s) => self.ym >> s,
                    Op::Rxyh => self.xm >> 32 | self.ym >> 32 << 32,
                    Op::Rymr => u64::from(self.recip()) | (self.ym >> 31 & 0xffff_ffff) << 32,
                    _ => u64::from(self.rsqrt()) | self.xm >> 32 << 32,
                });
                if peek {
                    next = engaged;
                }
            }
        }
        self.status = self.status & !ST_ENGAGED | next;
        out
    }
}

/// One core's two instances.
#[derive(Debug)]
struct Shared {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    /// Index 0 is the Secure instance, 1 the Non-secure.
    engines: Mutex<[Engine; 2]>,
}

impl Shared {
    /// Execute an instruction on coprocessor `cp` (4 or 5) from the given
    /// security state. `None` is UNDEFINED.
    fn execute(&self, cp: u8, e: Encoding, plain: bool, data: u64, secure: bool) -> Option<u64> {
        let bank = match (cp, secure) {
            // Coprocessor 5 is the Non-secure instance, for Secure code only.
            (5, true) => 1,
            (5, false) => return None,
            (_, secure) => usize::from(!secure),
        };
        let op = Op::decode(e)?;
        if !plain && !matches!(e.form, Form::Mrc | Form::Mrrc) {
            return None;
        }
        Some(self.engines.lock()[bank].execute(op, !plain, data))
    }
}

#[cfg(feature = "cpu-arm-v7m")]
mod port {
    //! The core's side: `cpu::arm::v7m::coproc`.

    use super::{Encoding, Form, Shared};
    use crate::cpu::arm::v7m::coproc::{Coprocessor, CpAccess, CpKind, CpResult};

    impl Coprocessor for Shared {
        fn execute(&self, access: &CpAccess) -> CpResult {
            let insn = &access.insn;
            let encoding = Encoding {
                form: match insn.kind {
                    CpKind::Mcr => Form::Mcr,
                    CpKind::Mrc => Form::Mrc,
                    CpKind::Mcrr => Form::Mcrr,
                    CpKind::Mrrc => Form::Mrrc,
                    CpKind::Cdp => Form::Cdp,
                },
                opc1: insn.opc1,
                opc2: insn.opc2,
                crn: insn.crn,
                crm: insn.crm,
                crd: insn.crd,
            };
            let done = Shared::execute(
                self,
                insn.cp,
                encoding,
                !insn.two,
                access.data,
                access.secure,
            );
            match done {
                Some(value) => CpResult::Done(value),
                None => CpResult::Undefined,
            }
        }
    }
}

/// The `rp.dcp` device: one core's double-precision coprocessor, both
/// instances.
#[derive(Debug)]
pub struct Dcp {
    shared: Arc<Shared>,
}

impl Dcp {
    /// Build one from machine-description properties: it takes none.
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<Dcp> {
        props.reader().finish()?;
        Ok(Dcp {
            shared: Arc::new(Shared {
            strobes: Strobes::new(),
                engines: Mutex::with_rank(LockRank::DEVICE, [Engine::default(); 2]),
            }),
        })
    }

    /// Execute one instruction on coprocessor `cp` (4 or 5) as a core in
    /// Secure (`secure`) or Non-secure state would. `data` is `Rt`, with
    /// `Rt2` in the high word; `plain` is false for the `2` forms. `None` is
    /// UNDEFINED.
    pub fn execute(
        &self,
        cp: u8,
        e: Encoding,
        plain: bool,
        data: u64,
        secure: bool,
    ) -> Option<u64> {
        self.shared.execute(cp, e, plain, data, secure)
    }

    /// The Secure (`false`) or Non-secure (`true`) instance's registers.
    #[must_use]
    pub fn engine(&self, non_secure: bool) -> Engine {
        self.shared.engines.lock()[usize::from(non_secure)]
    }
}

impl Strobed for Shared {
    /// The block's stage of the power-on state machine restarted: what a
    /// warm reset does to it.
    fn strobe(&self, _which: u32) {
        *self.engines.lock() = [Engine::default(); 2];
    }
}

impl Device for Dcp {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.shared.engines.lock() = [Engine::default(); 2];
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        (port == RESTART_PIN).then(|| self.shared.strobes.sink(&self.shared, 0, sources))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let engines = *self.shared.engines.lock();
        for e in engines {
            w.write_u64(e.xm)?;
            w.write_u64(e.ym)?;
            w.write_u32(u32::from(e.xe))?;
            w.write_u32(u32::from(e.ye))?;
            w.write_u32(u32::from(e.xf) | u32::from(e.yf) << 4)?;
            w.write_u32(u32::from(e.status))?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut engines = [Engine::default(); 2];
        for e in &mut engines {
            e.xm = r.read_u64()?;
            e.ym = r.read_u64()?;
            let (xe, ye, flags, status) =
                (r.read_u32()?, r.read_u32()?, r.read_u32()?, r.read_u32()?);
            if xe > u32::from(EXP_MASK) || ye > u32::from(EXP_MASK) || flags > 0xff || status > 0x1ff
            {
                return Err(Error::State(format!(
                    "snapshot has a DCP with exponents {xe:#x}/{ye:#x}, flags {flags:#x} and \
                     status {status:#x}: wider than the registers"
                )));
            }
            e.xe = xe as u16;
            e.ye = ye as u16;
            e.xf = flags as u8 & 0xf;
            e.yf = (flags >> 4) as u8;
            e.status = status as u16;
        }
        *self.shared.engines.lock() = engines;
        Ok(())
    }

    #[cfg(feature = "cpu-arm-v7m")]
    fn export(&self, which: crate::core::device::ExportId) -> Option<crate::core::device::Export> {
        use crate::cpu::arm::v7m::coproc::{COPROCESSOR, Coprocessor, CoprocessorPort};
        (which == COPROCESSOR).then(|| {
            let port = Arc::clone(&self.shared) as Arc<dyn Coprocessor>;
            crate::core::device::Export::Opaque(Arc::new(CoprocessorPort(port)))
        })
    }
}

impl Instance for Dcp {}

/// The `rp.dcp` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 double-precision coprocessor (CP4/CP5) of one Cortex-M33: the integer datapath behind pico-sdk's double arithmetic",
    properties: &[],
    construct: |props| Ok(Box::new(Dcp::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dcp::new(props)?)))
}

/// What the validator should know about `rp.dcp`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)]
}

#[cfg(test)]
mod tests;
