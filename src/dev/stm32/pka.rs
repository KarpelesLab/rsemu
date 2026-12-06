//! The STM32U5 public key accelerator (PKA).
//!
//! One class, `st.pka`: the RSA/DH and prime-field ECC engine of an
//! STM32U545/585/5Ax/5Gx (RM0456 Rev 7 §53) at `0x420C2000`. Firmware loads
//! operands into the PKA RAM, writes an operation code into `CR.MODE` with
//! `START`, waits for `PROCENDF` and reads the result back out of the same
//! RAM. Every operation of Tables 493 and 494 is computed here, on the
//! operand layout of §53.4.
//!
//! # The registers and the RAM
//!
//! | Offset | | |
//! | --- | --- | --- |
//! | `0x000` | `CR` | `EN`, `START` (reads 0), `MODE[5:0]`, `PROCENDIE`, `RAMERRIE`, `ADDRERRIE`, `OPERRIE` |
//! | `0x004` | `SR` | `INITOK`, `BUSY`, `PROCENDF`, `RAMERRF`, `ADDRERRF`, `OPERRF` |
//! | `0x008` | `CLRFR` | write one to clear a flag; reads zero |
//! | `0x400`–`0x18D7` | RAM | 5336 bytes: 667 64-bit words, reached as 1334 32-bit ones |
//!
//! "Accessible through 32-bit word single accesses only (otherwise an AHB bus
//! error is generated, and write accesses are ignored)" (§53.2): anything
//! narrower is a bus error. An access anywhere else in the 8 KiB window is
//! `ADDRERRF` (§53.3.7): it reads zero and the write is dropped.
//!
//! The PKA core works in **64-bit words**, least significant first: a word
//! at RAM offset `o` is the 32-bit word at `o` (bits 31:0) and the one at
//! `o + 4` (bits 63:32). An operand of `L` bits takes `ceil(L / 64)` words
//! and is followed by one zero word (§53.4.1: ROS and EOS "include the
//! additional zero word"). Results are written the same way, zero word
//! included. Lengths are one word each, in bits; a length of zero is read as
//! one bit, and one beyond the maximum (4160 bits for the integer
//! operations, 640 for ECC) as the maximum, so no operand reaches past the
//! RAM.
//!
//! # Operations (`MODE`, Tables 493/494)
//!
//! | Code | Operation | |
//! | --- | --- | --- |
//! | `0x01` | Montgomery parameter `R² mod n` | §53.4.2 |
//! | `0x0E`/`0x0F` | modular addition / subtraction | §53.4.3–4 |
//! | `0x10` | Montgomery multiplication `A·B·R⁻¹ mod n` | §53.4.5 |
//! | `0x00`/`0x02`/`0x03` | modular exponentiation: normal, fast, protected | §53.4.6 |
//! | `0x08` | modular inversion | §53.4.7 |
//! | `0x0D` | modular reduction | §53.4.8 |
//! | `0x09`–`0x0C` | arithmetic addition, subtraction, multiplication, comparison | §53.4.9–12 |
//! | `0x07` | RSA CRT exponentiation | §53.4.13 |
//! | `0x28` | point on curve check | §53.4.14 |
//! | `0x20` | ECC scalar multiplication `kP` (protected) | §53.4.15 |
//! | `0x24` | ECDSA sign (protected), with the extended `kG` output | §53.4.16 |
//! | `0x26` | ECDSA verification | §53.4.17 |
//! | `0x23` | ECC complete addition | §53.4.18 |
//! | `0x27` | ECC double base ladder `kP + mQ` | §53.4.19 |
//! | `0x2F` | ECC projective to affine | §53.4.20 |
//!
//! The curves are any short Weierstrass `y² = x³ + ax + b` over a prime
//! field, `a` given as a sign word and a magnitude (§53.5.1). The status
//! words are the manual's: `0xD60D` no error / on the curve / valid,
//! `0xCBC9` failed, `0xA3B7` not on the curve / invalid / at infinity /
//! `r = 0`, `0xF946` a coordinate not below `p` / `s = 0`; comparison
//! answers `0xED2C`, `0x7AF8` or `0x916A`.
//!
//! A protected operation (`0x03`, `0x20`, `0x24`) clears the PKA RAM at its
//! end except for its outputs, as §53.3.4 says the part does with the
//! secrets and intermediates.
//!
//! # Choices the manual leaves open
//!
//! * **`R`.** RM0456 never says what `R` is. Here it is `2^(64·w)`, `w`
//!   the modulus's significant 64-bit words, the same in `0x01` and `0x10`,
//!   so `R² mod n` from one converts in and out of the domain of the other
//!   exactly as §53.4.5's recipes do. The operations that take `R² mod n` as
//!   an input (fast exponentiation, point check, projective to affine) do
//!   not need it and do not read it: a wrong one gives the right answer here.
//! * **Coordinates.** §53.4.18 and §53.4.19 call their input points
//!   Jacobian (`x = X/Z²`, `y = Y/Z³`) and §53.4.20 calls its input
//!   homogeneous projective (`x = X/Z`, `y = Y/Z`); each is read as its own
//!   section says. Complete addition writes its result with `Z = 1` (the
//!   point at infinity as `(0, 1, 0)`), which reads as the same point under
//!   either convention, so it feeds projective-to-affine as §53.4.20's
//!   input offsets intend.
//! * **Inputs out of range.** The manual says the PKA "assumes their
//!   correctness". Here an even or too-small modulus gives zero results (and
//!   `0xCBC9` where the operation has an error word), a modular inverse that
//!   does not exist reads zero, and operands are reduced where a reduction is
//!   harmless. Nothing a guest writes can panic the model.
//!
//! # Time
//!
//! An operation completes inside the write that starts it: `PROCENDF` is set
//! and the result is in the RAM before the store retires, so `BUSY` is never
//! seen set and `RAMERRF` — an access while the core uses the RAM — cannot
//! happen. Likewise the RAM erase after a reset (667 cycles, §53.3.3) and
//! `INITOK` after `EN` are immediate. The same call as `st.saes` makes, for
//! the same reason: a driver polls a flag, and the flag is already up.
//!
//! # Not modelled, stated plainly
//!
//! * The RNG link: `INITOK` stays low on the part while the RNG cannot feed
//!   the side-channel countermeasures (§53.7.2). Here it rises with `EN`.
//! * The internal tamper output `pka_itamp_out` to TAMP (§53.3.2), raised
//!   on a fault or an input point off its curve in the protected ECC
//!   operations: the operation reports `0xCBC9` and no tamper is signalled.
//! * The processing times of §53.5.2.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §53 (PKA) whole; CMSIS `stm32u585xx.h` (Apache-2.0)
//! for the register bits and the `PKA_*_IN_*`/`PKA_*_OUT_*` RAM offsets;
//! SEC 1 and FIPS 186-4 for the curve arithmetic and ECDSA; RFC 6979
//! §A.2.5's P-256 vectors in the tests. The multi-precision arithmetic is
//! `purecrypto`'s `bignum`. No emulator, HAL, LL or driver source was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use purecrypto::bignum::{BoxedMontModulus, BoxedUint, inv_mod_boxed};

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.pka";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes the block decodes: the 8 KiB the memory map gives it.
pub const REGISTER_BYTES: u64 = 0x2000;

/// Where the PKA RAM starts in the block.
pub const RAM_BASE: u64 = 0x400;

/// The PKA RAM in 32-bit words: 5336 bytes (§53.7.4).
pub const RAM_WORDS: usize = 1334;

/// One past the last RAM byte.
const RAM_END: u64 = RAM_BASE + 4 * RAM_WORDS as u64;

/// The pin names a machine description wires.
pub mod pin {
    /// `PKA_IRQn`.
    pub const IRQ: &str = "irq";
}

// -- registers -------------------------------------------------------------------

const CR: u64 = 0x000;
const SR: u64 = 0x004;
const CLRFR: u64 = 0x008;

/// `CR.EN`.
pub const CR_EN: u32 = 1 << 0;
/// `CR.START`.
pub const CR_START: u32 = 1 << 1;
/// `CR.MODE[5:0]`'s shift.
pub const CR_MODE_SHIFT: u32 = 8;
const CR_MODE: u32 = 0x3f << CR_MODE_SHIFT;
/// `CR.PROCENDIE`.
pub const CR_PROCENDIE: u32 = 1 << 17;
const CR_IE: u32 = CR_PROCENDIE | (1 << 19) | (1 << 20) | (1 << 21);

/// `SR.INITOK`.
pub const SR_INITOK: u32 = 1 << 0;
/// `SR.PROCENDF`.
pub const SR_PROCENDF: u32 = 1 << 17;
/// `SR.RAMERRF`.
pub const SR_RAMERRF: u32 = 1 << 19;
/// `SR.ADDRERRF`.
pub const SR_ADDRERRF: u32 = 1 << 20;
/// `SR.OPERRF`.
pub const SR_OPERRF: u32 = 1 << 21;
/// The four flags `CLRFR` clears; each has its enable at the same position.
const SR_FLAGS: u32 = SR_PROCENDF | SR_RAMERRF | SR_ADDRERRF | SR_OPERRF;

/// The operation codes of Tables 493 and 494.
pub mod mode {
    /// Montgomery parameter computation, then modular exponentiation.
    pub const MODEXP: u32 = 0x00;
    /// Montgomery parameter computation `R² mod n`.
    pub const MONTGOMERY_PARAM: u32 = 0x01;
    /// Modular exponentiation with `R² mod n` supplied (fast mode).
    pub const MODEXP_FAST: u32 = 0x02;
    /// Modular exponentiation, protected.
    pub const MODEXP_PROTECTED: u32 = 0x03;
    /// RSA CRT exponentiation.
    pub const RSA_CRT: u32 = 0x07;
    /// Modular inversion.
    pub const MOD_INV: u32 = 0x08;
    /// Arithmetic addition.
    pub const ADD: u32 = 0x09;
    /// Arithmetic subtraction.
    pub const SUB: u32 = 0x0a;
    /// Arithmetic multiplication.
    pub const MUL: u32 = 0x0b;
    /// Arithmetic comparison.
    pub const CMP: u32 = 0x0c;
    /// Modular reduction.
    pub const MOD_REDUCE: u32 = 0x0d;
    /// Modular addition.
    pub const MOD_ADD: u32 = 0x0e;
    /// Modular subtraction.
    pub const MOD_SUB: u32 = 0x0f;
    /// Montgomery multiplication.
    pub const MONT_MUL: u32 = 0x10;
    /// ECC scalar multiplication, protected.
    pub const ECC_MUL: u32 = 0x20;
    /// ECC complete addition.
    pub const ECC_ADD: u32 = 0x23;
    /// ECDSA sign, protected.
    pub const ECDSA_SIGN: u32 = 0x24;
    /// ECDSA verification.
    pub const ECDSA_VERIFY: u32 = 0x26;
    /// ECC double base ladder.
    pub const ECC_LADDER: u32 = 0x27;
    /// Point on curve check.
    pub const POINT_CHECK: u32 = 0x28;
    /// ECC projective to affine.
    pub const PROJ_TO_AFFINE: u32 = 0x2f;

    /// Whether `m` is an operation the part has.
    #[must_use]
    pub fn legal(m: u32) -> bool {
        matches!(
            m,
            MODEXP
                | MONTGOMERY_PARAM
                | MODEXP_FAST
                | MODEXP_PROTECTED
                | RSA_CRT
                | MOD_INV
                | ADD
                | SUB
                | MUL
                | CMP
                | MOD_REDUCE
                | MOD_ADD
                | MOD_SUB
                | MONT_MUL
                | ECC_MUL
                | ECC_ADD
                | ECDSA_SIGN
                | ECDSA_VERIFY
                | ECC_LADDER
                | POINT_CHECK
                | PROJ_TO_AFFINE
        )
    }
}

/// The status words the operations write (§53.4).
pub mod status {
    /// No error; on the curve; a valid signature; not at infinity.
    pub const OK: u64 = 0xd60d;
    /// The computation failed.
    pub const FAILED: u64 = 0xcbc9;
    /// Not on the curve; an invalid signature; at infinity; `r = 0`.
    pub const INVALID: u64 = 0xa3b7;
    /// A coordinate not below `p`; `s = 0`.
    pub const RANGE: u64 = 0xf946;
    /// Comparison: `A = B`.
    pub const EQUAL: u64 = 0xed2c;
    /// Comparison: `A > B`.
    pub const GREATER: u64 = 0x7af8;
    /// Comparison: `A < B`.
    pub const LESS: u64 = 0x916a;
}

/// The largest operand of the integer operations, in bits (§53.4.1).
const RSA_MAX_BITS: u64 = 4160;
/// The largest ECC operand, in bits.
const ECC_MAX_BITS: u64 = 640;

// ---------------------------------------------------------------------------
// The RAM, as the core reads it
// ---------------------------------------------------------------------------

type Big = BoxedUint;

/// The 32-bit RAM index of byte offset `off` of the block.
fn index(off: u64) -> usize {
    (off.saturating_sub(RAM_BASE) / 4) as usize
}

/// The 64-bit word at `off`.
fn word(ram: &[u32], off: u64) -> u64 {
    let i = index(off);
    let lo = ram.get(i).copied().unwrap_or(0);
    let hi = ram.get(i + 1).copied().unwrap_or(0);
    u64::from(lo) | (u64::from(hi) << 32)
}

/// Write the 64-bit word `v` at `off`.
fn put_word(ram: &mut [u32], off: u64, v: u64) {
    let i = index(off);
    if let Some(w) = ram.get_mut(i) {
        *w = v as u32;
    }
    if let Some(w) = ram.get_mut(i + 1) {
        *w = (v >> 32) as u32;
    }
}

/// The `w`-word operand at `off`.
fn load(ram: &[u32], off: u64, w: usize) -> Big {
    let limbs = (0..w).map(|k| word(ram, off + 8 * k as u64)).collect();
    Big::from_limbs(limbs)
}

/// `v` as a `w`-word result at `off`, then the zero word.
fn store(ram: &mut [u32], off: u64, v: &Big, w: usize) {
    let limbs = v.as_limbs();
    for k in 0..w {
        put_word(ram, off + 8 * k as u64, limbs.get(k).copied().unwrap_or(0));
    }
    put_word(ram, off + 8 * w as u64, 0);
}

/// The 64-bit words an `bits`-bit operand takes, the length clamped to
/// `1..=max`.
fn words(bits: u64, max: u64) -> usize {
    bits.clamp(1, max).div_ceil(64) as usize
}

/// Clear the RAM but for `keep`, `(offset, 64-bit words)` spans: the end of a
/// protected operation.
fn clear_except(ram: &mut [u32], keep: &[(u64, usize)]) {
    let saved: Vec<(usize, Vec<u32>)> = keep
        .iter()
        .map(|&(off, w)| {
            let i = index(off).min(ram.len());
            let end = (i + 2 * w).min(ram.len());
            (i, ram[i..end].to_vec())
        })
        .collect();
    ram.fill(0);
    for (i, words) in saved {
        ram[i..i + words.len()].copy_from_slice(&words);
    }
}

// ---------------------------------------------------------------------------
// Multi-precision helpers
// ---------------------------------------------------------------------------

fn zero() -> Big {
    Big::from_u64(0)
}

fn one() -> Big {
    Big::from_u64(1)
}

/// The significant 64-bit words of `v` (at least one).
fn sig_limbs(v: &Big) -> usize {
    v.as_limbs()
        .iter()
        .rposition(|&l| l != 0)
        .map_or(1, |i| i + 1)
}

/// `v` cut to `n` limbs (its value, when it fits).
fn trim(v: &Big, n: usize) -> Big {
    let l = v.as_limbs();
    Big::from_limbs(l[..n.min(l.len())].to_vec())
}

/// `2^bits`.
fn pow2(bits: usize) -> Big {
    let mut limbs = vec![0u64; bits / 64 + 1];
    limbs[bits / 64] = 1 << (bits % 64);
    Big::from_limbs(limbs)
}

/// `a mod n`, zero for a zero `n`.
fn modulo(a: &Big, n: &Big) -> Big {
    if n.is_zero() {
        zero()
    } else if a.lt(n) {
        trim(a, sig_limbs(n))
    } else {
        a.reduce(n)
    }
}

/// Whether bit `i` of `v` is set.
fn bit(v: &Big, i: usize) -> bool {
    v.as_limbs()
        .get(i / 64)
        .is_some_and(|l| (l >> (i % 64)) & 1 != 0)
}

/// The Montgomery context of an odd modulus above one.
fn montgomery(n: &Big) -> Option<BoxedMontModulus> {
    (n.is_odd() && one().lt(n)).then(|| BoxedMontModulus::new(n))
}

/// `R² mod n`, `R = 2^(64·w)`, `w` the modulus's significant words.
fn r_squared(n: &Big) -> Big {
    modulo(&pow2(128 * sig_limbs(n)), n)
}

/// `base^exp mod n` over the `bits` low bits of `exp`; zero for a modulus the
/// core cannot work with.
fn modexp(base: &Big, exp: &Big, n: &Big, bits: usize) -> Big {
    if *n == one() {
        return zero();
    }
    match montgomery(n) {
        Some(m) => m.pow_bits(&modulo(base, n), exp, bits),
        None => zero(),
    }
}

// ---------------------------------------------------------------------------
// The prime field and the curve
// ---------------------------------------------------------------------------

/// Arithmetic modulo an odd prime `p`.
struct Field {
    p: Big,
    m: BoxedMontModulus,
    limbs: usize,
}

impl Field {
    fn new(p: &Big) -> Option<Field> {
        if !p.is_odd() || p.lt(&Big::from_u64(3)) {
            return None;
        }
        let limbs = sig_limbs(p);
        let p = trim(p, limbs);
        let m = BoxedMontModulus::new(&p);
        Some(Field { p, m, limbs })
    }

    /// `x mod p`.
    fn el(&self, x: &Big) -> Big {
        modulo(x, &self.p)
    }

    fn add(&self, a: &Big, b: &Big) -> Big {
        let s = a.add(b);
        let s = if s.lt(&self.p) { s } else { s.sub(&self.p) };
        trim(&s, self.limbs)
    }

    fn sub(&self, a: &Big, b: &Big) -> Big {
        let d = if a.lt(b) {
            a.add(&self.p).sub(b)
        } else {
            a.sub(b)
        };
        trim(&d, self.limbs)
    }

    fn mul(&self, a: &Big, b: &Big) -> Big {
        self.m.mul_mod(a, b)
    }

    fn inv(&self, a: &Big) -> Option<Big> {
        inv_mod_boxed(a, &self.p).map(|v| trim(&v, self.limbs))
    }
}

/// A point in Jacobian coordinates; `Z = 0` is the point at infinity.
#[derive(Clone)]
struct Jac {
    x: Big,
    y: Big,
    z: Big,
}

impl Jac {
    fn infinity() -> Jac {
        Jac {
            x: one(),
            y: one(),
            z: zero(),
        }
    }

    fn affine(x: &Big, y: &Big) -> Jac {
        Jac {
            x: x.clone(),
            y: y.clone(),
            z: one(),
        }
    }

    fn is_infinity(&self) -> bool {
        self.z.is_zero()
    }
}

/// `y² = x³ + ax + b` over a field.
struct Curve {
    f: Field,
    a: Big,
    b: Big,
}

impl Curve {
    /// The curve from its modulus, `a`'s sign word and magnitude, and `b`.
    fn new(p: &Big, a_negative: bool, a_abs: &Big, b: &Big) -> Option<Curve> {
        let f = Field::new(p)?;
        let mag = f.el(a_abs);
        let a = if a_negative {
            f.sub(&zero(), &mag)
        } else {
            mag
        };
        let b = f.el(b);
        Some(Curve { f, a, b })
    }

    fn on_curve(&self, x: &Big, y: &Big) -> bool {
        let f = &self.f;
        let lhs = f.mul(y, y);
        let x2 = f.mul(x, x);
        let rhs = f.add(&f.add(&f.mul(&x2, x), &f.mul(&self.a, x)), &self.b);
        lhs == rhs
    }

    fn double(&self, p: &Jac) -> Jac {
        let f = &self.f;
        if p.is_infinity() || p.y.is_zero() {
            return Jac::infinity();
        }
        let xx = f.mul(&p.x, &p.x);
        let yy = f.mul(&p.y, &p.y);
        let yyyy = f.mul(&yy, &yy);
        let zz = f.mul(&p.z, &p.z);
        let xyy = f.mul(&p.x, &yy);
        let s2 = f.add(&xyy, &xyy);
        let s = f.add(&s2, &s2);
        let m = f.add(
            &f.add(&f.add(&xx, &xx), &xx),
            &f.mul(&self.a, &f.mul(&zz, &zz)),
        );
        let x3 = f.sub(&f.mul(&m, &m), &f.add(&s, &s));
        let y4 = f.add(&yyyy, &yyyy);
        let y8 = f.add(&f.add(&y4, &y4), &f.add(&y4, &y4));
        let y3 = f.sub(&f.mul(&m, &f.sub(&s, &x3)), &y8);
        let yz = f.mul(&p.y, &p.z);
        Jac {
            x: x3,
            y: y3,
            z: f.add(&yz, &yz),
        }
    }

    fn add(&self, p: &Jac, q: &Jac) -> Jac {
        let f = &self.f;
        if p.is_infinity() {
            return q.clone();
        }
        if q.is_infinity() {
            return p.clone();
        }
        let z1z1 = f.mul(&p.z, &p.z);
        let z2z2 = f.mul(&q.z, &q.z);
        let u1 = f.mul(&p.x, &z2z2);
        let u2 = f.mul(&q.x, &z1z1);
        let s1 = f.mul(&p.y, &f.mul(&q.z, &z2z2));
        let s2 = f.mul(&q.y, &f.mul(&p.z, &z1z1));
        if u1 == u2 {
            return if s1 == s2 {
                self.double(p)
            } else {
                Jac::infinity()
            };
        }
        let h = f.sub(&u2, &u1);
        let r = f.sub(&s2, &s1);
        let hh = f.mul(&h, &h);
        let hhh = f.mul(&hh, &h);
        let v = f.mul(&u1, &hh);
        let x3 = f.sub(&f.sub(&f.mul(&r, &r), &hhh), &f.add(&v, &v));
        let y3 = f.sub(&f.mul(&r, &f.sub(&v, &x3)), &f.mul(&s1, &hhh));
        let z3 = f.mul(&h, &f.mul(&p.z, &q.z));
        Jac {
            x: x3,
            y: y3,
            z: z3,
        }
    }

    /// `k·P`, double-and-add from the top bit.
    fn mul(&self, k: &Big, p: &Jac) -> Jac {
        let mut r = Jac::infinity();
        for i in (0..k.bit_len()).rev() {
            r = self.double(&r);
            if bit(k, i) {
                r = self.add(&r, p);
            }
        }
        r
    }

    /// `(x, y)`, or `None` at infinity.
    fn to_affine(&self, p: &Jac) -> Option<(Big, Big)> {
        if p.is_infinity() {
            return None;
        }
        let f = &self.f;
        let zi = f.inv(&p.z)?;
        let zi2 = f.mul(&zi, &zi);
        Some((f.mul(&p.x, &zi2), f.mul(&p.y, &f.mul(&zi2, &zi))))
    }

    /// A Jacobian input point, its coordinates reduced.
    fn jacobian(&self, x: &Big, y: &Big, z: &Big) -> Jac {
        Jac {
            x: self.f.el(x),
            y: self.f.el(y),
            z: self.f.el(z),
        }
    }
}

// ---------------------------------------------------------------------------
// The operations, as functions of the RAM
// ---------------------------------------------------------------------------

/// Run operation `m` over `ram`. `m` is legal.
fn run(m: u32, ram: &mut [u32]) {
    match m {
        mode::MONTGOMERY_PARAM => {
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let n = load(ram, 0x1088, w);
            let r2 = if montgomery(&n).is_some() {
                r_squared(&n)
            } else {
                zero()
            };
            store(ram, 0x620, &r2, w);
        }
        mode::MODEXP | mode::MODEXP_FAST => {
            let we = words(word(ram, 0x400), RSA_MAX_BITS);
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let a = load(ram, 0xc68, w);
            let e = load(ram, 0xe78, we);
            let n = load(ram, 0x1088, w);
            store(ram, 0x838, &modexp(&a, &e, &n, 64 * we), w);
            if m == mode::MODEXP {
                // PKA_MODULAR_EXP_OUT_MONTGOMERY_PARAM: the parameter it
                // computed on the way.
                let r2 = if montgomery(&n).is_some() {
                    r_squared(&n)
                } else {
                    zero()
                };
                store(ram, 0x620, &r2, w);
            }
        }
        mode::MODEXP_PROTECTED => {
            let we = words(word(ram, 0x400), RSA_MAX_BITS);
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let a = load(ram, 0x16c8, w);
            let e = load(ram, 0x14b8, we);
            let n = load(ram, 0x838, w);
            let (result, err) = if montgomery(&n).is_some() {
                (modexp(&a, &e, &n, 64 * we), status::OK)
            } else {
                (zero(), status::FAILED)
            };
            store(ram, 0x838, &result, w);
            put_word(ram, 0x1298, err);
            clear_except(ram, &[(0x838, w + 1), (0x1298, 1)]);
        }
        mode::RSA_CRT => {
            let bits = word(ram, 0x408).clamp(2, RSA_MAX_BITS);
            let w = words(bits, RSA_MAX_BITS);
            let h = words(bits.div_ceil(2), RSA_MAX_BITS);
            let dp = load(ram, 0x730, h);
            let dq = load(ram, 0xe78, h);
            let qinv = load(ram, 0x948, h);
            let p = load(ram, 0xb60, h);
            let q = load(ram, 0x1088, h);
            let a = load(ram, 0x12a0, w);
            let result = match (montgomery(&p), montgomery(&q)) {
                (Some(_), Some(_)) => {
                    let m1 = modexp(&a, &dp, &p, 64 * h);
                    let m2 = modexp(&a, &dq, &q, 64 * h);
                    // h = qInv·(m1 − m2) mod p, the difference taken mod p.
                    let m2p = modulo(&m2, &p);
                    let diff = if m1.lt(&m2p) {
                        m1.add(&p).sub(&m2p)
                    } else {
                        m1.sub(&m2p)
                    };
                    let hh = modulo(&modulo(&qinv, &p).mul(&diff), &p);
                    m2.add(&hh.mul(&q))
                }
                _ => zero(),
            };
            store(ram, 0x838, &result, w);
        }
        mode::MOD_INV => {
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let a = load(ram, 0xa50, w);
            let n = load(ram, 0xc68, w);
            let r = inv_mod_boxed(&a, &n).unwrap_or_else(zero);
            store(ram, 0xe78, &r, w);
        }
        mode::MOD_REDUCE => {
            let wa = words(word(ram, 0x400), RSA_MAX_BITS);
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let a = load(ram, 0xa50, wa);
            let n = load(ram, 0xc68, w);
            store(ram, 0xe78, &modulo(&a, &n), w);
        }
        mode::ADD => {
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let s = load(ram, 0xa50, w).add(&load(ram, 0xc68, w));
            store(ram, 0xe78, &s, w + 1);
        }
        mode::SUB => {
            let bits = word(ram, 0x408).clamp(1, RSA_MAX_BITS);
            let w = words(bits, RSA_MAX_BITS);
            let a = load(ram, 0xa50, w);
            let b = load(ram, 0xc68, w);
            let negative = a.lt(&b);
            // Below zero the result wraps at the 32-bit word above the
            // operand, and the word after it reads all ones (§53.4.10).
            let w32 = bits.div_ceil(32) as usize;
            let d = if negative {
                a.add(&pow2(32 * w32)).sub(&b)
            } else {
                a.sub(&b)
            };
            let limbs = d.as_limbs();
            let base = index(0xe78);
            for k in 0..2 * (w + 1) {
                let v = if k < w32 {
                    (limbs.get(k / 2).copied().unwrap_or(0) >> (32 * (k % 2))) as u32
                } else if k == w32 && negative {
                    u32::MAX
                } else {
                    0
                };
                if let Some(slot) = ram.get_mut(base + k) {
                    *slot = v;
                }
            }
        }
        mode::MUL => {
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let p = load(ram, 0xa50, w).mul(&load(ram, 0xc68, w));
            store(ram, 0xe78, &p, 2 * w);
        }
        mode::CMP => {
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let a = load(ram, 0xa50, w);
            let b = load(ram, 0xc68, w);
            let r = if a == b {
                status::EQUAL
            } else if b.lt(&a) {
                status::GREATER
            } else {
                status::LESS
            };
            put_word(ram, 0xe78, r);
        }
        mode::MOD_ADD | mode::MOD_SUB => {
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let n = load(ram, 0x1088, w);
            let a = modulo(&load(ram, 0xa50, w), &n);
            let b = modulo(&load(ram, 0xc68, w), &n);
            let r = if n.is_zero() {
                zero()
            } else if m == mode::MOD_ADD {
                modulo(&a.add(&b), &n)
            } else if a.lt(&b) {
                a.add(&n).sub(&b)
            } else {
                a.sub(&b)
            };
            store(ram, 0xe78, &r, w);
        }
        mode::MONT_MUL => {
            let w = words(word(ram, 0x408), RSA_MAX_BITS);
            let n = load(ram, 0x1088, w);
            let r = match montgomery(&n) {
                Some(mm) => {
                    let a = modulo(&load(ram, 0xa50, w), &n);
                    let b = modulo(&load(ram, 0xc68, w), &n);
                    mm.mont_mul(&a, &b)
                }
                None => zero(),
            };
            store(ram, 0xe78, &r, w);
        }
        mode::POINT_CHECK => point_check(ram),
        mode::ECC_MUL => ecc_mul(ram),
        mode::ECDSA_SIGN => ecdsa_sign(ram),
        mode::ECDSA_VERIFY => ecdsa_verify(ram),
        mode::ECC_ADD => ecc_add(ram),
        mode::ECC_LADDER => ecc_ladder(ram),
        mode::PROJ_TO_AFFINE => proj_to_affine(ram),
        _ => {}
    }
}

/// The curve whose modulus length is at `len`, `a`'s sign and magnitude at
/// `sign`/`a`, `b` at `b` (or none) and `p` at `p`; and its operand words.
fn curve(
    ram: &[u32],
    len: u64,
    sign: u64,
    a: u64,
    b: Option<u64>,
    p: u64,
) -> (Option<Curve>, usize) {
    let bits = word(ram, len);
    let w = words(bits, ECC_MAX_BITS);
    let p = load(ram, p, w);
    let b = b.map_or_else(zero, |off| load(ram, off, w));
    let c = if bits > ECC_MAX_BITS {
        None
    } else {
        Curve::new(&p, word(ram, sign) != 0, &load(ram, a, w), &b)
    };
    (c, w)
}

/// Whether `(x, y)` are both below `p` and on the curve.
fn valid_point(c: &Curve, x: &Big, y: &Big) -> bool {
    x.lt(&c.f.p) && y.lt(&c.f.p) && c.on_curve(x, y)
}

fn point_check(ram: &mut [u32]) {
    let (c, w) = curve(ram, 0x408, 0x410, 0x418, Some(0x520), 0x470);
    let x = load(ram, 0x578, w);
    let y = load(ram, 0x5d0, w);
    let r = match c {
        None => status::FAILED,
        Some(c) if !(x.lt(&c.f.p) && y.lt(&c.f.p)) => status::RANGE,
        Some(c) if c.on_curve(&x, &y) => status::OK,
        Some(_) => status::INVALID,
    };
    put_word(ram, 0x680, r);
}

fn ecc_mul(ram: &mut [u32]) {
    let (c, w) = curve(ram, 0x408, 0x410, 0x418, Some(0x520), 0x1088);
    let wn = words(word(ram, 0x400), ECC_MAX_BITS);
    let k = load(ram, 0x12a0, wn);
    let x = load(ram, 0x578, w);
    let y = load(ram, 0x470, w);
    let (out, err) = match c {
        Some(c) if valid_point(&c, &x, &y) => {
            let q = c.mul(&k, &Jac::affine(&x, &y));
            // The point at infinity reads (0, 0), or (0, 1) on a curve
            // with b = 0 (§53.4.15).
            let inf = (zero(), if c.b.is_zero() { one() } else { zero() });
            (c.to_affine(&q).unwrap_or(inf), status::OK)
        }
        _ => ((zero(), zero()), status::FAILED),
    };
    store(ram, 0x578, &out.0, w);
    store(ram, 0x5d0, &out.1, w);
    put_word(ram, 0x680, err);
    clear_except(ram, &[(0x578, w + 1), (0x5d0, w + 1), (0x680, 1)]);
}

fn ecdsa_sign(ram: &mut [u32]) {
    let (c, w) = curve(ram, 0x408, 0x410, 0x418, Some(0x520), 0x1088);
    let wn = words(word(ram, 0x400), ECC_MAX_BITS);
    let k = load(ram, 0x12a0, wn);
    let gx = load(ram, 0x578, w);
    let gy = load(ram, 0x470, w);
    let z = load(ram, 0xfe8, wn);
    let d = load(ram, 0xf28, wn);
    let n = load(ram, 0xf88, wn);
    let mut out = (zero(), zero(), zero(), zero());
    let err = 'sign: {
        let (Some(c), Some(fnn)) = (c, Field::new(&n)) else {
            break 'sign status::FAILED;
        };
        if !valid_point(&c, &gx, &gy) {
            break 'sign status::FAILED;
        }
        let Some((x1, y1)) = c.to_affine(&c.mul(&k, &Jac::affine(&gx, &gy))) else {
            break 'sign status::INVALID;
        };
        out.2 = x1.clone();
        out.3 = y1;
        let r = fnn.el(&x1);
        if r.is_zero() {
            break 'sign status::INVALID;
        }
        let Some(kinv) = fnn.inv(&fnn.el(&k)) else {
            break 'sign status::FAILED;
        };
        let s = fnn.mul(&kinv, &fnn.add(&fnn.el(&z), &fnn.mul(&r, &fnn.el(&d))));
        out.0 = r;
        out.1 = s.clone();
        if s.is_zero() {
            break 'sign status::RANGE;
        }
        status::OK
    };
    store(ram, 0x730, &out.0, w);
    store(ram, 0x788, &out.1, w);
    store(ram, 0x1400, &out.2, w);
    store(ram, 0x1458, &out.3, w);
    put_word(ram, 0xfe0, err);
    clear_except(
        ram,
        &[
            (0x730, w + 1),
            (0x788, w + 1),
            (0x1400, w + 1),
            (0x1458, w + 1),
            (0xfe0, 1),
        ],
    );
}

fn ecdsa_verify(ram: &mut [u32]) {
    let (c, w) = curve(ram, 0x4c8, 0x468, 0x470, None, 0x4d0);
    let wn = words(word(ram, 0x408), ECC_MAX_BITS);
    let gx = load(ram, 0x678, w);
    let gy = load(ram, 0x6d0, w);
    let qx = load(ram, 0x12f8, w);
    let qy = load(ram, 0x1350, w);
    let r = load(ram, 0x10e0, wn);
    let s = load(ram, 0xc68, wn);
    let z = load(ram, 0x13a8, wn);
    let n = load(ram, 0x1088, wn);
    let mut computed = zero();
    let result = 'verify: {
        let (Some(c), Some(fnn)) = (c, Field::new(&n)) else {
            break 'verify status::INVALID;
        };
        if r.is_zero() || s.is_zero() || !r.lt(&n) || !s.lt(&n) {
            break 'verify status::INVALID;
        }
        let Some(wi) = fnn.inv(&s) else {
            break 'verify status::INVALID;
        };
        let u1 = fnn.mul(&fnn.el(&z), &wi);
        let u2 = fnn.mul(&r, &wi);
        let g = Jac::affine(&c.f.el(&gx), &c.f.el(&gy));
        let q = Jac::affine(&c.f.el(&qx), &c.f.el(&qy));
        let sum = c.add(&c.mul(&u1, &g), &c.mul(&u2, &q));
        let Some((x1, _)) = c.to_affine(&sum) else {
            break 'verify status::INVALID;
        };
        computed = fnn.el(&x1);
        if computed == r {
            status::OK
        } else {
            status::INVALID
        }
    };
    store(ram, 0x578, &computed, w);
    put_word(ram, 0x5d0, result);
}

fn ecc_add(ram: &mut [u32]) {
    let (c, w) = curve(ram, 0x408, 0x410, 0x418, None, 0x470);
    let out = c.map_or((zero(), zero(), zero()), |c| {
        let p = c.jacobian(
            &load(ram, 0x628, w),
            &load(ram, 0x680, w),
            &load(ram, 0x6d8, w),
        );
        let q = c.jacobian(
            &load(ram, 0x730, w),
            &load(ram, 0x788, w),
            &load(ram, 0x7e0, w),
        );
        match c.to_affine(&c.add(&p, &q)) {
            Some((x, y)) => (x, y, one()),
            None => (zero(), one(), zero()),
        }
    });
    store(ram, 0xd60, &out.0, w);
    store(ram, 0xdb8, &out.1, w);
    store(ram, 0xe10, &out.2, w);
}

fn ecc_ladder(ram: &mut [u32]) {
    let (c, w) = curve(ram, 0x408, 0x410, 0x418, None, 0x470);
    let ws = w.max(words(word(ram, 0x400), ECC_MAX_BITS));
    let k = load(ram, 0x520, ws);
    let m = load(ram, 0x578, ws);
    let (out, err) = match c {
        Some(c) => {
            let p = c.jacobian(
                &load(ram, 0x628, w),
                &load(ram, 0x680, w),
                &load(ram, 0x6d8, w),
            );
            let q = c.jacobian(
                &load(ram, 0x730, w),
                &load(ram, 0x788, w),
                &load(ram, 0x7e0, w),
            );
            match c.to_affine(&c.add(&c.mul(&k, &p), &c.mul(&m, &q))) {
                Some(xy) => (xy, status::OK),
                None => ((zero(), zero()), status::INVALID),
            }
        }
        None => ((zero(), zero()), status::FAILED),
    };
    store(ram, 0x578, &out.0, w);
    store(ram, 0x5d0, &out.1, w);
    put_word(ram, 0x520, err);
}

fn proj_to_affine(ram: &mut [u32]) {
    let bits = word(ram, 0x408);
    let w = words(bits, ECC_MAX_BITS);
    let field = if bits > ECC_MAX_BITS {
        None
    } else {
        Field::new(&load(ram, 0x470, w))
    };
    let (out, err) = match field {
        Some(f) => {
            let z = f.el(&load(ram, 0xe10, w));
            match f.inv(&z) {
                Some(zi) => (
                    (
                        f.mul(&f.el(&load(ram, 0xd60, w)), &zi),
                        f.mul(&f.el(&load(ram, 0xdb8, w)), &zi),
                    ),
                    status::OK,
                ),
                None => ((zero(), zero()), status::INVALID),
            }
        }
        None => ((zero(), zero()), status::FAILED),
    };
    store(ram, 0x578, &out.0, w);
    store(ram, 0x5d0, &out.1, w);
    put_word(ram, 0x680, err);
}

// ---------------------------------------------------------------------------
// The shared half
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cr: u32,
    sr: u32,
    ram: Vec<u32>,
}

impl State {
    fn reset() -> State {
        // The RAM is cleared as the reset is released (§53.3.3).
        State {
            cr: 0,
            sr: 0,
            ram: vec![0; RAM_WORDS],
        }
    }

    fn irq(&self) -> bool {
        self.sr & SR_FLAGS & self.cr & CR_IE != 0
    }
}

struct Shared {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    level: AtomicBool,
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared").finish_non_exhaustive()
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB2RSTR1.PKARST`.
        *self.state.lock() = State::reset();
        self.drive(true);
    }
}

impl Shared {
    /// Drive `irq` where it moved, or always. Called with no lock held.
    fn drive(&self, force: bool) {
        let level = self.state.lock().irq();
        let pin = self.irq.lock().clone();
        let was = self.level.swap(level, Ordering::Relaxed);
        if (force || was != level)
            && let Some(pin) = pin
        {
            pin.set(Level::from_bool(level));
        }
    }

    fn write_cr(state: &mut State, value: u32) {
        let en = value & CR_EN != 0;
        let was_en = state.cr & CR_EN != 0;
        let wanted = (value & CR_MODE) >> CR_MODE_SHIFT;
        let mut mode = (state.cr & CR_MODE) >> CR_MODE_SHIFT;
        if en && !mode::legal(wanted) {
            // "The write to MODE[5:0] bitfield is ignored" (§53.7.1).
            state.sr |= SR_OPERRF;
        } else if state.sr & SR_OPERRF == 0 {
            mode = wanted;
        }
        state.cr = (value & (CR_EN | CR_IE)) | (mode << CR_MODE_SHIFT);
        if !en {
            // "When EN = 0, the PKA peripheral is kept under reset, with its
            // memory still accessible" (§53.3.6).
            state.sr = 0;
            return;
        }
        if !was_en {
            // The RAM erase and the RNG handshake are immediate.
            state.sr |= SR_INITOK;
        }
        if value & CR_START != 0 && state.sr & SR_INITOK != 0 && state.sr & SR_OPERRF == 0 {
            if mode::legal(wanted) {
                run(mode, &mut state.ram);
                state.sr |= SR_PROCENDF;
            } else {
                state.sr |= SR_OPERRF;
            }
        }
    }

    fn read_word(&self, offset: u64, attrs: MemAttrs) -> u32 {
        let mut state = self.state.lock();
        match offset {
            CR => state.cr,
            SR => state.sr,
            CLRFR => 0,
            o if (RAM_BASE..RAM_END).contains(&o) => state.ram[index(o)],
            _ => {
                if !attrs.debug {
                    state.sr |= SR_ADDRERRF;
                }
                0
            }
        }
    }

    fn write_word(&self, offset: u64, value: u32, attrs: MemAttrs) -> MemResult {
        let mut state = self.state.lock();
        match offset {
            o if (RAM_BASE..RAM_END).contains(&o) => state.ram[index(o)] = value,
            // A debugger may poke the RAM, never start an operation.
            _ if attrs.debug => return Err(BusError::BadAccess),
            CR => Shared::write_cr(&mut state, value),
            SR => {}
            CLRFR => state.sr &= !(value & SR_FLAGS),
            _ => state.sr |= SR_ADDRERRF,
        }
        Ok(())
    }
}

impl MemOps for Shared {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            dst.fill(0);
            return Ok(());
        }
        let value = self.read_word(offset, attrs);
        dst.copy_from_slice(&value.to_le_bytes());
        if !attrs.debug {
            self.drive(false);
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            return Ok(());
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.write_word(offset, value, attrs)?;
        self.drive(false);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32U5 PKA.
#[derive(Debug)]
pub struct Pka {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Pka {
    /// Validate `props` (it takes none) and build the block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for any property.
    pub fn new(props: &Props) -> Result<Pka> {
        props.reader().finish()?;
        Ok(Pka::build())
    }

    /// Build one directly.
    #[must_use]
    pub fn build() -> Pka {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            level: AtomicBool::new(false),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "pka",
            REGISTER_BYTES,
            Arc::clone(&shared) as Arc<dyn MemOps>,
        ));
        Pka { shared, region }
    }

    /// `PKA_SR`, without side effects.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.state.lock().sr
    }
}

impl Device for Pka {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `map` places the region and `wire` the pins.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.shared.state.lock() = State::reset();
        self.shared.drive(true);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock().clone();
        w.write_u32(state.cr)?;
        w.write_u32(state.sr)?;
        for word in &state.ram {
            w.write_u32(*word)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        s.cr = r.read_u32()?;
        s.sr = r.read_u32()?;
        for word in s.ram.iter_mut() {
            *word = r.read_u32()?;
        }
        if s.cr & !(CR_EN | CR_IE | CR_MODE) != 0 || s.sr & !(SR_INITOK | SR_FLAGS) != 0 {
            return Err(Error::State(String::from(
                "st.pka: a register state no sequence of accesses reaches",
            )));
        }
        *self.shared.state.lock() = s;
        self.shared.drive(true);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != pin::IRQ {
            return Err(Error::Config {
                at: String::from(port),
                message: format!("st.pka drives `{}`", pin::IRQ),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.drive(true);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.drive(true);
    }
}

impl Instance for Pka {}

/// The `st.pka` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 public key accelerator: modular exponentiation (normal, fast, protected), \
              RSA CRT, Montgomery parameter and multiplication, modular and arithmetic \
              operations, and prime-field ECC: scalar multiplication, point check, ECDSA sign \
              and verify, complete addition, double base ladder, projective to affine",
    properties: &[],
    construct: |props| Ok(Box::new(Pka::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pka::new(props)?)))
}

/// What the validator should know about `st.pka`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(pin::IRQ, PortDir::Out);
    // `RCC_AHB2ENR1.PKAEN` and `RCC_AHB2RSTR1.PKARST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
