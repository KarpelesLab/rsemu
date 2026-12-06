//! The SAM D5x public-key cryptography controller and its ROM library
//! (`samd51.pukcc`; DS60001507N §43), as a behavioural model of the library.
//!
//! On the part the PUKCC is a big-number coprocessor whose register block
//! Microchip does not document, driven by the **PUKCL**, a library in ROM.
//! Firmware never touches the coprocessor: it fills a parameter block, calls
//! the ROM through a jump table, and reads the status and results back. So
//! that interface is what this models — the library's *services*, computed
//! here — behind **a ROM of our own**: no Microchip ROM content is in this
//! tree, and none is needed.
//!
//! # Sources
//!
//! * DS60001507N §43.3: what every service computes, its parameters and their
//!   lengths, the options, the coordinate conventions, the return codes
//!   (Table 43-4), and the SelfTest check values (§43.3.4.1.6).
//! * **Facts from Microchip PUKCL headers, by owner decision** — the
//!   `CryptoLib_*_pb.h` files of Microchip's ASF4 PUKCC driver, read for
//!   interface facts only (no code or comment of theirs is reproduced): the
//!   jump table at `0x0200_0000` and each service's entry in it, the Crypto
//!   RAM at `0x0201_1000` (4 KiB, reached by 16-bit `nu1` pointers that are
//!   the low half of `0x0201_xxxx`), `PUKCCSR` at `0x4200_302C` with its
//!   `CLRRAM_BUSY` bit, the service codes `vPUKCL_Process` stores in the
//!   header, the parameter blocks' field order and widths, the option bits,
//!   the extended return codes, and the library version the SelfTest reports
//!   (`0x04070100`).
//! * BitBox02 firmware (Apache-2.0, © Shift Crypto AG): `src/pukcc/pukcc.c`
//!   shows how a real image drives the library — SelfTest, then
//!   `ZpEcDsaVerifyFast` with the Crypto RAM laid out by hand and the
//!   modular constant `Cns` left unset — and its boot loader v1.0.1, run
//!   black-box on the `bitbox02` board, verifies the released firmware's
//!   P-256 signatures through this model (`tests/bitbox02_board.rs`).
//!
//! No emulator source of any licence was consulted.
//!
//! # The calling convention
//!
//! A service is called as a function at `0x0200_0000 + 4n + 1` (Thumb) with
//! `r0` pointing at the parameter block, after the caller has stored the
//! service code in the block's first byte and `PUKCL_COMPUTATION_NOT_STARTED`
//! in its status. The block is a 16-byte header — service (u8), sub-service
//! (u8), options (u16), the `Specific` flags word (bit 0 `CarryIn`, 1
//! `CarryOut`, 2 `Zero`, 3 `Gf2n`, 4 `Violation`), status (u16), padding —
//! then the service's own parameters.
//!
//! The ROM here is ours: each 4-byte jump-table slot is `movs r1, #4n; b
//! common`, and `common` stores `r1` to this block's `ENTRY` register and
//! `r0` to `PARAM` and returns. The store to `PARAM` runs the service, so the
//! work is done by the time the caller's `bx lr` lands. A slot whose offset
//! does not match the service code in the header is answered
//! `PUKCL_WRONG_SERVICE`, as the library does.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x02C` | `PUKCCSR`: bit 0 `CLRRAM_BUSY`, which reads zero — the Crypto RAM is cleared at once |
//! | `0x100` | `ENTRY` (the model's): the jump-table offset the stub came through |
//! | `0x104` | `PARAM` (the model's): a write runs the service on the block at that address |
//!
//! # What a service computes
//!
//! Numbers are little-endian byte strings, as the library keeps them, with
//! the zero padding words §43.3.3.4 asks for. Every result is exact: where the
//! library's fast reduction may return a value congruent to the true one
//! plus a small multiple of the modulus, this returns the reduced value, which
//! is one of the values the data sheet allows. Points are Jacobian projective
//! (`X/Z²`, `Y/Z³`, §43.3.6.1); a point the model *computes* comes back with
//! `Z = 1`, which is a valid representation of it, and the point at infinity
//! with `Z = 0`.
//!
//! | Services | Notes |
//! | --- | --- |
//! | SelfTest | version `0x04070100`, check numbers `0x6E70DDD2`/`0x25C8D64F`, step 3; clears the Crypto RAM |
//! | ClearFlags, Swap, Fill, FastCopy, CondCopy, Comp | as §43.3.4 |
//! | Smult, Fmult, Square | `[Z] ± (product + CarryOperand)` with every carry option, `CarryOut` and `Zero`; with a reduction option the result is reduced exactly modulo N into X |
//! | Div, GCD | quotient and remainder; GCD into Z with the inverse of X modulo Y into A when it exists |
//! | RedMod | setup writes the model's own `Cns` (below); reduction and normalisation are exact |
//! | ExpMod | `X^Exp mod N` into X; the exponent follows its zero spill word and is unmasked with `u1Blinding` (§43.3.5.2.4) |
//! | ZpEccAddFast, ZpEccAddSubFast, ZpEccDblFast, ZpEccMulFast | over y² = x³ + ax + b mod p, for any p and a |
//! | ZpEcConvProjToAffine, ZpEcConvAffineToProjective, ZpEcRandomiseCoordinate, ZpEcPointIsOnCurve | randomising multiplies by the given λ: (λ²X, λ³Y, λZ) |
//! | ZpEcDsaGenerateFast, ZpEcDsaVerifyFast, ZpEcDsaQuickVerify | FIPS 186 ECDSA with the caller's hash and k |
//!
//! `Cns`, the "setup constant" the fast reduction uses, is not defined by
//! the data sheet beyond its length; the model writes ⌊2^(8·(2L+8)) / N⌋
//! truncated to its `u2ModLength + 12` bytes, and no service here reads it.
//!
//! **Not modelled**, answered `PUKCL_UNKNOWN_SERVICE`: the GF(2ⁿ) services,
//! CRT exponentiation, prime generation, the ANSI X9.31 generator (`Rng`) and
//! `ZpEccQuickDualMulFast`, whose result placement the data sheet does not
//! pin down. The parameter checks are the alignment, length and
//! Crypto-RAM-placement ones; overlaps between areas are not refused.
//! Computation takes no time.

use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral};

const CLASS_NAME: &str = "samd51.pukcc";
const STATE_VERSION: u32 = 1;

/// Where the jump table is.
pub const ROM_BASE: u32 = 0x0200_0000;
/// How much of the ROM window this model decodes.
pub const ROM_BYTES: u64 = 0x200;
/// Where the Crypto RAM is, and how big.
pub const CRAM_BASE: u32 = 0x0201_1000;
/// The Crypto RAM's size.
pub const CRAM_BYTES: usize = 0x1000;
/// What a 16-bit `nu1` pointer is the low half of.
const NU1_HIGH: u32 = 0x0201_0000;

const PUKCCSR: u32 = 0x2c;
const ENTRY: u32 = 0x100;
const PARAM: u32 = 0x104;

/// The library version SelfTest reports.
pub const PUKCL_VERSION: u32 = 0x0407_0100;
/// The PUKCC version SelfTest reports: the model's, the data sheet giving no
/// value and no firmware checking it.
const PUKCC_VERSION: u32 = 0x0000_0001;

// Return codes (Table 43-4, and the headers' extended set).
const OK: u16 = 0x0000;
const UNKNOWN_SERVICE: u16 = 0xc002;
const UNEXPLOITABLE_OPTIONS: u16 = 0xc003;
const NOT_IN_CRAM: u16 = 0xc011;
const WRONG_LENGTH: u16 = 0xc014;
const BAD_ALIGNMENT: u16 = 0xc015;
const DIVISION_BY_ZERO: u16 = 0xc101;
const MALFORMED_MODULUS: u16 = 0xc102;
const WRONG_SERVICE: u16 = 0xc106;
const POINT_AT_INFINITY: u16 = 0x8001;
const WRONG_SIGNATURE: u16 = 0x8002;
const WRONG_SELECT_NUMBER: u16 = 0x8003;
const NOT_ON_CURVE: u16 = 0x8004;

// `Specific` flag bits.
const CARRY_IN: u32 = 1 << 0;
const CARRY_OUT: u32 = 1 << 1;
const ZERO: u32 = 1 << 2;
const VIOLATION: u32 = 1 << 4;

/// A service: its code in the header and its jump-table offset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Service(u8, u8);

const SERVICES: &[(&str, Service)] = &[
    ("GF2NEcRandomiseCoordinate", Service(0x54, 0x04)),
    ("RedMod", Service(0x50, 0x08)),
    ("CondCopy", Service(0x51, 0x0c)),
    ("ClearFlags", Service(0x5f, 0x10)),
    ("GF2NEccDblFast", Service(0x69, 0x14)),
    ("Fmult", Service(0x71, 0x18)),
    ("GCD", Service(0x5d, 0x1c)),
    ("GF2NEccMulFast", Service(0x64, 0x20)),
    ("Comp", Service(0x6b, 0x24)),
    ("ZpEcDsaGenerateFast", Service(0x53, 0x28)),
    ("ZpEcDsaVerifyFast", Service(0x55, 0x2c)),
    ("GF2NEccAddFast", Service(0x59, 0x30)),
    ("ZpEccDblFast", Service(0x60, 0x34)),
    ("ZpEccAddFast", Service(0x66, 0x38)),
    ("Fill", Service(0x6f, 0x3c)),
    ("ZpEccMulFast", Service(0x65, 0x40)),
    ("GF2NEcDsaVerifyFast", Service(0x74, 0x44)),
    ("Smult", Service(0x67, 0x48)),
    ("Square", Service(0x6d, 0x4c)),
    ("Div", Service(0x52, 0x50)),
    ("SelfTest", Service(0x5b, 0x54)),
    ("PrimeGen", Service(0x6e, 0x58)),
    ("CRT", Service(0x58, 0x5c)),
    ("FastCopy", Service(0x5c, 0x60)),
    ("GF2NEcDsaGenerateFast", Service(0x70, 0x64)),
    ("ZpEcConvAffineToProjective", Service(0x61, 0x68)),
    ("GF2NEcPointIsOnCurve", Service(0x57, 0x6c)),
    ("Rng", Service(0x62, 0x70)),
    ("Swap", Service(0x63, 0x74)),
    ("ZpEcRandomiseCoordinate", Service(0x5e, 0x78)),
    ("GF2NEcConvAffineToProjective", Service(0x73, 0x7c)),
    ("ExpMod", Service(0x6c, 0x80)),
    ("ZpEcConvProjToAffine", Service(0x56, 0x84)),
    ("GF2NEcConvProjToAffine", Service(0x72, 0x88)),
    ("ZpEcPointIsOnCurve", Service(0x68, 0x8c)),
    ("ZpEccAddSubFast", Service(0x75, 0x94)),
    ("ZpEccQuickDualMulFast", Service(0x76, 0x98)),
    ("ZpEcDsaQuickVerify", Service(0x77, 0x9c)),
];

/// The service code `name` is stored under, for a test or an embedder that
/// builds a parameter block.
#[must_use]
pub fn service_code(name: &str) -> Option<u8> {
    SERVICES.iter().find(|(n, _)| *n == name).map(|(_, s)| s.0)
}

/// The jump-table entry `name` is called at (Thumb bit included).
#[must_use]
pub fn service_entry(name: &str) -> Option<u32> {
    SERVICES
        .iter()
        .find(|(n, _)| *n == name)
        .map(|(_, s)| ROM_BASE + u32::from(s.1) + 1)
}

/// Our ROM: a `movs r1, #off; b common` per jump-table slot, and `common`
/// at 0x100 storing `r1` to `ENTRY` and `r0` to `PARAM` before `bx lr`.
fn rom() -> [u8; ROM_BYTES as usize] {
    let mut rom = [0u8; ROM_BYTES as usize];
    for k in 0..0x28usize {
        let at = 4 * k;
        rom[at] = at as u8;
        rom[at + 1] = 0x21; // movs r1, #imm8
        // b.n common: the offset counts halfwords from the branch + 4.
        let off = ((0x100 - (at + 2 + 4)) / 2) as u16;
        rom[at + 2..at + 4].copy_from_slice(&(0xe000 | (off & 0x7ff)).to_le_bytes());
    }
    // ldr r2, [pc, #4]; str r1, [r2]; str r0, [r2, #4]; bx lr; .word ENTRY
    let common: [u8; 12] = [0x01, 0x4a, 0x11, 0x60, 0x50, 0x60, 0x70, 0x47, 0, 0, 0, 0];
    rom[0x100..0x10c].copy_from_slice(&common);
    rom[0x108..0x10c].copy_from_slice(&(0x4200_3000u32 + ENTRY).to_le_bytes());
    rom
}

// ---------------------------------------------------------------------------
// Big numbers
// ---------------------------------------------------------------------------

/// Unsigned big integers on 32-bit limbs, least significant first, always
/// trimmed of high zero limbs. What the services need and nothing else:
/// written out here rather than borrowed because the library takes any
/// length up to 4 KiB, which fixed-width types do not.
mod mp {
    use alloc::vec;
    use alloc::vec::Vec;
    use core::cmp::Ordering;

    #[derive(Debug, Clone, PartialEq, Eq, Default)]
    pub(super) struct N(pub(super) Vec<u32>);

    impl N {
        pub(super) fn zero() -> N {
            N(Vec::new())
        }

        pub(super) fn from_u64(v: u64) -> N {
            N(vec![v as u32, (v >> 32) as u32]).trim()
        }

        pub(super) fn from_le(bytes: &[u8]) -> N {
            let mut limbs = vec![0u32; bytes.len().div_ceil(4)];
            for (i, b) in bytes.iter().enumerate() {
                limbs[i / 4] |= u32::from(*b) << (8 * (i % 4));
            }
            N(limbs).trim()
        }

        /// The low `len` bytes, little-endian, zero-extended.
        pub(super) fn to_le(&self, len: usize) -> Vec<u8> {
            (0..len)
                .map(|i| self.0.get(i / 4).map_or(0, |l| (l >> (8 * (i % 4))) as u8))
                .collect()
        }

        fn trim(mut self) -> N {
            while self.0.last() == Some(&0) {
                self.0.pop();
            }
            self
        }

        pub(super) fn is_zero(&self) -> bool {
            self.0.is_empty()
        }

        pub(super) fn bits(&self) -> usize {
            self.0
                .last()
                .map_or(0, |top| 32 * (self.0.len() - 1) + (32 - top.leading_zeros() as usize))
        }

        pub(super) fn bit(&self, i: usize) -> bool {
            self.0.get(i / 32).is_some_and(|l| l >> (i % 32) & 1 != 0)
        }

        pub(super) fn cmp(&self, other: &N) -> Ordering {
            self.0
                .len()
                .cmp(&other.0.len())
                .then_with(|| self.0.iter().rev().cmp(other.0.iter().rev()))
        }

        pub(super) fn add(&self, other: &N) -> N {
            let n = self.0.len().max(other.0.len());
            let mut out = Vec::with_capacity(n + 1);
            let mut carry = 0u64;
            for i in 0..n {
                let s = u64::from(*self.0.get(i).unwrap_or(&0))
                    + u64::from(*other.0.get(i).unwrap_or(&0))
                    + carry;
                out.push(s as u32);
                carry = s >> 32;
            }
            out.push(carry as u32);
            N(out).trim()
        }

        /// `self − other`; the caller makes sure it is not negative.
        pub(super) fn sub(&self, other: &N) -> N {
            let mut out = Vec::with_capacity(self.0.len());
            let mut borrow = 0i64;
            for (i, limb) in self.0.iter().enumerate() {
                let d = i64::from(*limb) - i64::from(*other.0.get(i).unwrap_or(&0)) - borrow;
                out.push(d as u32);
                borrow = i64::from(d < 0);
            }
            N(out).trim()
        }

        pub(super) fn mul(&self, other: &N) -> N {
            if self.is_zero() || other.is_zero() {
                return N::zero();
            }
            let mut out = vec![0u32; self.0.len() + other.0.len()];
            for (i, a) in self.0.iter().enumerate() {
                let mut carry = 0u64;
                for (j, b) in other.0.iter().enumerate() {
                    let t = u64::from(*a) * u64::from(*b) + u64::from(out[i + j]) + carry;
                    out[i + j] = t as u32;
                    carry = t >> 32;
                }
                out[i + other.0.len()] = carry as u32;
            }
            N(out).trim()
        }

        fn shl_bits(&self, s: u32) -> Vec<u32> {
            let mut out = vec![0u32; self.0.len() + 1];
            for (i, l) in self.0.iter().enumerate() {
                out[i] |= l << s;
                if s != 0 {
                    out[i + 1] = l >> (32 - s);
                }
            }
            out
        }

        /// Quotient and remainder (Knuth, TAOCP vol. 2, §4.3.1, Algorithm D).
        pub(super) fn divrem(&self, d: &N) -> (N, N) {
            assert!(!d.is_zero(), "the caller checks for a zero divisor");
            if self.cmp(d) == Ordering::Less {
                return (N::zero(), self.clone());
            }
            if d.0.len() == 1 {
                let dv = u64::from(d.0[0]);
                let mut q = vec![0u32; self.0.len()];
                let mut r = 0u64;
                for i in (0..self.0.len()).rev() {
                    let cur = (r << 32) | u64::from(self.0[i]);
                    q[i] = (cur / dv) as u32;
                    r = cur % dv;
                }
                return (N(q).trim(), N::from_u64(r));
            }
            let s = d.0.last().copied().unwrap_or(1).leading_zeros();
            let mut v = d.shl_bits(s);
            v.pop();
            let mut u = self.shl_bits(s);
            let n = v.len();
            let m = u.len() - n - 1;
            let mut q = vec![0u32; m + 1];
            let b = 1u64 << 32;
            for j in (0..=m).rev() {
                let num = (u64::from(u[j + n]) << 32) | u64::from(u[j + n - 1]);
                let mut qhat = num / u64::from(v[n - 1]);
                let mut rhat = num % u64::from(v[n - 1]);
                while qhat >= b || qhat * u64::from(v[n - 2]) > ((rhat << 32) | u64::from(u[j + n - 2])) {
                    qhat -= 1;
                    rhat += u64::from(v[n - 1]);
                    if rhat >= b {
                        break;
                    }
                }
                let mut borrow = 0i64;
                let mut carry = 0u64;
                for i in 0..n {
                    let p = qhat * u64::from(v[i]) + carry;
                    carry = p >> 32;
                    let t = i64::from(u[i + j]) - borrow - i64::from(p as u32);
                    u[i + j] = t as u32;
                    borrow = i64::from(t < 0);
                }
                let t = i64::from(u[j + n]) - borrow - carry as i64;
                u[j + n] = t as u32;
                if t < 0 {
                    qhat -= 1;
                    let mut c = 0u64;
                    for i in 0..n {
                        let s2 = u64::from(u[i + j]) + u64::from(v[i]) + c;
                        u[i + j] = s2 as u32;
                        c = s2 >> 32;
                    }
                    u[j + n] = u[j + n].wrapping_add(c as u32);
                }
                q[j] = qhat as u32;
            }
            let mut r = vec![0u32; n];
            for i in 0..n {
                r[i] = (u[i] >> s) | if s == 0 { 0 } else { u[i + 1] << (32 - s) };
            }
            (N(q).trim(), N(r).trim())
        }

        pub(super) fn rem(&self, m: &N) -> N {
            self.divrem(m).1
        }

        pub(super) fn mulmod(&self, other: &N, m: &N) -> N {
            self.mul(other).rem(m)
        }

        pub(super) fn addmod(&self, other: &N, m: &N) -> N {
            self.add(other).rem(m)
        }

        /// `(self − other) mod m`, both already reduced.
        pub(super) fn submod(&self, other: &N, m: &N) -> N {
            if self.cmp(other) == Ordering::Less {
                self.add(m).sub(other)
            } else {
                self.sub(other)
            }
        }

        pub(super) fn powmod(&self, e: &N, m: &N) -> N {
            let mut r = N::from_u64(1).rem(m);
            let base = self.rem(m);
            for i in (0..e.bits()).rev() {
                r = r.mulmod(&r, m);
                if e.bit(i) {
                    r = r.mulmod(&base, m);
                }
            }
            r
        }

        /// The inverse modulo `m`, if `gcd(self, m) = 1`.
        pub(super) fn invmod(&self, m: &N) -> Option<N> {
            let (g, x) = self.rem(m).gcd_inv(m);
            (g == N::from_u64(1)).then_some(x)
        }

        /// `(gcd(self, m), x)` with `self·x ≡ gcd (mod m)`, the extended
        /// Euclidean algorithm with its coefficient kept reduced modulo `m`.
        pub(super) fn gcd_inv(&self, m: &N) -> (N, N) {
            let (mut r0, mut r1) = (m.clone(), self.clone());
            let (mut t0, mut t1) = (N::zero(), N::from_u64(1).rem(m));
            while !r1.is_zero() {
                let (q, r) = r0.divrem(&r1);
                let t = t0.submod(&q.mulmod(&t1, m), m);
                r0 = core::mem::replace(&mut r1, r);
                t0 = core::mem::replace(&mut t1, t);
            }
            (r0, t0)
        }
    }
}

use mp::N;

// ---------------------------------------------------------------------------
// Elliptic curves over GF(p), Jacobian coordinates
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct Curve {
    p: N,
    a: N,
}

#[derive(Debug, Clone)]
struct Jac {
    x: N,
    y: N,
    z: N,
}

impl Curve {
    fn infinity(&self) -> Jac {
        Jac {
            x: N::from_u64(1),
            y: N::from_u64(1),
            z: N::zero(),
        }
    }

    fn dbl(&self, pt: &Jac) -> Jac {
        let p = &self.p;
        if pt.z.is_zero() || pt.y.is_zero() {
            return self.infinity();
        }
        let yy = pt.y.mulmod(&pt.y, p);
        let s = N::from_u64(4).mulmod(&pt.x.mulmod(&yy, p), p);
        let zz = pt.z.mulmod(&pt.z, p);
        let m = N::from_u64(3)
            .mulmod(&pt.x.mulmod(&pt.x, p), p)
            .addmod(&self.a.mulmod(&zz.mulmod(&zz, p), p), p);
        let x3 = m.mulmod(&m, p).submod(&s.addmod(&s, p), p);
        let y3 = m
            .mulmod(&s.submod(&x3, p), p)
            .submod(&N::from_u64(8).mulmod(&yy.mulmod(&yy, p), p), p);
        let z3 = N::from_u64(2).mulmod(&pt.y.mulmod(&pt.z, p), p);
        Jac { x: x3, y: y3, z: z3 }
    }

    fn add(&self, a: &Jac, b: &Jac) -> Jac {
        let p = &self.p;
        if a.z.is_zero() {
            return b.clone();
        }
        if b.z.is_zero() {
            return a.clone();
        }
        let z1z1 = a.z.mulmod(&a.z, p);
        let z2z2 = b.z.mulmod(&b.z, p);
        let u1 = a.x.mulmod(&z2z2, p);
        let u2 = b.x.mulmod(&z1z1, p);
        let s1 = a.y.mulmod(&b.z.mulmod(&z2z2, p), p);
        let s2 = b.y.mulmod(&a.z.mulmod(&z1z1, p), p);
        if u1 == u2 {
            return if s1 == s2 { self.dbl(a) } else { self.infinity() };
        }
        let h = u2.submod(&u1, p);
        let r = s2.submod(&s1, p);
        let hh = h.mulmod(&h, p);
        let hhh = h.mulmod(&hh, p);
        let v = u1.mulmod(&hh, p);
        let x3 = r
            .mulmod(&r, p)
            .submod(&hhh, p)
            .submod(&v.addmod(&v, p), p);
        let y3 = r
            .mulmod(&v.submod(&x3, p), p)
            .submod(&s1.mulmod(&hhh, p), p);
        let z3 = h.mulmod(&a.z.mulmod(&b.z, p), p);
        Jac { x: x3, y: y3, z: z3 }
    }

    fn neg(&self, a: &Jac) -> Jac {
        Jac {
            x: a.x.clone(),
            y: N::zero().submod(&a.y.rem(&self.p), &self.p),
            z: a.z.clone(),
        }
    }

    fn mul(&self, k: &N, a: &Jac) -> Jac {
        let mut r = self.infinity();
        for i in (0..k.bits()).rev() {
            r = self.dbl(&r);
            if k.bit(i) {
                r = self.add(&r, a);
            }
        }
        r
    }

    /// The affine point, or `None` at infinity.
    fn affine(&self, a: &Jac) -> Option<(N, N)> {
        let p = &self.p;
        let z = a.z.rem(p);
        let zi = z.invmod(p)?;
        let zi2 = zi.mulmod(&zi, p);
        Some((
            a.x.mulmod(&zi2, p),
            a.y.mulmod(&zi2.mulmod(&zi, p), p),
        ))
    }

    /// The point normalised to `Z = 1`, or at infinity `Z = 0`.
    fn normal(&self, a: &Jac) -> Jac {
        match self.affine(a) {
            Some((x, y)) => Jac { x, y, z: N::from_u64(1) },
            None => self.infinity(),
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cram: Vec<u8>,
    entry: u32,
}

impl State {
    fn fresh() -> State {
        State {
            cram: vec![0; CRAM_BYTES],
            entry: 0,
        }
    }
}

/// A SAM D5x PUKCC with the PUKCL as a behavioural model.
#[derive(Debug)]
pub struct Pukcc {
    state: Mutex<State>,
}

/// A failed parameter check, as the status it answers.
type Fail = u16;

/// One service call under way: the block's address, its header and the
/// Crypto RAM, with the reads and writes the services make.
struct Call<'a, 'b> {
    ctx: &'a mut Ctx<'b>,
    cram: &'a mut Vec<u8>,
    block: u32,
    option: u16,
    specific: u32,
}

impl Call<'_, '_> {
    /// Read `dst.len()` bytes at a 32-bit address: the Crypto RAM directly,
    /// anything else over the bus.
    fn read_at(&mut self, addr: u32, dst: &mut [u8]) -> bool {
        let off = addr.wrapping_sub(CRAM_BASE) as usize;
        if addr >= CRAM_BASE && off + dst.len() <= CRAM_BYTES {
            dst.copy_from_slice(&self.cram[off..off + dst.len()]);
            true
        } else {
            self.ctx.bus_read(addr, dst)
        }
    }

    fn write_at(&mut self, addr: u32, src: &[u8]) -> bool {
        let off = addr.wrapping_sub(CRAM_BASE) as usize;
        if addr >= CRAM_BASE && off + src.len() <= CRAM_BYTES {
            self.cram[off..off + src.len()].copy_from_slice(src);
            true
        } else {
            self.ctx.bus_write(addr, src)
        }
    }

    fn u16_at(&mut self, off: u32) -> u16 {
        let mut b = [0u8; 2];
        self.read_at(self.block + 16 + off, &mut b);
        u16::from_le_bytes(b)
    }

    fn u32_at(&mut self, off: u32) -> u32 {
        let mut b = [0u8; 4];
        self.read_at(self.block + 16 + off, &mut b);
        u32::from_le_bytes(b)
    }

    /// The Crypto RAM span `{nu1, len}` as a byte range, checked.
    fn span(&self, nu1: u16, len: usize) -> core::result::Result<core::ops::Range<usize>, Fail> {
        if !nu1.is_multiple_of(4) {
            return Err(BAD_ALIGNMENT);
        }
        let addr = NU1_HIGH | u32::from(nu1);
        let off = addr.wrapping_sub(CRAM_BASE) as usize;
        if addr < CRAM_BASE || off + len > CRAM_BYTES {
            return Err(NOT_IN_CRAM);
        }
        Ok(off..off + len)
    }

    fn get(&self, nu1: u16, len: usize) -> core::result::Result<N, Fail> {
        let r = self.span(nu1, len)?;
        Ok(N::from_le(&self.cram[r]))
    }

    fn bytes(&self, nu1: u16, len: usize) -> core::result::Result<Vec<u8>, Fail> {
        let r = self.span(nu1, len)?;
        Ok(self.cram[r].to_vec())
    }

    fn put(&mut self, nu1: u16, len: usize, v: &N) -> core::result::Result<(), Fail> {
        let r = self.span(nu1, len)?;
        self.cram[r].copy_from_slice(&v.to_le(len));
        Ok(())
    }

    fn put_bytes(&mut self, nu1: u16, src: &[u8]) -> core::result::Result<(), Fail> {
        let r = self.span(nu1, src.len())?;
        self.cram[r].copy_from_slice(src);
        Ok(())
    }

    /// A length a service takes: a multiple of four in `[4, 0xffc]` (or
    /// `[12, 0xffc]` for a modulus).
    fn length(len: u16, min: u16) -> core::result::Result<usize, Fail> {
        if len < min || len > 0xffc || !len.is_multiple_of(4) {
            Err(WRONG_LENGTH)
        } else {
            Ok(usize::from(len))
        }
    }

    fn flags(&mut self, carry: bool, zero: bool) {
        self.specific &= !(CARRY_OUT | ZERO | VIOLATION);
        if carry {
            self.specific |= CARRY_OUT;
        }
        if zero {
            self.specific |= ZERO;
        }
    }

    // -- the services ------------------------------------------------------

    fn self_test(&mut self) -> core::result::Result<u16, Fail> {
        self.cram.iter_mut().for_each(|b| *b = 0);
        let mut out = [0u8; 17];
        out[0..4].copy_from_slice(&PUKCL_VERSION.to_le_bytes());
        out[4..8].copy_from_slice(&PUKCC_VERSION.to_le_bytes());
        out[8..12].copy_from_slice(&0x6e70_ddd2u32.to_le_bytes());
        out[12..16].copy_from_slice(&0x25c8_d64fu32.to_le_bytes());
        out[16] = 3;
        self.write_at(self.block + 16, &out);
        Ok(OK)
    }

    fn swap(&mut self) -> core::result::Result<u16, Fail> {
        let (x, y) = (self.u16_at(6), self.u16_at(8));
        let len = Self::length(self.u16_at(16), 4)?;
        let (a, b) = (self.bytes(x, len)?, self.bytes(y, len)?);
        self.put_bytes(x, &b)?;
        self.put_bytes(y, &a)?;
        Ok(OK)
    }

    fn fill(&mut self) -> core::result::Result<u16, Fail> {
        let r = self.u16_at(12);
        let len = Self::length(self.u16_at(14), 4)?;
        let value = self.u32_at(16).to_le_bytes();
        let bytes: Vec<u8> = (0..len).map(|i| value[i % 4]).collect();
        self.put_bytes(r, &bytes)?;
        Ok(OK)
    }

    /// FastCopy and CondCopy share a layout: X at 6, R at 12, R's length at
    /// 14, X's at 16.
    fn copy(&mut self) -> core::result::Result<u16, Fail> {
        let (x, r) = (self.u16_at(6), self.u16_at(12));
        let rlen = Self::length(self.u16_at(14), 4)?;
        let mut out = vec![0u8; rlen];
        if x != 0 {
            let xlen = Self::length(self.u16_at(16), 4)?;
            if xlen > rlen {
                return Err(WRONG_LENGTH);
            }
            out[..xlen].copy_from_slice(&self.bytes(x, xlen)?);
        }
        self.put_bytes(r, &out)?;
        Ok(OK)
    }

    fn cond_copy(&mut self) -> core::result::Result<u16, Fail> {
        let carry = self.specific & CARRY_IN != 0;
        let go = match self.option {
            0 => true,
            1 => false,
            2 => carry,
            3 => !carry,
            _ => return Err(UNEXPLOITABLE_OPTIONS),
        };
        if go { self.copy() } else { Ok(OK) }
    }

    fn comp(&mut self) -> core::result::Result<u16, Fail> {
        let (x, y) = (self.u16_at(6), self.u16_at(8));
        let ylen = Self::length(self.u16_at(14), 4)?;
        let xlen = Self::length(self.u16_at(16), 4)?;
        if xlen > ylen {
            return Err(WRONG_LENGTH);
        }
        let xv = self.get(x, xlen)?.add(&N::from_u64(u64::from(self.specific & CARRY_IN)));
        let yv = self.get(y, ylen)?;
        let borrow = yv.cmp(&xv) == core::cmp::Ordering::Less;
        self.flags(borrow, yv == xv);
        Ok(OK)
    }

    /// The carry operand the options' carry field and `CarryIn` give.
    fn carry_operand(&self) -> core::result::Result<i64, Fail> {
        let cin = i64::from(self.specific & CARRY_IN != 0);
        let field = (self.option >> 2) & 0x3f;
        let cin = if field & 0x10 != 0 {
            1
        } else if field & 0x08 != 0 {
            0
        } else {
            cin
        };
        Ok(match field & 0x07 {
            1 => cin,
            2 => -cin,
            3 => 1 + cin,
            4 => 1 - cin,
            _ => return Err(UNEXPLOITABLE_OPTIONS),
        })
    }

    /// `[Z] ± (product + carry) mod 2^(8·len)` with the flags, for Smult,
    /// Fmult and Square: the operation from the multiplier option.
    fn accumulate(&mut self, product: &N, z: Option<u16>, len: usize) -> core::result::Result<N, Fail> {
        let carry = self.carry_operand()?;
        let wrap = N(core::iter::repeat_n(0u32, len / 4).chain(core::iter::once(1)).collect());
        let mut term = product.clone();
        let mut negative = false;
        if carry > 0 {
            term = term.add(&N::from_u64(carry as u64));
        } else if carry < 0 {
            if term.is_zero() {
                negative = true;
                term = N::from_u64(1);
            } else {
                term = term.sub(&N::from_u64(1));
            }
        }
        let op = self.option & 3;
        let (value, overflow) = match (op, z) {
            (1, _) => {
                if negative {
                    (wrap.sub(&term), true)
                } else {
                    let (q, r) = term.divrem(&wrap);
                    (r, !q.is_zero())
                }
            }
            (2, Some(zb)) => {
                let zv = self.get(zb, len)?;
                let s = if negative {
                    zv.add(&wrap).sub(&term)
                } else {
                    zv.add(&term)
                };
                let (q, r) = s.divrem(&wrap);
                (r, if negative { q.is_zero() } else { !q.is_zero() })
            }
            (3, Some(zb)) => {
                let zv = self.get(zb, len)?;
                if negative {
                    let (q, r) = zv.add(&term).divrem(&wrap);
                    (r, !q.is_zero())
                } else if zv.cmp(&term) == core::cmp::Ordering::Less {
                    (zv.add(&wrap).sub(&term.rem(&wrap)).rem(&wrap), true)
                } else {
                    (zv.sub(&term), false)
                }
            }
            _ => return Err(UNEXPLOITABLE_OPTIONS),
        };
        self.flags(overflow, value.is_zero());
        Ok(value)
    }

    /// The reduction option of a multiplication: the modulus, or none.
    fn reduction(&mut self, mod_at: u32, len_at: u32) -> core::result::Result<Option<(u16, usize, N)>, Fail> {
        if self.option & 0x0f00 == 0 {
            return Ok(None);
        }
        let nb = self.u16_at(mod_at);
        let nlen = Self::length(self.u16_at(len_at), 12)?;
        let n = self.get(nb, nlen + 4)?;
        if n.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        Ok(Some((nb, nlen, n)))
    }

    /// Smult: with a reduction the result goes to X and R is left holding
    /// the unreduced value (§43.3.4.7.4, notes 2 and 3).
    fn smult(&mut self) -> core::result::Result<u16, Fail> {
        let (x, rlen_raw, z, r) = (self.u16_at(6), self.u16_at(8), self.u16_at(10), self.u16_at(12));
        let xlen = Self::length(self.u16_at(14), 4)?;
        let rlen = Self::length(rlen_raw, 4)?;
        let mul = N::from_u64(u64::from(self.u32_at(16)));
        let product = self.get(x, xlen)?.mul(&mul);
        let value = self.accumulate(&product, Some(z), rlen)?;
        self.put(r, rlen, &value)?;
        if let Some((_, nlen, n)) = self.reduction(0, 4)? {
            self.put(x, nlen + 4, &value.rem(&n))?;
        }
        Ok(OK)
    }

    fn fmult(&mut self) -> core::result::Result<u16, Fail> {
        let (x, y, z, r) = (self.u16_at(6), self.u16_at(8), self.u16_at(10), self.u16_at(12));
        let xlen = Self::length(self.u16_at(14), 4)?;
        let ylen = Self::length(self.u16_at(16), 4)?;
        let product = self.get(x, xlen)?.mul(&self.get(y, ylen)?);
        let value = self.accumulate(&product, Some(z), xlen + ylen)?;
        match self.reduction(0, 4)? {
            Some((_, nlen, n)) => self.put(x, nlen + 4, &value.rem(&n))?,
            None => self.put(r, xlen + ylen, &value)?,
        }
        Ok(OK)
    }

    fn square(&mut self) -> core::result::Result<u16, Fail> {
        let (x, z, r) = (self.u16_at(6), self.u16_at(10), self.u16_at(12));
        let xlen = Self::length(self.u16_at(16), 4)?;
        let xv = self.get(x, xlen)?;
        let value = self.accumulate(&xv.mul(&xv), Some(z), 2 * xlen)?;
        match self.reduction(0, 4)? {
            Some((_, nlen, n)) => self.put(x, nlen + 4, &value.rem(&n))?,
            None => self.put(r, 2 * xlen, &value)?,
        }
        Ok(OK)
    }

    fn div(&mut self) -> core::result::Result<u16, Fail> {
        let (m, mlen_raw, r, quo, num) = (
            self.u16_at(0),
            self.u16_at(4),
            self.u16_at(6),
            self.u16_at(10),
            self.u16_at(12),
        );
        let mlen = Self::length(mlen_raw, 4)?;
        let nlen = Self::length(self.u16_at(18), 4)?;
        if nlen < mlen {
            return Err(WRONG_LENGTH);
        }
        let d = self.get(m, mlen)?;
        if d.is_zero() {
            return Err(DIVISION_BY_ZERO);
        }
        let (q, rem) = self.get(num, nlen)?.divrem(&d);
        if quo != 0 {
            self.put(quo, nlen - mlen + 4, &q)?;
        }
        self.put(r, mlen, &rem)?;
        Ok(OK)
    }

    fn gcd(&mut self) -> core::result::Result<u16, Fail> {
        let (x, y, a, z) = (self.u16_at(6), self.u16_at(8), self.u16_at(10), self.u16_at(12));
        let len = Self::length(self.u16_at(14), 4)?;
        let (xv, yv) = (self.get(x, len)?, self.get(y, len)?);
        if yv.is_zero() {
            return Err(DIVISION_BY_ZERO);
        }
        let (g, inv) = xv.rem(&yv).gcd_inv(&yv);
        self.put(z, len + 4, &g)?;
        self.put(a, len, &inv)?;
        Ok(OK)
    }

    fn redmod(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, cns, nlen_raw, r, x) = (
            self.u16_at(0),
            self.u16_at(2),
            self.u16_at(4),
            self.u16_at(6),
            self.u16_at(12),
        );
        let nlen = Self::length(nlen_raw, 12)?;
        let n = self.get(nb, nlen + 4)?;
        if n.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        match self.option & 0x0f00 {
            0x0100 => {
                // The model's constant: ⌊2^(8·(2L+8)) / N⌋, see the docs.
                let mut big = vec![0u32; (2 * nlen + 8) / 4];
                big.push(1);
                let c = N(big).divrem(&n).0;
                self.put(cns, nlen + 12, &c)?;
            }
            0x0200 => {
                let v = self.get(x, 2 * nlen + 8)?.rem(&n);
                self.put(r, nlen + 4, &v)?;
            }
            0x0400 => {
                let v = self.get(x, nlen + 4)?.rem(&n);
                self.put(r, nlen + 4, &v)?;
            }
            _ => return Err(UNEXPLOITABLE_OPTIONS),
        }
        Ok(OK)
    }

    /// The exponent area at `at`, `len` bytes, unmasked with `u1Blinding`:
    /// an 8-bit mask over every byte, the spill word included (§43.3.5.2.4,
    /// note 5). The area starts with that spill word, the exponent itself
    /// following it (note 2).
    fn exponent(&mut self, at: u32, len: usize) -> core::result::Result<Vec<u8>, Fail> {
        if !at.is_multiple_of(4) {
            return Err(BAD_ALIGNMENT);
        }
        let mut e = vec![0u8; len];
        if !self.read_at(at, &mut e) {
            return Err(NOT_IN_CRAM);
        }
        let mut mask = [0u8; 1];
        self.read_at(self.block + 16 + 16, &mut mask);
        e.iter_mut().for_each(|b| *b ^= mask[0]);
        Ok(e)
    }

    fn expmod(&mut self) -> core::result::Result<u16, Fail> {
        let (x, nb) = (self.u16_at(0), self.u16_at(2));
        let exp_at = self.u32_at(8);
        let nlen = Self::length(self.u16_at(12), 12)?;
        let elen = Self::length(self.u16_at(14), 4)?;
        if self.option & 0x05 == 0 || self.option & 0x05 == 0x05 {
            return Err(UNEXPLOITABLE_OPTIONS);
        }
        let n = self.get(nb, nlen + 4)?;
        if n.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        let e = self.exponent(exp_at, elen + 4)?;
        let v = self.get(x, nlen + 4)?.powmod(&N::from_le(&e[4..]), &n);
        self.put(x, nlen + 4, &v)?;
        Ok(OK)
    }

    // -- ECC ---------------------------------------------------------------

    fn point(&self, at: u16, len: usize) -> core::result::Result<Jac, Fail> {
        Ok(Jac {
            x: self.get(at, len + 4)?,
            y: self.get(at + (len + 4) as u16, len + 4)?,
            z: self.get(at + 2 * (len + 4) as u16, len + 4)?,
        })
    }

    fn put_point(&mut self, at: u16, len: usize, pt: &Jac) -> core::result::Result<(), Fail> {
        self.put(at, len + 4, &pt.x)?;
        self.put(at + (len + 4) as u16, len + 4, &pt.y)?;
        self.put(at + 2 * (len + 4) as u16, len + 4, &pt.z)
    }

    fn curve(&self, nb: u16, len: usize, a: Option<u16>) -> core::result::Result<Curve, Fail> {
        let p = self.get(nb, len + 4)?;
        if p.cmp(&N::from_u64(3)) != core::cmp::Ordering::Greater {
            return Err(MALFORMED_MODULUS);
        }
        let a = match a {
            Some(at) => self.get(at, len + 4)?.rem(&p),
            None => N::zero(),
        };
        Ok(Curve { p, a })
    }

    fn reduce_point(c: &Curve, pt: Jac) -> Jac {
        Jac {
            x: pt.x.rem(&c.p),
            y: pt.y.rem(&c.p),
            z: pt.z.rem(&c.p),
        }
    }

    fn ecc_add(&mut self) -> core::result::Result<u16, Fail> {
        let (a, b, nb) = (self.u16_at(0), self.u16_at(2), self.u16_at(4));
        let len = Self::length(self.u16_at(8), 12)?;
        let c = self.curve(nb, len, None)?;
        let (pa, pb) = (
            Self::reduce_point(&c, self.point(a, len)?),
            Self::reduce_point(&c, self.point(b, len)?),
        );
        // The doubling case needs `a`, which addition is not given: the
        // data sheet says this service is not for adding a point to itself.
        let out = c.normal(&c.add(&pa, &pb));
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn ecc_addsub(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, a, b) = (self.u16_at(0), self.u16_at(4), self.u16_at(6), self.u16_at(8));
        let len = Self::length(len_raw, 12)?;
        let op = self.u16_at(14);
        let c = self.curve(nb, len, None)?;
        let pa = Self::reduce_point(&c, self.point(a, len)?);
        let mut pb = Self::reduce_point(&c, self.point(b, len)?);
        match op {
            0x0000 => {}
            0x0010 => pb = c.neg(&pb),
            _ => return Err(UNEXPLOITABLE_OPTIONS),
        }
        let out = c.normal(&c.add(&pa, &pb));
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn ecc_dbl(&mut self) -> core::result::Result<u16, Fail> {
        let (a, nb, ab) = (self.u16_at(0), self.u16_at(2), self.u16_at(6));
        let len = Self::length(self.u16_at(10), 12)?;
        let c = self.curve(nb, len, Some(ab))?;
        let pa = Self::reduce_point(&c, self.point(a, len)?);
        let out = c.normal(&c.dbl(&pa));
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn ecc_mul(&mut self) -> core::result::Result<u16, Fail> {
        let (a, nb, kb, ab) = (self.u16_at(0), self.u16_at(2), self.u16_at(6), self.u16_at(8));
        let len = Self::length(self.u16_at(12), 12)?;
        let klen = Self::length(self.u16_at(14), 4)?;
        let c = self.curve(nb, len, Some(ab))?;
        let k = self.get(kb, klen + 4)?;
        let pa = Self::reduce_point(&c, self.point(a, len)?);
        let out = c.normal(&c.mul(&k, &pa));
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn conv_to_affine(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, a) = (self.u16_at(0), self.u16_at(4), self.u16_at(6));
        let len = Self::length(len_raw, 12)?;
        let c = self.curve(nb, len, None)?;
        let pa = Self::reduce_point(&c, self.point(a, len)?);
        if pa.z.is_zero() {
            return Ok(POINT_AT_INFINITY);
        }
        let out = c.normal(&pa);
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn conv_to_projective(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, a) = (self.u16_at(0), self.u16_at(4), self.u16_at(6));
        let len = Self::length(len_raw, 12)?;
        let c = self.curve(nb, len, None)?;
        let pa = self.point(a, len)?;
        let out = Jac {
            x: pa.x.rem(&c.p),
            y: pa.y.rem(&c.p),
            z: N::from_u64(1),
        };
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn randomise(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, a, rb) = (self.u16_at(0), self.u16_at(4), self.u16_at(6), self.u16_at(8));
        let len = Self::length(len_raw, 12)?;
        let c = self.curve(nb, len, None)?;
        let p = &c.p;
        let l = self.get(rb, len + 4)?.rem(p);
        if l.is_zero() {
            return Err(UNEXPLOITABLE_OPTIONS);
        }
        let pa = Self::reduce_point(&c, self.point(a, len)?);
        let l2 = l.mulmod(&l, p);
        let out = Jac {
            x: pa.x.mulmod(&l2, p),
            y: pa.y.mulmod(&l2.mulmod(&l, p), p),
            z: pa.z.mulmod(&l, p),
        };
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn on_curve(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, ab, bb, pt) = (
            self.u16_at(0),
            self.u16_at(4),
            self.u16_at(6),
            self.u16_at(8),
            self.u16_at(10),
        );
        let len = Self::length(len_raw, 12)?;
        let c = self.curve(nb, len, Some(ab))?;
        let b = self.get(bb, len + 4)?.rem(&c.p);
        let pa = Self::reduce_point(&c, self.point(pt, len)?);
        let Some((x, y)) = c.affine(&pa) else {
            return Ok(POINT_AT_INFINITY);
        };
        let p = &c.p;
        let lhs = y.mulmod(&y, p);
        let rhs = x
            .mulmod(&x, p)
            .mulmod(&x, p)
            .addmod(&c.a.mulmod(&x, p), p)
            .addmod(&b, p);
        Ok(if lhs == rhs { OK } else { NOT_ON_CURVE })
    }

    /// FIPS 186 verification: `true` if `(r, s)` signs `e`.
    fn ecdsa_verify(c: &Curve, g: &Jac, q: &Jac, n: &N, e: &N, r: &N, s: &N) -> bool {
        let one = N::from_u64(1);
        let in_range = |v: &N| v.cmp(&one) != core::cmp::Ordering::Less && v.cmp(n) == core::cmp::Ordering::Less;
        if !in_range(r) || !in_range(s) {
            return false;
        }
        let Some(w) = s.invmod(n) else { return false };
        let u1 = e.rem(n).mulmod(&w, n);
        let u2 = r.mulmod(&w, n);
        let x = c.add(&c.mul(&u1, g), &c.mul(&u2, q));
        match c.affine(&x) {
            Some((xx, _)) => xx.rem(n) == *r,
            None => false,
        }
    }

    fn dsa_verify(&mut self) -> core::result::Result<u16, Fail> {
        let (ga, ob, nb, _cns, qb, sig, ab, hb) = (
            self.u16_at(0),
            self.u16_at(2),
            self.u16_at(4),
            self.u16_at(6),
            self.u16_at(8),
            self.u16_at(10),
            self.u16_at(12),
            self.u16_at(14),
        );
        let len = Self::length(self.u16_at(18), 12)?;
        let slen = Self::length(self.u16_at(20), 4)?;
        let c = self.curve(nb, len, Some(ab))?;
        let n = self.get(ob, slen + 4)?;
        if n.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        let g = Self::reduce_point(&c, self.point(ga, len)?);
        let q = Self::reduce_point(&c, self.point(qb, len)?);
        let r = self.get(sig, slen + 4)?;
        let s = self.get(sig + (slen + 4) as u16, slen + 4)?;
        let e = self.get(hb, slen + 4)?;
        Ok(if Self::ecdsa_verify(&c, &g, &q, &n, &e, &r, &s) {
            OK
        } else {
            WRONG_SIGNATURE
        })
    }

    /// QuickVerify takes 32-bit pointers: modulus with `Cns` behind it, the
    /// generator, the public key, the signature, the order, `a` with the
    /// workspace behind it, and the hash.
    fn dsa_quick_verify(&mut self) -> core::result::Result<u16, Fail> {
        let ptrs: Vec<u32> = (0..7).map(|i| self.u32_at(4 * i)).collect();
        let len = Self::length(self.u16_at(28), 12)?;
        let slen = Self::length(self.u16_at(30), 4)?;
        let nu1 = |addr: u32| -> core::result::Result<u16, Fail> {
            if addr & 0xffff_0000 != NU1_HIGH {
                return Err(NOT_IN_CRAM);
            }
            Ok(addr as u16)
        };
        let (mb, ga, qb, sig, ob, ab, hb) = (
            nu1(ptrs[0])?,
            nu1(ptrs[1])?,
            nu1(ptrs[2])?,
            nu1(ptrs[3])?,
            nu1(ptrs[4])?,
            nu1(ptrs[5])?,
            nu1(ptrs[6])?,
        );
        let c = self.curve(mb, len, Some(ab))?;
        let n = self.get(ob, slen + 4)?;
        if n.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        let g = Self::reduce_point(&c, self.point(ga, len)?);
        let q = Self::reduce_point(&c, self.point(qb, len)?);
        let r = self.get(sig, slen + 4)?;
        let s = self.get(sig + (slen + 4) as u16, slen + 4)?;
        let e = self.get(hb, slen + 4)?;
        Ok(if Self::ecdsa_verify(&c, &g, &q, &n, &e, &r, &s) {
            OK
        } else {
            WRONG_SIGNATURE
        })
    }

    fn dsa_generate(&mut self) -> core::result::Result<u16, Fail> {
        let (ga, ob, nb, _cns, db, kb, ab, hb) = (
            self.u16_at(0),
            self.u16_at(2),
            self.u16_at(4),
            self.u16_at(6),
            self.u16_at(8),
            self.u16_at(10),
            self.u16_at(12),
            self.u16_at(14),
        );
        let len = Self::length(self.u16_at(18), 12)?;
        let slen = Self::length(self.u16_at(20), 4)?;
        let c = self.curve(nb, len, Some(ab))?;
        let n = self.get(ob, slen + 4)?;
        if n.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        let k = self.get(kb, slen + 4)?;
        let one = N::from_u64(1);
        if k.cmp(&one) == core::cmp::Ordering::Less || k.cmp(&n) != core::cmp::Ordering::Less {
            return Ok(WRONG_SELECT_NUMBER);
        }
        let g = Self::reduce_point(&c, self.point(ga, len)?);
        let Some((x, _)) = c.affine(&c.mul(&k, &g)) else {
            return Ok(WRONG_SELECT_NUMBER);
        };
        let r = x.rem(&n);
        if r.is_zero() {
            return Ok(WRONG_SELECT_NUMBER);
        }
        let d = self.get(db, slen + 4)?;
        let e = self.get(hb, slen + 4)?;
        let Some(kinv) = k.invmod(&n) else {
            return Ok(WRONG_SELECT_NUMBER);
        };
        let s = kinv.mulmod(&e.rem(&n).addmod(&d.mulmod(&r, &n), &n), &n);
        if s.is_zero() {
            return Ok(WRONG_SELECT_NUMBER);
        }
        // (R, S, 0) at the place of A.
        self.put(ga, slen + 4, &r)?;
        self.put(ga + (slen + 4) as u16, slen + 4, &s)?;
        self.put(ga + 2 * (slen + 4) as u16, len + 4, &N::zero())?;
        Ok(OK)
    }
}

impl Pukcc {
    /// Run the service the block at `block` names, called through jump-table
    /// offset `entry`.
    fn run(&self, ctx: &mut Ctx<'_>, entry: u32, block: u32) {
        let mut cram = core::mem::take(&mut self.state.lock().cram);
        let mut call = Call {
            ctx,
            cram: &mut cram,
            block,
            option: 0,
            specific: 0,
        };
        let mut head = [0u8; 16];
        // A block the bus cannot reach gets no answer: there is nowhere to
        // put one.
        if call.read_at(block, &mut head) {
            call.option = u16::from_le_bytes([head[2], head[3]]);
            call.specific = u32::from_le_bytes([head[4], head[5], head[6], head[7]]);
            let code = head[0];
            let known = SERVICES.iter().find(|(_, s)| s.0 == code);
            let outcome = match known {
                None => Err(UNKNOWN_SERVICE),
                Some((_, s)) if u32::from(s.1) != entry => Err(WRONG_SERVICE),
                Some((name, _)) => match *name {
                    "SelfTest" => call.self_test(),
                    "ClearFlags" => {
                        call.specific &= !(CARRY_IN | CARRY_OUT | ZERO | VIOLATION);
                        Ok(OK)
                    }
                    "Swap" => call.swap(),
                    "Fill" => call.fill(),
                    "FastCopy" => call.copy(),
                    "CondCopy" => call.cond_copy(),
                    "Comp" => call.comp(),
                    "Smult" => call.smult(),
                    "Fmult" => call.fmult(),
                    "Square" => call.square(),
                    "Div" => call.div(),
                    "GCD" => call.gcd(),
                    "RedMod" => call.redmod(),
                    "ExpMod" => call.expmod(),
                    "ZpEccAddFast" => call.ecc_add(),
                    "ZpEccAddSubFast" => call.ecc_addsub(),
                    "ZpEccDblFast" => call.ecc_dbl(),
                    "ZpEccMulFast" => call.ecc_mul(),
                    "ZpEcConvProjToAffine" => call.conv_to_affine(),
                    "ZpEcConvAffineToProjective" => call.conv_to_projective(),
                    "ZpEcRandomiseCoordinate" => call.randomise(),
                    "ZpEcPointIsOnCurve" => call.on_curve(),
                    "ZpEcDsaGenerateFast" => call.dsa_generate(),
                    "ZpEcDsaVerifyFast" => call.dsa_verify(),
                    "ZpEcDsaQuickVerify" => call.dsa_quick_verify(),
                    _ => Err(UNKNOWN_SERVICE),
                },
            };
            let status = outcome.unwrap_or_else(|fail| fail);
            let mut tail = [0u8; 6];
            tail[0..4].copy_from_slice(&call.specific.to_le_bytes());
            tail[4..6].copy_from_slice(&status.to_le_bytes());
            call.write_at(block + 4, &tail);
        }
        self.state.lock().cram = cram;
    }
}

impl Peripheral for Pukcc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        match offset {
            // CLRRAM_BUSY: the Crypto RAM is cleared the moment it is asked.
            PUKCCSR => 0,
            ENTRY => self.state.lock().entry,
            _ => 0,
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        if mask != u32::MAX {
            return;
        }
        match offset {
            ENTRY => self.state.lock().entry = value & 0xfc,
            PARAM => {
                let entry = self.state.lock().entry;
                self.run(ctx, entry, value);
            }
            _ => {}
        }
    }

    fn irq(&self) -> u32 {
        0
    }

    fn steady(&self, offset: u32) -> bool {
        offset == PUKCCSR
    }

    fn windows(&self) -> &[(&'static str, u64)] {
        &[("rom", ROM_BYTES), ("cram", CRAM_BYTES as u64)]
    }

    fn window_read(&self, _ctx: &mut Ctx<'_>, window: usize, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let at = offset as usize;
        let word = |b: &[u8]| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        match window {
            0 if at + 4 <= ROM_BYTES as usize => word(&rom()),
            1 if at + 4 <= CRAM_BYTES => word(&self.state.lock().cram),
            _ => 0,
        }
    }

    fn window_write(&self, _ctx: &mut Ctx<'_>, window: usize, offset: u32, value: u32, mask: u32) {
        let at = offset as usize;
        if window != 1 || at + 4 > CRAM_BYTES {
            return;
        }
        let mut s = self.state.lock();
        for (i, b) in value.to_le_bytes().iter().enumerate() {
            if mask >> (8 * i) & 0xff != 0 {
                s.cram[at + i] = *b;
            }
        }
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::fresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        w.write_u32(s.entry)?;
        w.write_bytes(&s.cram)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh();
        s.entry = r.read_u32()? & 0xfc;
        let cram = r.read_bytes()?;
        if cram.len() == CRAM_BYTES {
            s.cram.copy_from_slice(cram);
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.pukcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x PUKCC: the PUKCL's services (GF(p) arithmetic, ECC, ECDSA) behind a stub ROM of our own",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Pukcc>> {
    periph::build(props, |_, _| {
        Ok(Pukcc {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[])
        .region("rom")
        .region("cram")
);

#[cfg(test)]
mod tests;
