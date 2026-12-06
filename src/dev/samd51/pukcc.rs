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
//!   P-256 signatures through this model (`tests/bitbox02_boot.rs`).
//! * Test vectors: RFC 6979 §A.2 (P-256, K-163 and B-163 signatures), FIPS
//!   186-4 §D.1 (the curves), FIPS 186-2 Appendix 5 (the `G` function), and
//!   HAC §4.2.3 for Miller–Rabin.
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
//! the zero padding words §43.3.3.4 asks for; a GF(2ⁿ) polynomial is the
//! same string read as coefficients (§43.3.3.3). Every result is exact:
//! where the library's fast reduction may return a value congruent to the
//! true one plus a small multiple of the modulus, this returns the reduced
//! value, which is one of the values the data sheet allows. GF(p) points are
//! Jacobian (`X/Z²`, `Y/Z³`, §43.3.6.1) and GF(2ⁿ) points López–Dahab
//! (`X/Z`, `Y/Z²`, §43.3.7.1.2); a point the model *computes* comes back with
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
//! | CRT | `X^D mod P·Q` from EP, EQ and the caller's `Rval = P⁻¹ mod Q`, by Garner's recombination (§43.3.5.4) |
//! | PrimeGen | Miller–Rabin with `u1MillerRabinIterations` bases (at least one); generation tries the odd numbers from N up to `N + u2MaxIncrement` |
//! | Rng | `PUKCL_RNG_GET`: bytes from the model's stream (below); `PUKCL_RNG_X931_GET`: FIPS 186-2 Change Notice 1's generator, below |
//! | ZpEccAddFast, ZpEccAddSubFast, ZpEccDblFast, ZpEccMulFast, ZpEccQuickDualMulFast | over y² = x³ + ax + b mod p, for any p and a; QuickDualMul's `K1·A + K2·B` goes to `pu1AWorkBase + u2ModLength + 4` (Table 43-74, Figure 43-10) |
//! | ZpEcConvProjToAffine, ZpEcConvAffineToProjective, ZpEcRandomiseCoordinate, ZpEcPointIsOnCurve | randomising multiplies by the given λ: (λ²X, λ³Y, λZ) |
//! | ZpEcDsaGenerateFast, ZpEcDsaVerifyFast, ZpEcDsaQuickVerify | FIPS 186 ECDSA with the caller's hash and k |
//! | GF2NEccAddFast, GF2NEccDblFast, GF2NEccMulFast | over y² + xy = x³ + ax² + b mod `P[X]`, affine underneath |
//! | GF2NEcConvProjToAffine, GF2NEcConvAffineToProjective, GF2NEcRandomiseCoordinate, GF2NEcPointIsOnCurve | randomising gives (λX, λ²Y, λZ) |
//! | GF2NEcDsaGenerateFast, GF2NEcDsaVerifyFast | FIPS 186 ECDSA; R and S come back at the place of A, `u2ModLength + 4` bytes each (§43.3.7.9) |
//!
//! With `Specific.Gf2n` set, Smult, Fmult, Square, Comp, Div, GCD and RedMod
//! work on polynomials: sums are XORs, products carry-less, and reductions
//! polynomial. The data sheet does not say what the carry options mean
//! there; the model adds the carry operand's parity (so `CarryIn`, `1 +
//! CarryIn` and the rest each come down to 0 or 1) and never sets
//! `CarryOut`. Comp orders polynomials as bit strings.
//!
//! # What the sources leave to the model
//!
//! * `Cns`, the "setup constant" the fast reduction uses, is not defined by
//!   the data sheet beyond its length; the model writes ⌊2^(8·(2L+8)) / N⌋
//!   (over GF(2ⁿ), the polynomial quotient) truncated to its
//!   `u2ModLength + 12` bytes, and no service here reads it.
//! * The randomness `Rng`'s hardware option returns and `PrimeGen` draws its
//!   bases from is a [`Stream`] derived from the board's `seed` and this
//!   object's path, as the TRNG's is (a reset rewinds it, a snapshot carries
//!   it): the library reads the TRNG, but the TRNG block holds one word per
//!   84 cycles, and a service takes no time.
//! * The X9.31 generator follows FIPS 186-2 Change Notice 1, Algorithm 1:
//!   two rounds of `XVAL = XKEY + XSEED[i]`, `wᵢ = G(t, XVAL)`,
//!   `XKEY = 1 + XKEY + wᵢ` (mod 2^b, b = 8·`u2XKeyLength`), then
//!   `x = (w₀ ‖ w₁) mod Q`, written to R and over XSeed's first 20 bytes. The
//!   data sheet calls it the X9.31 form and says equal seeds give FIPS
//!   186-2's; `u2X9_31Rounds`, which neither source explains, is taken as the
//!   number of outputs to run (at least one), the last returned.
//! * CRT's `u1Blinding` is an 8-bit mask, as the header's field and
//!   ExpMod's description have it; the CRT section of the data sheet calls
//!   it 32-bit.
//!
//! The parameter checks are the alignment, length and Crypto-RAM-placement
//! ones; overlaps between areas are not refused. Computation takes no time.

use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::icm::compress1;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral};
use crate::machine::validate::PropSchema;

mod gf2;

const CLASS_NAME: &str = "samd51.pukcc";
const STATE_VERSION: u32 = 2;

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
const NUMBER_IS_NOT_PRIME: u16 = 0x4001;
const NUMBER_IS_PRIME: u16 = 0x4002;

// `Specific` flag bits.
const CARRY_IN: u32 = 1 << 0;
const CARRY_OUT: u32 = 1 << 1;
const ZERO: u32 = 1 << 2;
const GF2N: u32 = 1 << 3;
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
    /// What `Rng` and `PrimeGen` draw from in place of the TRNG.
    stream: Stream,
}

impl State {
    fn fresh(stream: Stream) -> State {
        State {
            cram: vec![0; CRAM_BYTES],
            entry: 0,
            stream,
        }
    }
}

/// A SAM D5x PUKCC with the PUKCL as a behavioural model.
#[derive(Debug)]
pub struct Pukcc {
    seed: u64,
    state: Mutex<State>,
}

/// A failed parameter check, as the status it answers.
type Fail = u16;

/// One service call under way: the block's address, its header and the
/// Crypto RAM, with the reads and writes the services make.
struct Call<'a, 'b> {
    ctx: &'a mut Ctx<'b>,
    cram: &'a mut Vec<u8>,
    stream: &'a mut Stream,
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
        let cin = N::from_u64(u64::from(self.specific & CARRY_IN));
        let xv = self.get(x, xlen)?;
        // Over GF(2ⁿ) the carry is added as a polynomial; the order the
        // flags report is still that of the bit strings, which agrees with
        // comparing degrees (§43.3.7.1.1) whenever the degrees differ.
        let xv = if self.gf2n() { gf2::add(&xv, &cin) } else { xv.add(&cin) };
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
        if self.gf2n() {
            // Over GF(2ⁿ) every sum is an XOR, so the carry operand is the
            // GF(2) sum of its terms — its parity — and nothing carries out.
            let term = gf2::add(product, &N::from_u64(u64::from(carry & 1 != 0)));
            let value = match (self.option & 3, z) {
                (1, _) => term,
                (2 | 3, Some(zb)) => gf2::add(&self.get(zb, len)?, &term),
                _ => return Err(UNEXPLOITABLE_OPTIONS),
            };
            let value = N::from_le(&value.to_le(len));
            self.flags(false, value.is_zero());
            return Ok(value);
        }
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

    fn gf2n(&self) -> bool {
        self.specific & GF2N != 0
    }

    /// `a · b` in the field `Specific.Gf2n` picks.
    fn product(&self, a: &N, b: &N) -> N {
        if self.gf2n() { gf2::mul(a, b) } else { a.mul(b) }
    }

    /// `v mod n` in the field `Specific.Gf2n` picks.
    fn modulo(&self, v: &N, n: &N) -> N {
        if self.gf2n() { gf2::rem(v, n) } else { v.rem(n) }
    }

    /// Smult: with a reduction the result goes to X and R is left holding
    /// the unreduced value (§43.3.4.7.4, notes 2 and 3).
    fn smult(&mut self) -> core::result::Result<u16, Fail> {
        let (x, rlen_raw, z, r) = (self.u16_at(6), self.u16_at(8), self.u16_at(10), self.u16_at(12));
        let xlen = Self::length(self.u16_at(14), 4)?;
        let rlen = Self::length(rlen_raw, 4)?;
        let mul = N::from_u64(u64::from(self.u32_at(16)));
        let product = self.product(&self.get(x, xlen)?, &mul);
        let value = self.accumulate(&product, Some(z), rlen)?;
        self.put(r, rlen, &value)?;
        if let Some((_, nlen, n)) = self.reduction(0, 4)? {
            self.put(x, nlen + 4, &self.modulo(&value, &n))?;
        }
        Ok(OK)
    }

    fn fmult(&mut self) -> core::result::Result<u16, Fail> {
        let (x, y, z, r) = (self.u16_at(6), self.u16_at(8), self.u16_at(10), self.u16_at(12));
        let xlen = Self::length(self.u16_at(14), 4)?;
        let ylen = Self::length(self.u16_at(16), 4)?;
        let product = self.product(&self.get(x, xlen)?, &self.get(y, ylen)?);
        let value = self.accumulate(&product, Some(z), xlen + ylen)?;
        match self.reduction(0, 4)? {
            Some((_, nlen, n)) => self.put(x, nlen + 4, &self.modulo(&value, &n))?,
            None => self.put(r, xlen + ylen, &value)?,
        }
        Ok(OK)
    }

    fn square(&mut self) -> core::result::Result<u16, Fail> {
        let (x, z, r) = (self.u16_at(6), self.u16_at(10), self.u16_at(12));
        let xlen = Self::length(self.u16_at(16), 4)?;
        let xv = self.get(x, xlen)?;
        let value = self.accumulate(&self.product(&xv, &xv), Some(z), 2 * xlen)?;
        match self.reduction(0, 4)? {
            Some((_, nlen, n)) => self.put(x, nlen + 4, &self.modulo(&value, &n))?,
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
        let numv = self.get(num, nlen)?;
        let (q, rem) = if self.gf2n() { gf2::divrem(&numv, &d) } else { numv.divrem(&d) };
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
        let (g, inv) = if self.gf2n() {
            gf2::gcd_inv(&xv, &yv)
        } else {
            xv.rem(&yv).gcd_inv(&yv)
        };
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
                let big = N(big);
                let c = if self.gf2n() { gf2::divrem(&big, &n).0 } else { big.divrem(&n).0 };
                self.put(cns, nlen + 12, &c)?;
            }
            0x0200 => {
                let v = self.modulo(&self.get(x, 2 * nlen + 8)?, &n);
                self.put(r, nlen + 4, &v)?;
            }
            0x0400 => {
                let v = self.modulo(&self.get(x, nlen + 4)?, &n);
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

    // -- GF(2ⁿ) curves (§43.3.7) --------------------------------------------

    /// The modulus polynomial `P[X]`, `len + 4` bytes at `nb`, which must
    /// have a degree of at least one.
    fn poly_modulus(&self, nb: u16, len: usize) -> core::result::Result<N, Fail> {
        let p = self.get(nb, len + 4)?;
        if p.bits() < 2 {
            return Err(MALFORMED_MODULUS);
        }
        Ok(p)
    }

    /// The curve: `P[X]` at `nb`, and `a` and `b` at the given places (a
    /// service that does not need one gets zero).
    fn bin_curve(&self, nb: u16, len: usize, a: Option<u16>, b: Option<u16>) -> core::result::Result<gf2::Bin, Fail> {
        let p = self.poly_modulus(nb, len)?;
        let get = |at: Option<u16>| -> core::result::Result<N, Fail> {
            Ok(match at {
                Some(at) => gf2::rem(&self.get(at, len + 4)?, &p),
                None => N::zero(),
            })
        };
        let (a, b) = (get(a)?, get(b)?);
        Ok(gf2::Bin { p, a, b })
    }

    /// The López–Dahab point at `at`, reduced, as `(X, Y, Z)`.
    fn ld_point(&self, c: &gf2::Bin, at: u16, len: usize) -> core::result::Result<(N, N, N), Fail> {
        let pt = self.point(at, len)?;
        Ok((gf2::rem(&pt.x, &c.p), gf2::rem(&pt.y, &c.p), gf2::rem(&pt.z, &c.p)))
    }

    fn bin_point(&self, c: &gf2::Bin, at: u16, len: usize) -> core::result::Result<gf2::Pt, Fail> {
        let (x, y, z) = self.ld_point(c, at, len)?;
        Ok(c.ld_to_affine(&x, &y, &z))
    }

    /// Write an affine point back as `(x, y, 1)`, or infinity as `(1, 1, 0)`.
    fn put_bin_point(&mut self, at: u16, len: usize, pt: &gf2::Pt) -> core::result::Result<(), Fail> {
        let one = N::from_u64(1);
        let out = match pt {
            Some((x, y)) => Jac {
                x: x.clone(),
                y: y.clone(),
                z: one,
            },
            None => Jac {
                x: one.clone(),
                y: one,
                z: N::zero(),
            },
        };
        self.put_point(at, len, &out)
    }

    fn gf2_add(&mut self) -> core::result::Result<u16, Fail> {
        let (a, b, nb, ab) = (self.u16_at(0), self.u16_at(2), self.u16_at(4), self.u16_at(12));
        let len = Self::length(self.u16_at(8), 12)?;
        let c = self.bin_curve(nb, len, Some(ab), None)?;
        let out = c.add(&self.bin_point(&c, a, len)?, &self.bin_point(&c, b, len)?);
        self.put_bin_point(a, len, &out)?;
        Ok(OK)
    }

    fn gf2_dbl(&mut self) -> core::result::Result<u16, Fail> {
        let (a, nb, ab) = (self.u16_at(0), self.u16_at(2), self.u16_at(6));
        let len = Self::length(self.u16_at(10), 12)?;
        let c = self.bin_curve(nb, len, Some(ab), Some(ab + (len + 4) as u16))?;
        let out = c.dbl(&self.bin_point(&c, a, len)?);
        self.put_bin_point(a, len, &out)?;
        Ok(OK)
    }

    fn gf2_mul(&mut self) -> core::result::Result<u16, Fail> {
        let (a, nb, kb, ab) = (self.u16_at(0), self.u16_at(2), self.u16_at(6), self.u16_at(8));
        let len = Self::length(self.u16_at(12), 12)?;
        let klen = Self::length(self.u16_at(14), 4)?;
        let c = self.bin_curve(nb, len, Some(ab), Some(ab + (len + 4) as u16))?;
        let k = self.get(kb, klen + 4)?;
        let out = c.mul(&k, &self.bin_point(&c, a, len)?);
        self.put_bin_point(a, len, &out)?;
        Ok(OK)
    }

    /// The two conversions and the randomisation share a layout: P at 0,
    /// its length at 4, the point at 6, the random number at 8.
    fn gf2_to_affine(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, a) = (self.u16_at(0), self.u16_at(4), self.u16_at(6));
        let len = Self::length(len_raw, 12)?;
        let c = self.bin_curve(nb, len, None, None)?;
        let pt = self.bin_point(&c, a, len)?;
        if pt.is_none() {
            return Ok(POINT_AT_INFINITY);
        }
        self.put_bin_point(a, len, &pt)?;
        Ok(OK)
    }

    fn gf2_to_projective(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, a) = (self.u16_at(0), self.u16_at(4), self.u16_at(6));
        let len = Self::length(len_raw, 12)?;
        let c = self.bin_curve(nb, len, None, None)?;
        let (x, y, _) = self.ld_point(&c, a, len)?;
        self.put_bin_point(a, len, &Some((x, y)))?;
        Ok(OK)
    }

    fn gf2_randomise(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, a, rb) = (self.u16_at(0), self.u16_at(4), self.u16_at(6), self.u16_at(8));
        let len = Self::length(len_raw, 12)?;
        let c = self.bin_curve(nb, len, None, None)?;
        let p = &c.p;
        let l = gf2::rem(&self.get(rb, len + 4)?, p);
        if l.is_zero() {
            return Err(UNEXPLOITABLE_OPTIONS);
        }
        let (x, y, z) = self.ld_point(&c, a, len)?;
        // (λX, λ²Y, λZ) stands for the same (X/Z, Y/Z²).
        let out = Jac {
            x: gf2::mulmod(&x, &l, p),
            y: gf2::mulmod(&y, &gf2::mulmod(&l, &l, p), p),
            z: gf2::mulmod(&z, &l, p),
        };
        self.put_point(a, len, &out)?;
        Ok(OK)
    }

    fn gf2_on_curve(&mut self) -> core::result::Result<u16, Fail> {
        let (nb, len_raw, ab, bb, pt) = (
            self.u16_at(0),
            self.u16_at(4),
            self.u16_at(6),
            self.u16_at(8),
            self.u16_at(10),
        );
        let len = Self::length(len_raw, 12)?;
        let c = self.bin_curve(nb, len, Some(ab), Some(bb))?;
        let Some((x, y)) = self.bin_point(&c, pt, len)? else {
            return Ok(POINT_AT_INFINITY);
        };
        Ok(if c.on_curve(&x, &y) { OK } else { NOT_ON_CURVE })
    }

    /// The ECDSA blocks over GF(2ⁿ): the generator at 0, its order at 2, P
    /// at 4, the key (private or public) at 8, k or the signature at 10, a
    /// and b at 12, the hash at 14, the lengths at 18 and 20.
    fn gf2_dsa_common(&mut self) -> core::result::Result<(gf2::Bin, gf2::Pt, N, usize, usize), Fail> {
        let (ga, ob, nb, ab) = (self.u16_at(0), self.u16_at(2), self.u16_at(4), self.u16_at(12));
        let len = Self::length(self.u16_at(18), 12)?;
        let slen = Self::length(self.u16_at(20), 4)?;
        let c = self.bin_curve(nb, len, Some(ab), Some(ab + (len + 4) as u16))?;
        let n = self.get(ob, slen + 4)?;
        if n.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        let g = self.bin_point(&c, ga, len)?;
        Ok((c, g, n, len, slen))
    }

    fn gf2_dsa_generate(&mut self) -> core::result::Result<u16, Fail> {
        let (ga, db, kb, hb) = (self.u16_at(0), self.u16_at(8), self.u16_at(10), self.u16_at(14));
        let (c, g, n, len, slen) = self.gf2_dsa_common()?;
        let k = self.get(kb, slen + 4)?;
        if k.is_zero() || k.cmp(&n) != core::cmp::Ordering::Less {
            return Ok(WRONG_SELECT_NUMBER);
        }
        // r is x(kG) read as an integer, modulo n (FIPS 186-4 §6.4).
        let Some((x, _)) = c.mul(&k, &g) else {
            return Ok(WRONG_SELECT_NUMBER);
        };
        let r = x.rem(&n);
        let Some(kinv) = k.invmod(&n) else {
            return Ok(WRONG_SELECT_NUMBER);
        };
        let (d, e) = (self.get(db, slen + 4)?, self.get(hb, slen + 4)?);
        let s = kinv.mulmod(&e.rem(&n).addmod(&d.mulmod(&r, &n), &n), &n);
        if r.is_zero() || s.is_zero() {
            return Ok(WRONG_SELECT_NUMBER);
        }
        // R and S at the place of A, each u2ModLength + 4 bytes
        // (§43.3.7.9).
        self.put(ga, len + 4, &r)?;
        self.put(ga + (len + 4) as u16, len + 4, &s)?;
        Ok(OK)
    }

    fn gf2_dsa_verify(&mut self) -> core::result::Result<u16, Fail> {
        let (qb, sig, hb) = (self.u16_at(8), self.u16_at(10), self.u16_at(14));
        let (c, g, n, len, slen) = self.gf2_dsa_common()?;
        let q = self.bin_point(&c, qb, len)?;
        let r = self.get(sig, slen + 4)?;
        let s = self.get(sig + (slen + 4) as u16, slen + 4)?;
        let e = self.get(hb, slen + 4)?;
        let one = N::from_u64(1);
        let in_range = |v: &N| v.cmp(&one) != core::cmp::Ordering::Less && v.cmp(&n) == core::cmp::Ordering::Less;
        let good = in_range(&r)
            && in_range(&s)
            && s.invmod(&n).is_some_and(|w| {
                let u1 = e.rem(&n).mulmod(&w, &n);
                let u2 = r.mulmod(&w, &n);
                c.add(&c.mul(&u1, &g), &c.mul(&u2, &q))
                    .is_some_and(|(x, _)| x.rem(&n) == r)
            });
        Ok(if good { OK } else { WRONG_SIGNATURE })
    }

    // -- CRT, PrimeGen, Rng, QuickDualMul ------------------------------------

    /// RSA with the Chinese remainder theorem (§43.3.5.4): P and Q at
    /// `nu1ModBase`, each `u2ModLength + 4`; EP and EQ at `pfu1ExpBase`,
    /// each behind a zero spill word; `Rval = P⁻¹ mod Q` at the start of
    /// `nu1PrecompBase`; X on `2·u2ModLength` bytes at `nu1XBase`, which
    /// receives the result (Figures 43-2 to 43-5). The result is Garner's
    /// recombination with the caller's `Rval`.
    fn crt(&mut self) -> core::result::Result<u16, Fail> {
        let (x, mb, pre) = (self.u16_at(0), self.u16_at(2), self.u16_at(4));
        let exp_at = self.u32_at(8);
        let len = Self::length(self.u16_at(12), 12)?;
        let elen = Self::length(self.u16_at(14), 4)?;
        if self.option & 0x05 == 0 || self.option & 0x05 == 0x05 {
            return Err(UNEXPLOITABLE_OPTIONS);
        }
        let p = self.get(mb, len + 4)?;
        let q = self.get(mb + (len + 4) as u16, len + 4)?;
        if p.is_zero() || q.is_zero() {
            return Err(MALFORMED_MODULUS);
        }
        let rval = self.get(pre, len)?;
        let e = self.exponent(exp_at, 2 * elen + 8)?;
        let (ep, eq) = (N::from_le(&e[4..4 + elen]), N::from_le(&e[elen + 8..]));
        let xv = self.get(x, 2 * len)?;
        let m1 = xv.powmod(&ep, &p);
        let m2 = xv.powmod(&eq, &q);
        let h = rval.mulmod(&m2.submod(&m1.rem(&q), &q), &q);
        let out = m1.add(&h.mul(&p));
        self.put(x, 2 * len + 8, &out)?;
        Ok(OK)
    }

    /// Miller–Rabin with `rounds` bases drawn from the stream (HAC §4.2.3,
    /// Algorithm 4.24).
    fn probably_prime(&mut self, n: &N, rounds: u8) -> bool {
        let two = N::from_u64(2);
        if n.cmp(&N::from_u64(4)) == core::cmp::Ordering::Less {
            return n.cmp(&two) != core::cmp::Ordering::Less;
        }
        if !n.bit(0) {
            return false;
        }
        let one = N::from_u64(1);
        let n1 = n.sub(&one);
        let s = (0..n1.bits()).find(|&i| n1.bit(i)).unwrap_or(0);
        let mut d = n1.clone();
        for _ in 0..s {
            d = d.divrem(&two).0;
        }
        let span = n.sub(&N::from_u64(3));
        let width = n.bits().div_ceil(8) + 8;
        for _ in 0..rounds.max(1) {
            let mut raw = vec![0u8; width];
            self.stream.fill(&mut raw);
            // A base in [2, n − 2].
            let a = N::from_le(&raw).rem(&span).add(&two);
            let mut y = a.powmod(&d, n);
            if y == one || y == n1 {
                continue;
            }
            let mut witness = true;
            for _ in 1..s {
                y = y.mulmod(&y, n);
                if y == n1 {
                    witness = false;
                    break;
                }
            }
            if witness {
                return false;
            }
        }
        true
    }

    /// PrimeGen (§43.3.5.3): test N, or search upwards from it for a
    /// probable prime — odd candidates only, stopping past `u2MaxIncrement`
    /// or past `u2NLength` bytes.
    fn prime_gen(&mut self) -> core::result::Result<u16, Fail> {
        let nb = self.u16_at(2);
        let len = Self::length(self.u16_at(12), 12)?;
        let mut rounds = [0u8; 1];
        self.read_at(self.block + 16 + 16, &mut rounds);
        let max_inc = N::from_u64(u64::from(self.u16_at(18)));
        if self.option & 0x05 == 0x05 {
            return Err(UNEXPLOITABLE_OPTIONS);
        }
        let seed = self.get(nb, len + 4)?;
        if self.option & 0x02 != 0 {
            return Ok(if self.probably_prime(&seed, rounds[0]) {
                NUMBER_IS_PRIME
            } else {
                NUMBER_IS_NOT_PRIME
            });
        }
        let mut cand = if seed.bit(0) { seed.clone() } else { seed.add(&N::from_u64(1)) };
        let limit = seed.add(&max_inc);
        while cand.cmp(&limit) != core::cmp::Ordering::Greater && cand.bits() <= 8 * len {
            if self.probably_prime(&cand, rounds[0]) {
                self.put(nb, len + 4, &cand)?;
                return Ok(NUMBER_IS_PRIME);
            }
            cand = cand.add(&N::from_u64(2));
        }
        Ok(NUMBER_IS_NOT_PRIME)
    }

    /// `G(t, c)` of FIPS 186-2 Appendix 3.3: one SHA-1 compression of `c`
    /// (big-endian on `b_bytes`, zero-padded to 512 bits) from `t`, the
    /// SHA-1 initial value; the 160-bit result as an integer.
    fn g_sha1(c: &N, b_bytes: usize) -> N {
        let mut block = [0u8; 64];
        for (dst, byte) in block.iter_mut().zip(c.to_le(b_bytes).iter().rev()) {
            *dst = *byte;
        }
        let mut h = [0x6745_2301, 0xefcd_ab89, 0x98ba_dcfe, 0x1032_5476, 0xc3d2_e1f0];
        compress1(&mut h, &block);
        let mut le: Vec<u8> = h.iter().flat_map(|w| w.to_be_bytes()).collect();
        le.reverse();
        N::from_le(&le)
    }

    /// Rng (§43.3.4.13): random words from the model's stream, or the
    /// deterministic generator — FIPS 186-2 Change Notice 1, Algorithm 1,
    /// with its two inner rounds taking `XSeed[0]` and `XSeed[1]` (equal
    /// seeds being FIPS 186-2's own form, as the data sheet says).
    fn rng(&mut self) -> core::result::Result<u16, Fail> {
        match self.option {
            0x02 => {
                let rb = self.u16_at(12);
                let len = Self::length(self.u16_at(14), 4)?;
                let mut out = vec![0u8; len];
                self.stream.fill(&mut out);
                self.put_bytes(rb, &out)?;
                Ok(OK)
            }
            0x04 => {
                let (xk, xs, w2, qb, rb) = (
                    self.u16_at(0),
                    self.u16_at(6),
                    self.u16_at(8),
                    self.u16_at(10),
                    self.u16_at(12),
                );
                let klen = self.u16_at(4);
                if !(20..=64).contains(&klen) || !klen.is_multiple_of(4) {
                    return Err(WRONG_LENGTH);
                }
                if !w2.is_multiple_of(256) {
                    return Err(BAD_ALIGNMENT);
                }
                let klen = usize::from(klen);
                let q = self.get(qb, 20)?;
                if q.is_zero() {
                    return Err(MALFORMED_MODULUS);
                }
                let mut xkey = self.get(xk, klen)?;
                let seeds = [self.get(xs, klen)?, self.get(xs + klen as u16, klen)?];
                let wrap = |v: N| N::from_le(&v.to_le(klen));
                let mut x = N::zero();
                for _ in 0..self.u16_at(16).max(1) {
                    let mut w = [N::zero(), N::zero()];
                    for (wi, seed) in w.iter_mut().zip(&seeds) {
                        *wi = Self::g_sha1(&wrap(xkey.add(seed)), klen);
                        xkey = wrap(xkey.add(wi).add(&N::from_u64(1)));
                    }
                    // x = (w₀ ‖ w₁) mod q.
                    let mut both = w[1].to_le(20);
                    both.extend(w[0].to_le(20));
                    x = N::from_le(&both).rem(&q);
                }
                self.put(xk, klen, &xkey)?;
                self.put(rb, 20, &x)?;
                self.put(xs, 20, &x)?;
                Ok(OK)
            }
            _ => Err(UNEXPLOITABLE_OPTIONS),
        }
    }

    /// QuickDualMul (§43.3.6.6): `K1·A + K2·B`, with 32-bit pointers — P
    /// with `Cns` behind it, A, B, the scalars (K1, then K2 at
    /// `u2KLength + 4`), and `a` with the workspace behind it. The result
    /// goes to `pu1AWorkBase + u2ModLength + 4`, where the parameter table
    /// (Table 43-74) and Figure 43-10 place it.
    fn quick_dual_mul(&mut self) -> core::result::Result<u16, Fail> {
        let ptrs: Vec<u32> = (0..5).map(|i| self.u32_at(4 * i)).collect();
        let len = Self::length(self.u16_at(20), 12)?;
        let klen = Self::length(self.u16_at(22), 4)?;
        let (wa, wb) = (self.option & 0x0f, (self.option >> 4) & 0x0f);
        if !(2..=15).contains(&wa) || !(2..=15).contains(&wb) {
            return Err(UNEXPLOITABLE_OPTIONS);
        }
        let nu1 = |addr: u32| -> core::result::Result<u16, Fail> {
            if addr & 0xffff_0000 != NU1_HIGH {
                return Err(NOT_IN_CRAM);
            }
            Ok(addr as u16)
        };
        let (mb, pa, pb, aw) = (nu1(ptrs[0])?, nu1(ptrs[1])?, nu1(ptrs[2])?, nu1(ptrs[4])?);
        if !ptrs[3].is_multiple_of(4) {
            return Err(BAD_ALIGNMENT);
        }
        let mut ks = vec![0u8; 2 * klen + 8];
        if !self.read_at(ptrs[3], &mut ks) {
            return Err(NOT_IN_CRAM);
        }
        let (k1, k2) = (N::from_le(&ks[..klen + 4]), N::from_le(&ks[klen + 4..]));
        let c = self.curve(mb, len, Some(aw))?;
        let a = Self::reduce_point(&c, self.point(pa, len)?);
        let b = Self::reduce_point(&c, self.point(pb, len)?);
        let out = c.normal(&c.add(&c.mul(&k1, &a), &c.mul(&k2, &b)));
        self.put_point(aw + (len + 4) as u16, len, &out)?;
        Ok(OK)
    }
}

impl Pukcc {
    /// Run the service the block at `block` names, called through jump-table
    /// offset `entry`.
    fn run(&self, ctx: &mut Ctx<'_>, entry: u32, block: u32) {
        let (mut cram, mut stream) = {
            let mut s = self.state.lock();
            (core::mem::take(&mut s.cram), s.stream)
        };
        let mut call = Call {
            ctx,
            cram: &mut cram,
            stream: &mut stream,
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
                    "ZpEccQuickDualMulFast" => call.quick_dual_mul(),
                    "GF2NEccAddFast" => call.gf2_add(),
                    "GF2NEccDblFast" => call.gf2_dbl(),
                    "GF2NEccMulFast" => call.gf2_mul(),
                    "GF2NEcConvProjToAffine" => call.gf2_to_affine(),
                    "GF2NEcConvAffineToProjective" => call.gf2_to_projective(),
                    "GF2NEcRandomiseCoordinate" => call.gf2_randomise(),
                    "GF2NEcPointIsOnCurve" => call.gf2_on_curve(),
                    "GF2NEcDsaGenerateFast" => call.gf2_dsa_generate(),
                    "GF2NEcDsaVerifyFast" => call.gf2_dsa_verify(),
                    "CRT" => call.crt(),
                    "PrimeGen" => call.prime_gen(),
                    "Rng" => call.rng(),
                    _ => Err(UNKNOWN_SERVICE),
                },
            };
            let status = outcome.unwrap_or_else(|fail| fail);
            let mut tail = [0u8; 6];
            tail[0..4].copy_from_slice(&call.specific.to_le_bytes());
            tail[4..6].copy_from_slice(&status.to_le_bytes());
            call.write_at(block + 4, &tail);
        }
        let mut s = self.state.lock();
        s.cram = cram;
        s.stream = stream;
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

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        let mut s = self.state.lock();
        *s = State::fresh(Stream::new(derive_seed(self.seed, ctx.path())));
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let mut stream = s.stream;
        stream.rewind();
        *s = State::fresh(stream);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        w.write_u32(s.entry)?;
        w.write_bytes(&s.cram)?;
        s.stream.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = self.state.lock().clone();
        s.entry = r.read_u32()? & 0xfc;
        let cram = r.read_bytes()?;
        if cram.len() == CRAM_BYTES {
            s.cram.copy_from_slice(cram);
        }
        s.stream.load(r)?;
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.pukcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x PUKCC: the PUKCL's services (GF(p) and GF(2^n) arithmetic, ECC, ECDSA, RSA, primes, RNG) behind a stub ROM of our own",
    properties: &[PropertySpec {
        name: "seed",
        kind: ValueKind::Uint,
        required: false,
        summary: "the board's seed; Rng and PrimeGen draw from a stream derived from it and the object's path",
    }],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Pukcc>> {
    periph::build(props, |r, _| {
        let seed = r.or("seed", 1u64)?;
        Ok(Pukcc {
            seed,
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(Stream::new(seed))),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[])
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .region("rom")
        .region("cram")
);

#[cfg(test)]
mod tests;
