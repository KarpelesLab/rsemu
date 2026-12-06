//! The ST31 NESCRYPT public-key coprocessor, `st31.nescrypt`.
//!
//! Registers at `0x4000_2300` and 2 KiB of operand RAM at `0x4100_0000`
//! (`docs/platforms/st31h320.md`, "NESCRYPT"):
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `NES_CTRL1` | `[3]` WaitForEvent, `[2]` IRQ_EN, `[1]` SoftClr (self-clearing) |
//! | `0x04` | `NES_CTRL2` | `[7:0]` opcode; writing starts |
//! | `0x08` | `NES_STAT` | `[7]` Busy, `[6]` Carry (rc), `[2]` Done (rc) |
//! | `0x0C` | `NES_SIZE_A` | `[4:0]` blocks − 1 of A |
//! | `0x10` | `NES_SIZE` | `[4:0]` blocks − 1 of B, N, R |
//! | `0x14`/`0x18`/`0x20` | `NES_PTR_A`/`B`/`R` | `[7]` xSubN, `[6:0]` block index |
//! | `0x1C` | `NES_PTR_N` | `[6:0]` block index |
//! | `0x24` | `NES_OPCOUNT` | incremented on each completed operation |
//!
//! # Operands
//!
//! The RAM is 128 blocks of 16 bytes; an operand is a run of blocks holding a
//! **big-endian** number, most significant byte at the lowest address. Sizes
//! are in blocks (`SIZE_A + 1` for A, `SIZE + 1` for the others).
//!
//! # Opcodes
//!
//! All of the notes' table, with k = 128 and t = `SIZE_A + 1`:
//!
//! * `0x09`/`0x89`: n' ← −N₀⁻¹ mod 2¹²⁸ (N₀⁻¹ mod x¹²⁸ over GF(2)), kept
//!   inside the engine.
//! * `0x01`/`0x02`/`0x03`/`0x06`/`0x0F`: Montgomery product/square
//!   P(A,B) = A·B·2^(−128t) mod N into R, A or B (t = `SIZE + 1` for the
//!   B square `0x0F`, whose cycle count depends on `SIZE` alone; firmware
//!   has been seen to square a two-block B with `SIZE_A = 0`), computed word by word with
//!   the stored n' (REDC, one 128-bit word per step) and **without the final
//!   subtraction**: the stored value is the REDC output, in [0, 2N), and the
//!   result pointer's xSubN is set when it is ≥ N. If the unreduced value does
//!   not fit the result's blocks, N is subtracted and xSubN left clear.
//!   Inputs whose xSubN is set have N subtracted on the fly.
//! * `0x30`/`0x31`: modular add/subtract, fully reduced, `RSubN = 0`.
//! * `0x40`/`0x41`: A × B (+ C, read from `PTR_R + SIZE_A + 1`) into
//!   `SIZE_A + SIZE + 2` blocks at R.
//! * `0x60`: R·2^(128t) + A = B·N + R — quotient to B (t blocks), remainder
//!   to R (`SIZE + 1` blocks).
//! * `0x70`/`0x71`: plain add/subtract, `Carry` on overflow/borrow.
//! * The GF(2) counterparts `0x81`–`0x8F`, `0xC0`/`0xC1`, `0xE0` with
//!   carry-less arithmetic, and `0xF0`/`0xF1`: R = A xor B.
//!
//! Every other value does nothing: `Done` is neither set nor cleared and
//! `OPCOUNT` does not count (observed with `0x55`).
//!
//! # Timing
//!
//! Operations complete at once — `Busy` never reads 1 — as the other crypto
//! engines here; the cycle counts of the notes are not charged. Completion
//! raises `irq` (IRQ 8) on `Done` 0→1 with `IRQ_EN` set — held until the
//! handler touches `NES_STAT`, as rsemu's NVIC inputs are levels — and pulses
//! `event` when `WaitForEvent` is set.
//!
//! The arithmetic is textbook (Montgomery, *Modular multiplication without
//! trial division*, 1985, for REDC; schoolbook multiplication and binary long
//! division), written here.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::cmp::Ordering as Cmp;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{
    AccessConstraints, MemAttrs, MemOps, MemResult, RamStore, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

use super::common::{self, Common};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.nescrypt";
const STATE_VERSION: u32 = 1;
/// The register window.
pub const REGISTER_BYTES: u64 = 0x28;
/// The operand RAM.
pub const RAM_BYTES: u64 = 0x800;
const BLOCK: usize = 16;

const CTRL1_SOFTCLR: u32 = 1 << 1;
const CTRL1_IRQ_EN: u32 = 1 << 2;
const CTRL1_WFE: u32 = 1 << 3;
const STAT_DONE: u32 = 1 << 2;
const STAT_CARRY: u32 = 1 << 6;
const SUBN: u32 = 1 << 7;

// ---------------------------------------------------------------------------
// Big numbers: little-endian u64 limbs
// ---------------------------------------------------------------------------

type Big = Vec<u64>;

fn trim(mut a: Big) -> Big {
    while a.last() == Some(&0) {
        a.pop();
    }
    a
}

fn cmp(a: &[u64], b: &[u64]) -> Cmp {
    let n = a.len().max(b.len());
    for i in (0..n).rev() {
        let x = a.get(i).copied().unwrap_or(0);
        let y = b.get(i).copied().unwrap_or(0);
        if x != y {
            return x.cmp(&y);
        }
    }
    Cmp::Equal
}

fn add(a: &[u64], b: &[u64]) -> Big {
    let n = a.len().max(b.len());
    let mut out = Vec::with_capacity(n + 1);
    let mut carry = 0u128;
    for i in 0..n {
        let s = u128::from(a.get(i).copied().unwrap_or(0))
            + u128::from(b.get(i).copied().unwrap_or(0))
            + carry;
        out.push(s as u64);
        carry = s >> 64;
    }
    out.push(carry as u64);
    trim(out)
}

/// `a - b` modulo `2^(64·len)` where `len` covers both, and whether it
/// borrowed.
fn sub(a: &[u64], b: &[u64]) -> (Big, bool) {
    let n = a.len().max(b.len());
    let mut out = Vec::with_capacity(n);
    let mut borrow = 0u64;
    for i in 0..n {
        let x = a.get(i).copied().unwrap_or(0);
        let y = b.get(i).copied().unwrap_or(0);
        let (d1, b1) = x.overflowing_sub(y);
        let (d2, b2) = d1.overflowing_sub(borrow);
        out.push(d2);
        borrow = u64::from(b1 || b2);
    }
    (out, borrow != 0)
}

fn mul(a: &[u64], b: &[u64]) -> Big {
    let mut out = vec![0u64; a.len() + b.len() + 1];
    for (i, &x) in a.iter().enumerate() {
        let mut carry = 0u128;
        for (j, &y) in b.iter().enumerate() {
            let t = u128::from(x) * u128::from(y) + u128::from(out[i + j]) + carry;
            out[i + j] = t as u64;
            carry = t >> 64;
        }
        let mut k = i + b.len();
        while carry != 0 {
            let t = u128::from(out[k]) + carry;
            out[k] = t as u64;
            carry = t >> 64;
            k += 1;
        }
    }
    trim(out)
}

fn clmul64(a: u64, b: u64) -> u128 {
    let mut r = 0u128;
    for i in 0..64 {
        if b >> i & 1 != 0 {
            r ^= u128::from(a) << i;
        }
    }
    r
}

fn clmul(a: &[u64], b: &[u64]) -> Big {
    let mut out = vec![0u64; a.len() + b.len() + 1];
    for (i, &x) in a.iter().enumerate() {
        for (j, &y) in b.iter().enumerate() {
            let p = clmul64(x, y);
            out[i + j] ^= p as u64;
            out[i + j + 1] ^= (p >> 64) as u64;
        }
    }
    trim(out)
}

fn xor(a: &[u64], b: &[u64]) -> Big {
    let n = a.len().max(b.len());
    trim(
        (0..n)
            .map(|i| a.get(i).copied().unwrap_or(0) ^ b.get(i).copied().unwrap_or(0))
            .collect(),
    )
}

fn bit_len(a: &[u64]) -> usize {
    match a.iter().rposition(|&w| w != 0) {
        None => 0,
        Some(i) => i * 64 + 64 - a[i].leading_zeros() as usize,
    }
}

fn bit(a: &[u64], i: usize) -> bool {
    a.get(i / 64).is_some_and(|w| w >> (i % 64) & 1 != 0)
}

fn shl1_or(a: &mut Big, b: bool) {
    let mut carry = u64::from(b);
    for w in a.iter_mut() {
        let c = *w >> 63;
        *w = (*w << 1) | carry;
        carry = c;
    }
    if carry != 0 {
        a.push(carry);
    }
}

/// Integer division by binary long division.
fn divmod(a: &[u64], d: &[u64]) -> (Big, Big) {
    if bit_len(d) == 0 {
        return (Vec::new(), a.to_vec());
    }
    let n = bit_len(a);
    let mut q = vec![0u64; a.len()];
    let mut r: Big = Vec::new();
    for i in (0..n).rev() {
        shl1_or(&mut r, bit(a, i));
        if cmp(&r, d) != Cmp::Less {
            r = trim(sub(&r, d).0);
            q[i / 64] |= 1 << (i % 64);
        }
    }
    (trim(q), trim(r))
}

/// Polynomial division over GF(2).
fn poly_divmod(a: &[u64], d: &[u64]) -> (Big, Big) {
    let dl = bit_len(d);
    if dl == 0 {
        return (Vec::new(), a.to_vec());
    }
    let mut r = a.to_vec();
    let mut q = vec![0u64; a.len()];
    while bit_len(&r) >= dl {
        let shift = bit_len(&r) - dl;
        q[shift / 64] |= 1 << (shift % 64);
        let mut sd = vec![0u64; shift / 64];
        let bits = shift % 64;
        let mut carry = 0u64;
        for &w in d {
            sd.push((w << bits) | carry);
            carry = if bits == 0 { 0 } else { w >> (64 - bits) };
        }
        sd.push(carry);
        r = xor(&r, &sd);
    }
    (trim(q), trim(r))
}

fn low_words(a: &[u64], words: usize) -> Big {
    trim(a.iter().copied().take(words).collect())
}

fn shr_words(a: &[u64], words: usize) -> Big {
    trim(a.iter().copied().skip(words).collect())
}

/// −a⁻¹ mod 2¹²⁸ (Newton iteration on the 128-bit word).
fn neg_inv128(a: u128) -> u128 {
    let mut inv: u128 = 1;
    for _ in 0..7 {
        inv = inv.wrapping_mul(2u128.wrapping_sub(a.wrapping_mul(inv)));
    }
    inv.wrapping_neg()
}

/// a⁻¹ mod x¹²⁸ over GF(2).
fn poly_inv128(a: u128) -> u128 {
    let a = to_big128(a);
    let mut inv: Big = vec![1];
    for _ in 0..7 {
        let t = clmul(&clmul(&inv, &inv), &a);
        inv = low_words(&t, 2);
    }
    from_big128(&inv)
}

fn to_big128(v: u128) -> Big {
    trim(vec![v as u64, (v >> 64) as u64])
}

fn from_big128(a: &[u64]) -> u128 {
    u128::from(a.first().copied().unwrap_or(0)) | u128::from(a.get(1).copied().unwrap_or(0)) << 64
}

// ---------------------------------------------------------------------------
// The engine
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Default)]
struct State {
    ctrl1: u32,
    ctrl2: u32,
    carry: bool,
    done: bool,
    size_a: u32,
    size: u32,
    ptr_a: u32,
    ptr_b: u32,
    ptr_n: u32,
    ptr_r: u32,
    opcount: u32,
    nprime: u128,
    /// `Done` rose with `IRQ_EN` set and no `NES_STAT` access has
    /// acknowledged it yet.
    irq_latch: bool,
}

/// One operation as the engine ran it, for checking against a reference.
#[derive(Debug, Clone)]
pub struct TraceOp {
    /// The opcode.
    pub op: u32,
    /// `SIZE_A`, `SIZE`.
    pub sizes: (u32, u32),
    /// `PTR_A`, `PTR_B`, `PTR_N`, `PTR_R` at the start.
    pub ptrs: [u32; 4],
    /// The same registers at the end.
    pub ptrs_after: [u32; 4],
    /// n' as stored before the operation.
    pub nprime: u128,
    /// The operand RAM before and after.
    pub ram_before: Vec<u8>,
    /// See `ram_before`.
    pub ram_after: Vec<u8>,
    /// `Carry` after.
    pub carry: bool,
}

/// One line of the trace `scripts/st31-nescheck.py` reads: opcode, the two
/// sizes, the four pointers before and after, n', `Carry`, and the operand
/// RAM before and after, all hex but the sizes.
impl fmt::Display for TraceOp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [a, b, n, r] = self.ptrs;
        let [a2, b2, n2, r2] = self.ptrs_after;
        write!(
            f,
            "{:02x} {} {} {a:x},{b:x},{n:x},{r:x} {a2:x},{b2:x},{n2:x},{r2:x} {:032x} {} ",
            self.op,
            self.sizes.0,
            self.sizes.1,
            self.nprime,
            u8::from(self.carry)
        )?;
        for x in &self.ram_before {
            write!(f, "{x:02x}")?;
        }
        f.write_str(" ")?;
        for x in &self.ram_after {
            write!(f, "{x:02x}")?;
        }
        Ok(())
    }
}

struct Regs {
    common: Arc<Common>,
    state: Mutex<State>,
    trace: Mutex<Option<Vec<TraceOp>>>,
    ram: Arc<RamStore>,
    irq: Mutex<Option<WireSource>>,
    event: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    /// The number of `blocks` blocks at block `index`.
    fn load(&self, index: u32, blocks: usize) -> Big {
        let mut bytes = vec![0u8; blocks * BLOCK];
        for (i, b) in bytes.iter_mut().enumerate() {
            let at = ((index as usize & 0x7f) * BLOCK + i) % RAM_BYTES as usize;
            let mut one = [0u8];
            let _ = self.ram.read_at(at as u64, &mut one);
            *b = one[0];
        }
        let mut limbs = Vec::with_capacity(bytes.len() / 8);
        for chunk in bytes.rchunks(8) {
            let mut w = [0u8; 8];
            w[8 - chunk.len()..].copy_from_slice(chunk);
            limbs.push(u64::from_be_bytes(w));
        }
        trim(limbs)
    }

    /// Store `value` in `blocks` blocks at `index`, truncated to fit.
    fn store(&self, index: u32, blocks: usize, value: &[u64]) {
        let n = blocks * BLOCK;
        let mut bytes = vec![0u8; n];
        for i in 0..n {
            let limb = value.get(i / 8).copied().unwrap_or(0);
            bytes[n - 1 - i] = (limb >> (8 * (i % 8))) as u8;
        }
        for (i, b) in bytes.iter().enumerate() {
            let at = ((index as usize & 0x7f) * BLOCK + i) % RAM_BYTES as usize;
            let _ = self.ram.write_at(at as u64, &[*b]);
        }
    }

    /// An input with its xSubN applied.
    fn operand(&self, ptr: u32, blocks: usize, n: &[u64]) -> Big {
        let v = self.load(ptr & 0x7f, blocks);
        if ptr & SUBN != 0 {
            trim(sub(&v, n).0)
        } else {
            v
        }
    }

    /// REDC of `t` with `words` 128-bit steps.
    fn redc(&self, mut t: Big, n: &[u64], words: usize, nprime: u128, poly: bool) -> Big {
        let np = to_big128(nprime);
        for _ in 0..words {
            let m = low_words(
                &if poly {
                    clmul(&low_words(&t, 2), &np)
                } else {
                    mul(&low_words(&t, 2), &np)
                },
                2,
            );
            t = if poly {
                xor(&t, &clmul(&m, n))
            } else {
                add(&t, &mul(&m, n))
            };
            t = shr_words(&t, 2);
        }
        t
    }

    /// Run `op` on `st`. Returns whether it is an implemented operation.
    fn execute(&self, st: &mut State, op: u32) -> bool {
        let sa = st.size_a as usize + 1;
        let s = st.size as usize + 1;
        let poly = op & 0x80 != 0;
        let n = self.load(st.ptr_n & 0x7f, s);
        // The Montgomery radix is 2^(128·t): t is A's size for the products
        // and the A square, B's size for the B square (its cycle count in
        // the notes depends on `SIZE` alone).
        let words = if op & 0x7f == 0x0f { s } else { sa };
        let mont = |me: &Regs, st: &State, a: Big, b: Big| -> (Big, bool) {
            let t = if poly { clmul(&a, &b) } else { mul(&a, &b) };
            let r = me.redc(t, &n, words, st.nprime, poly);
            if poly {
                (r, false)
            } else if bit_len(&r) > 128 * s {
                (trim(sub(&r, &n).0), false)
            } else {
                let ge = cmp(&r, &n) != Cmp::Less;
                (r, ge)
            }
        };
        match op {
            0x09 => st.nprime = neg_inv128(from_big128(&low_words(&n, 2))),
            0x89 => st.nprime = poly_inv128(from_big128(&low_words(&n, 2))),
            0x01 | 0x02 | 0x03 | 0x06 | 0x0f | 0x81 | 0x82 | 0x83 | 0x86 | 0x8f => {
                let fetch = |ptr: u32, blocks: usize| {
                    if poly {
                        self.load(ptr & 0x7f, blocks)
                    } else {
                        self.operand(ptr, blocks, &n)
                    }
                };
                let (a, b) = match op & 0x7f {
                    0x06 => {
                        let a = fetch(st.ptr_a, sa);
                        (a.clone(), a)
                    }
                    0x0f => {
                        let b = fetch(st.ptr_b, s);
                        (b.clone(), b)
                    }
                    _ => (fetch(st.ptr_a, sa), fetch(st.ptr_b, s)),
                };
                let (r, subn) = mont(self, st, a, b);
                let flag = if subn && !poly { SUBN } else { 0 };
                match op & 0x7f {
                    0x02 | 0x06 => {
                        self.store(st.ptr_a & 0x7f, s, &r);
                        if !poly {
                            st.ptr_a = (st.ptr_a & !SUBN) | flag;
                        }
                    }
                    0x03 | 0x0f => {
                        self.store(st.ptr_b & 0x7f, s, &r);
                        if !poly {
                            st.ptr_b = (st.ptr_b & !SUBN) | flag;
                        }
                    }
                    _ => {
                        self.store(st.ptr_r & 0x7f, s, &r);
                        if !poly {
                            st.ptr_r = (st.ptr_r & !SUBN) | flag;
                        }
                    }
                }
            }
            0x30 | 0x31 => {
                let a = self.operand(st.ptr_a, s, &n);
                let b = self.operand(st.ptr_b, s, &n);
                let r = if op == 0x30 {
                    let t = add(&a, &b);
                    if cmp(&t, &n) != Cmp::Less {
                        trim(sub(&t, &n).0)
                    } else {
                        t
                    }
                } else if cmp(&a, &b) != Cmp::Less {
                    trim(sub(&a, &b).0)
                } else {
                    trim(sub(&add(&a, &n), &b).0)
                };
                self.store(st.ptr_r & 0x7f, s, &r);
                st.ptr_r &= !SUBN;
            }
            0x40 | 0x41 | 0xc0 | 0xc1 => {
                let a = self.load(st.ptr_a & 0x7f, sa);
                let b = self.load(st.ptr_b & 0x7f, s);
                let mut r = if poly { clmul(&a, &b) } else { mul(&a, &b) };
                if op & 1 != 0 {
                    let c = self.load((st.ptr_r & 0x7f) + sa as u32, s);
                    r = if poly { xor(&r, &c) } else { add(&r, &c) };
                }
                self.store(st.ptr_r & 0x7f, sa + s, &r);
            }
            0x60 | 0xe0 => {
                let a = self.load(st.ptr_a & 0x7f, sa);
                let hi = self.load(st.ptr_r & 0x7f, s);
                let mut d = vec![0u64; 2 * sa];
                d.extend_from_slice(&hi);
                let d = if poly { xor(&d, &a) } else { add(&d, &a) };
                let (q, r) = if poly {
                    poly_divmod(&d, &n)
                } else {
                    divmod(&d, &n)
                };
                self.store(st.ptr_b & 0x7f, sa, &q);
                self.store(st.ptr_r & 0x7f, s, &r);
            }
            0x70 | 0x71 => {
                let a = self.load(st.ptr_a & 0x7f, s);
                let b = self.load(st.ptr_b & 0x7f, s);
                let (r, carry) = if op == 0x70 {
                    let t = add(&a, &b);
                    (t.clone(), bit_len(&t) > 128 * s)
                } else {
                    let (t, borrow) = sub(&a, &b);
                    (t, borrow)
                };
                self.store(st.ptr_r & 0x7f, s, &r);
                st.carry = carry;
            }
            0xf0 | 0xf1 => {
                let a = self.load(st.ptr_a & 0x7f, s);
                let b = self.load(st.ptr_b & 0x7f, s);
                self.store(st.ptr_r & 0x7f, s, &xor(&a, &b));
            }
            _ => return false,
        }
        true
    }

    fn levels(&self) {
        let (irq, _) = {
            let st = self.state.lock();
            (st.irq_latch, ())
        };
        let src = self.irq.lock().clone();
        if let Some(src) = src {
            src.set(Level::from_bool(irq));
        }
    }

    fn read_reg(&self, offset: u64, debug: bool) -> Option<u32> {
        let mut st = self.state.lock();
        if offset == 0x08 && !debug {
            st.irq_latch = false;
        }
        Some(match offset {
            0x00 => st.ctrl1,
            0x04 => st.ctrl2,
            0x08 => (if st.carry { STAT_CARRY } else { 0 }) | (if st.done { STAT_DONE } else { 0 }),
            0x0c => st.size_a,
            0x10 => st.size,
            0x14 => st.ptr_a,
            0x18 => st.ptr_b,
            0x1c => st.ptr_n,
            0x20 => st.ptr_r,
            0x24 => st.opcount,
            _ => return None,
        })
    }

    /// `None` if undecoded; else whether completion pulses `event`.
    fn write_reg(&self, offset: u64, value: u32) -> Option<bool> {
        let mut st = self.state.lock();
        let mut event = false;
        match offset {
            0x00 => {
                if value & CTRL1_SOFTCLR != 0 {
                    let nprime = st.nprime;
                    *st = State {
                        nprime,
                        ..State::default()
                    };
                } else {
                    st.ctrl1 = value & (CTRL1_IRQ_EN | CTRL1_WFE);
                }
            }
            0x04 => {
                let op = value & 0xff;
                st.ctrl2 = op;
                let mut work = *st;
                work.done = false;
                let tracing = self.trace.lock().is_some();
                let before = tracing.then(|| {
                    let mut ram = vec![0u8; RAM_BYTES as usize];
                    let _ = self.ram.read_at(0, &mut ram);
                    ram
                });
                let ran = self.execute(&mut work, op);
                if let Some(ram_before) = before
                    && ran
                {
                    let mut ram_after = vec![0u8; RAM_BYTES as usize];
                    let _ = self.ram.read_at(0, &mut ram_after);
                    if let Some(trace) = self.trace.lock().as_mut() {
                        trace.push(TraceOp {
                            op,
                            sizes: (st.size_a, st.size),
                            ptrs: [st.ptr_a, st.ptr_b, st.ptr_n, st.ptr_r],
                            ptrs_after: [work.ptr_a, work.ptr_b, work.ptr_n, work.ptr_r],
                            nprime: st.nprime,
                            ram_before,
                            ram_after,
                            carry: work.carry,
                        });
                    }
                }
                if ran {
                    // The IRQ "fires on Done 0→1".
                    if !work.done && work.ctrl1 & CTRL1_IRQ_EN != 0 {
                        work.irq_latch = true;
                    }
                    work.done = true;
                    work.opcount = (work.opcount + 1) & 0xff;
                    event = work.ctrl1 & CTRL1_WFE != 0;
                    *st = work;
                }
            }
            0x08 => {
                st.irq_latch = false;
                if value & STAT_CARRY == 0 {
                    st.carry = false;
                }
                if value & STAT_DONE == 0 {
                    st.done = false;
                }
            }
            0x0c => st.size_a = value & 0x1f,
            0x10 => st.size = value & 0x1f,
            0x14 => st.ptr_a = value & 0xff,
            0x18 => st.ptr_b = value & 0xff,
            0x1c => st.ptr_n = value & 0x7f,
            0x20 => st.ptr_r = value & 0xff,
            0x24 => st.opcount = value & 0xff,
            _ => return None,
        }
        Some(event)
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        let res = match self.read_reg(offset, attrs.debug) {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.common.refuse(Some(dst), attrs),
        };
        if offset == 0x08 && !attrs.debug {
            self.levels();
        }
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        match self.write_reg(offset, common::word(src)) {
            Some(event) => {
                self.levels();
                if event {
                    let src = self.event.lock().clone();
                    if let Some(src) = src {
                        src.pulse(Level::High);
                    }
                }
                Ok(())
            }
            None => self.common.refuse(None, attrs),
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The ST31 NESCRYPT coprocessor.
#[derive(Debug)]
pub struct Nescrypt {
    regs: Arc<Regs>,
    region: RegionRef,
    ram_region: RegionRef,
}

impl Nescrypt {
    /// Validate `props` and build the engine.
    ///
    /// # Errors
    ///
    /// An unknown property, or no memory for the RAM.
    pub fn new(props: &Props) -> Result<Nescrypt> {
        props.reader().finish()?;
        Nescrypt::build()
    }

    /// Build one directly.
    ///
    /// # Errors
    ///
    /// No memory for the RAM.
    pub fn build() -> Result<Nescrypt> {
        let ram = Arc::new(RamStore::try_new(RAM_BYTES)?);
        let regs = Arc::new(Regs {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            trace: Mutex::with_rank(LockRank::LEAF, None),
            ram: Arc::clone(&ram),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            event: Mutex::with_rank(LockRank::WIRE, None),
        });
        let region = Arc::new(Region::io(
            "nescrypt",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let ram_region = Arc::new(Region::ram("nescrypt.ram", ram));
        Ok(Nescrypt {
            regs,
            region,
            ram_region,
        })
    }
}

impl Nescrypt {
    /// Start (or stop) recording every operation the engine runs.
    pub fn set_trace(&self, on: bool) {
        *self.regs.trace.lock() = on.then(Vec::new);
    }

    /// The operations recorded since the last call.
    #[must_use]
    pub fn take_trace(&self) -> Vec<TraceOp> {
        self.regs
            .trace
            .lock()
            .as_mut()
            .map(core::mem::take)
            .unwrap_or_default()
    }
}

impl Device for Nescrypt {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::default();
        self.regs.levels();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.regs.state.lock();
        for v in [
            st.ctrl1, st.ctrl2, st.size_a, st.size, st.ptr_a, st.ptr_b, st.ptr_n, st.ptr_r,
            st.opcount,
        ] {
            w.write_u32(v)?;
        }
        w.write_bool(st.carry)?;
        w.write_bool(st.done)?;
        w.write_u64(st.nprime as u64)?;
        w.write_u64((st.nprime >> 64) as u64)?;
        let mut ram = vec![0u8; RAM_BYTES as usize];
        let _ = self.regs.ram.read_at(0, &mut ram);
        w.write_bytes(&ram)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State {
            ctrl1: r.read_u32()?,
            ctrl2: r.read_u32()?,
            size_a: r.read_u32()?,
            size: r.read_u32()?,
            ptr_a: r.read_u32()?,
            ptr_b: r.read_u32()?,
            ptr_n: r.read_u32()?,
            ptr_r: r.read_u32()?,
            opcount: r.read_u32()?,
            ..State::default()
        };
        st.carry = r.read_bool()?;
        st.done = r.read_bool()?;
        st.nprime = u128::from(r.read_u64()?) | u128::from(r.read_u64()?) << 64;
        let ram = r.read_bytes()?;
        if ram.len() as u64 != RAM_BYTES {
            return Err(crate::core::error::Error::State(
                "snapshot has a NESCRYPT RAM of the wrong size".into(),
            ));
        }
        let _ = self.regs.ram.write_at(0, ram);
        *self.regs.state.lock() = st;
        self.regs.levels();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "ram" => Some(Arc::clone(&self.ram_region)),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "irq" => *self.regs.irq.lock() = Some(source),
            "event" => *self.regs.event.lock() = Some(source),
            _ => {
                return common::ok_or_unknown(
                    self.regs.common.connect(port, &source),
                    port,
                    CLASS_NAME,
                );
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == "irq" {
            self.regs.levels();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    *regs.state.lock() = State::default();
                    regs.levels();
                }
            })),
        )
    }
}

impl Instance for Nescrypt {}

/// The `st31.nescrypt` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 NESCRYPT big-number coprocessor: Montgomery, multiply, divide, add/sub over GF(p) and GF(2^n)",
    properties: &[],
    construct: |props| Ok(Box::new(Nescrypt::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Nescrypt::new(props)?)))
}

/// What the validator should know about `st31.nescrypt`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .region("ram")
            .port("irq", PortDir::Out)
            .port("event", PortDir::Out),
        true,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn poke(n: &Nescrypt, off: u64, v: u32) {
        n.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn peek(n: &Nescrypt, off: u64) -> u32 {
        let mut b = [0u8; 4];
        n.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn put(n: &Nescrypt, index: u32, blocks: usize, v: u128) {
        n.regs.store(index, blocks, &to_big128(v));
    }

    fn get(n: &Nescrypt, index: u32, blocks: usize) -> Big {
        n.regs.load(index, blocks)
    }

    #[test]
    fn a_snapshot_round_trips() {
        let n = Nescrypt::build().unwrap();
        put(&n, 0x00, 1, 0x0123_4567_89ab_cdef_0011_2233_4455_6677);
        poke(&n, 0x0c, 1);
        poke(&n, 0x14, 0x04);
        crate::dev::st31::common::assert_round_trip(&n, &Nescrypt::build().unwrap());
    }

    #[test]
    fn big_endian_layout_matches_the_notes() {
        let n = Nescrypt::build().unwrap();
        // 0x55AA_0011…EEFF at index 0x42, two blocks.
        let v: Big = vec![0x8899_aabb_ccdd_eeff, 0x0011_2233_4455_6677, 0x55aa];
        n.regs.store(0x42, 2, &v);
        let mut b = [0u8; 32];
        n.regs.ram.read_at(0x420, &mut b).unwrap();
        assert_eq!(&b[14..16], &[0x55, 0xaa]);
        assert_eq!(&b[16..18], &[0x00, 0x11]);
        assert_eq!(b[31], 0xff);
    }

    #[test]
    fn add_sub_mul_and_invalid() {
        let n = Nescrypt::build().unwrap();
        put(&n, 0x00, 1, u128::MAX);
        put(&n, 0x04, 1, 2);
        poke(&n, 0x0c, 0);
        poke(&n, 0x10, 0);
        poke(&n, 0x14, 0x00);
        poke(&n, 0x18, 0x04);
        poke(&n, 0x20, 0x10);
        poke(&n, 0x04, 0x70);
        assert_eq!(get(&n, 0x10, 1), vec![1]);
        assert_eq!(
            peek(&n, 0x08) & (STAT_CARRY | STAT_DONE),
            STAT_CARRY | STAT_DONE
        );
        poke(&n, 0x04, 0x40);
        assert_eq!(get(&n, 0x10, 2), mul(&to_big128(u128::MAX), &[2]));
        poke(&n, 0x08, 0);
        poke(&n, 0x04, 0x55);
        assert_eq!(peek(&n, 0x08) & STAT_DONE, 0);
        assert_eq!(peek(&n, 0x24), 2);
    }

    /// The trace line is what `scripts/st31-nescheck.py` parses: the
    /// fields, their order and their bases.
    #[test]
    fn a_traced_operation_prints_as_the_checker_reads_it() {
        let n = Nescrypt::build().unwrap();
        n.set_trace(true);
        put(&n, 0x00, 1, u128::MAX);
        put(&n, 0x04, 1, 2);
        poke(&n, 0x0c, 0);
        poke(&n, 0x10, 0);
        poke(&n, 0x14, 0x00);
        poke(&n, 0x18, 0x04);
        poke(&n, 0x20, 0x10);
        poke(&n, 0x04, 0x70);
        let trace = n.take_trace();
        assert_eq!(trace.len(), 1);
        let line = alloc::format!("{}", trace[0]);
        let f: Vec<&str> = line.split(' ').collect();
        assert_eq!(f.len(), 9, "{line}");
        assert_eq!(&f[..4], &["70", "0", "0", "0,4,0,10"]);
        assert_eq!((f[5].len(), f[6]), (32, "1"), "n', then Carry");
        assert_eq!((f[7].len(), f[8].len()), (4096, 4096), "2 KiB of RAM each");
    }

    #[test]
    fn montgomery_matches_the_definition() {
        // N odd, 2 blocks; A·B·2^-256 mod N.
        let n = Nescrypt::build().unwrap();
        let nn: Big = vec![
            0x1234_5678_9abc_def1,
            0xfedc_ba98_7654_3210,
            0x0f0f_0f0f_0f0f_0f0f,
            0x7123_4567_89ab_cdef,
        ];
        let a: Big = vec![5, 6, 7, 0x1000];
        let b: Big = vec![9, 8, 7, 0x2000];
        n.regs.store(0x08, 2, &nn);
        n.regs.store(0x00, 2, &a);
        n.regs.store(0x04, 2, &b);
        poke(&n, 0x0c, 1);
        poke(&n, 0x10, 1);
        poke(&n, 0x14, 0x00);
        poke(&n, 0x18, 0x04);
        poke(&n, 0x1c, 0x08);
        poke(&n, 0x20, 0x10);
        poke(&n, 0x04, 0x09);
        poke(&n, 0x04, 0x01);
        let mut r = get(&n, 0x10, 2);
        if peek(&n, 0x20) & SUBN != 0 {
            r = trim(sub(&r, &nn).0);
        }
        // Check r · 2^256 ≡ a·b (mod N).
        let mut lhs: Big = vec![0, 0, 0, 0];
        lhs.extend_from_slice(&r);
        let lhs = divmod(&lhs, &nn).1;
        let rhs = divmod(&mul(&a, &b), &nn).1;
        assert_eq!(lhs, rhs);
    }

    #[test]
    fn division_splits_the_dividend() {
        let n = Nescrypt::build().unwrap();
        // D = R·2^128 + A with R = 3, A = 7, N = 10 (one block each).
        put(&n, 0x00, 1, 7);
        put(&n, 0x10, 1, 3);
        put(&n, 0x08, 1, 10);
        poke(&n, 0x0c, 0);
        poke(&n, 0x10, 0);
        poke(&n, 0x14, 0x00);
        poke(&n, 0x18, 0x04);
        poke(&n, 0x1c, 0x08);
        poke(&n, 0x20, 0x10);
        poke(&n, 0x04, 0x60);
        let d = add(&[0, 0, 3], &[7]);
        let (q, r) = divmod(&d, &[10]);
        assert_eq!(get(&n, 0x04, 1), q);
        assert_eq!(get(&n, 0x10, 1), r);
    }

    #[test]
    fn gf2_xor_and_carryless_mul() {
        let n = Nescrypt::build().unwrap();
        put(&n, 0x00, 1, 0b1011);
        put(&n, 0x04, 1, 0b0110);
        poke(&n, 0x14, 0x00);
        poke(&n, 0x18, 0x04);
        poke(&n, 0x20, 0x10);
        poke(&n, 0x04, 0xf0);
        assert_eq!(get(&n, 0x10, 1), vec![0b1101]);
        poke(&n, 0x04, 0xc0);
        assert_eq!(get(&n, 0x10, 2), vec![0b111010]);
    }
}
