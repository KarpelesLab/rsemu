//! The DCP against the sequences that drive it.
//!
//! The functions in [`canned`] are transcriptions, instruction for
//! instruction, of the macros in pico-sdk's
//! `src/rp2_common/hardware_dcp/include/hardware/dcp_canned.inc.S`:
//!
//! > Copyright (c) 2020 Raspberry Pi (Trading) Ltd.
//! > SPDX-License-Identifier: BSD-3-Clause
//! >
//! > Redistribution and use in source and binary forms, with or without
//! > modification, are permitted provided that the following conditions are
//! > met:
//! >
//! > 1. Redistributions of source code must retain the above copyright
//! >    notice, this list of conditions and the following disclaimer.
//! > 2. Redistributions in binary form must reproduce the above copyright
//! >    notice, this list of conditions and the following disclaimer in the
//! >    documentation and/or other materials provided with the distribution.
//! > 3. Neither the name of the copyright holder nor the names of its
//! >    contributors may be used to endorse or promote products derived from
//! >    this software without specific prior written permission.
//! >
//! > THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
//! > IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
//! > TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
//! > PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
//! > HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
//! > SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
//! > TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
//! > PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
//! > LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
//! > NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
//! > SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//!
//! They are here because the datasheet does not give the coprocessor's
//! datapath bit for bit: what pins the model down is that these sequences,
//! run against it, produce correctly rounded IEEE 754 results. The expected
//! values come from the host's `f64`/`f32` — in a test, which is the one
//! place host floating point belongs.

use super::*;
use crate::core::props::Value as PropValue;

/// A core's registers are 32 bits; the sequences below are written in them.
struct Cp(Engine);

impl Cp {
    fn new() -> Cp {
        Cp(Engine::default())
    }

    fn run(&mut self, op: Op, lo: u32, hi: u32) -> (u32, u32) {
        let out = self
            .0
            .execute(op, false, u64::from(lo) | u64::from(hi) << 32);
        (out as u32, (out >> 32) as u32)
    }

    fn cdp(&mut self, op: Op) {
        self.run(op, 0, 0);
    }

    fn write(&mut self, op: Op, lo: u32, hi: u32) {
        self.run(op, lo, hi);
    }

    fn read(&mut self, op: Op) -> (u32, u32) {
        self.run(op, 0, 0)
    }

    fn read64(&mut self, op: Op) -> u64 {
        let (lo, hi) = self.read(op);
        u64::from(lo) | u64::from(hi) << 32
    }

    fn peek(&mut self, op: Op) -> u64 {
        self.0.execute(op, true, 0)
    }

    fn engaged(&self) -> bool {
        self.0.status & ST_ENGAGED != 0
    }
}

// -- the handful of Thumb-2 instructions the sequences use -------------------

fn umull(a: u32, b: u32) -> (u32, u32) {
    let p = u64::from(a) * u64::from(b);
    (p as u32, (p >> 32) as u32)
}

/// `umlal lo, hi, a, b`: `hi:lo += a * b`.
fn umlal(lo: u32, hi: u32, a: u32, b: u32) -> (u32, u32) {
    let p = (u64::from(hi) << 32 | u64::from(lo)).wrapping_add(u64::from(a) * u64::from(b));
    (p as u32, (p >> 32) as u32)
}

fn smul(a: u32, b: u32) -> i64 {
    i64::from(a as i32) * i64::from(b as i32)
}

fn smmulr(a: u32, b: u32) -> u32 {
    ((smul(a, b) + 0x8000_0000) >> 32) as u32
}

/// `smmlar rd, rn, rm, ra`: `ra + round_high(rn * rm)`.
fn smmlar(acc: u32, a: u32, b: u32) -> u32 {
    (((i64::from(acc as i32) << 32).wrapping_add(smul(a, b)) + 0x8000_0000) >> 32) as u32
}

/// `smmlsr rd, rn, rm, ra`: `ra - round_high(rn * rm)`.
fn smmlsr(acc: u32, a: u32, b: u32) -> u32 {
    (((i64::from(acc as i32) << 32).wrapping_sub(smul(a, b)) + 0x8000_0000) >> 32) as u32
}

fn asr(a: u32, n: u32) -> u32 {
    ((a as i32) >> n) as u32
}

fn halves(x: f64) -> (u32, u32) {
    (x.to_bits() as u32, (x.to_bits() >> 32) as u32)
}

mod canned {
    //! `dcp_canned.inc.S`, macro by macro. Register names are the macros'.

    use super::*;

    pub(super) fn fadd(c: &mut Cp, x: f32, y: f32) -> f32 {
        c.write(Op::Wxyu, x.to_bits(), y.to_bits());
        c.cdp(Op::Add0);
        c.cdp(Op::Add1);
        c.cdp(Op::Nrdf);
        f32::from_bits(c.read(Op::Rdfa).0)
    }

    pub(super) fn fsub(c: &mut Cp, x: f32, y: f32) -> f32 {
        c.write(Op::Wxyu, x.to_bits(), y.to_bits());
        c.cdp(Op::Add0);
        c.cdp(Op::Sub1);
        c.cdp(Op::Nrdf);
        f32::from_bits(c.read(Op::Rdfs).0)
    }

    pub(super) fn fmul(c: &mut Cp, x: f32, y: f32) -> f32 {
        c.write(Op::Wxyu, x.to_bits(), y.to_bits());
        let (ra, rb) = c.read(Op::Rxyh);
        let (ra, rb) = umull(ra, rb);
        c.write(Op::Wxfm, ra, rb);
        c.cdp(Op::Nrdf);
        f32::from_bits(c.read(Op::Rdfm).0)
    }

    /// `dcp_fxprod_m`: the exact product of two singles, as a double.
    pub(super) fn fxprod(c: &mut Cp, x: f32, y: f32) -> f64 {
        c.write(Op::Wxyu, x.to_bits(), y.to_bits());
        let (ra, rb) = c.read(Op::Rxyh);
        let (ra, rb) = umull(ra, rb);
        c.write(Op::Wxmo, ra, rb);
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rddm))
    }

    /// The Newton iteration both divisions start with: `ra` is the
    /// reciprocal, refined.
    fn reciprocal(c: &mut Cp) -> u32 {
        let (ra, rb) = c.read(Op::Rymr);
        let (_, rc) = umull(ra, rb);
        let rc = !(rc << 2);
        let ra = smmlar(ra, rc, ra);
        let rc = smmulr(rc, rc);
        smmlar(ra, rc, ra)
    }

    pub(super) fn fdiv(c: &mut Cp, x: f32, y: f32, fast: bool) -> f32 {
        c.write(Op::Wxyu, x.to_bits(), y.to_bits());
        let ra = reciprocal(c);
        let (rb, rc) = c.read(Op::Rxyh);
        if fast {
            let (_, rb) = umull(ra, rb);
            c.write(Op::Wxfd, rb, rb);
        } else {
            let (_, mut ra) = umull(ra, rb);
            ra |= ra >> 24;
            ra &= !(ra >> 25);
            ra &= !15;
            let rc = rc >> 7;
            let rd = ra.wrapping_mul(rc);
            let rd = (rb << 22).wrapping_sub(rd);
            let ra = ra.wrapping_sub(rd >> 31);
            c.write(Op::Wxfd, ra, ra);
        }
        c.cdp(Op::Nrdf);
        f32::from_bits(c.read(Op::Rdfd).0)
    }

    /// What both square roots start with: `(rc, rd, ra, rb)` — the refined
    /// reciprocal root, the radicand's high word, and their product.
    fn root(c: &mut Cp) -> (u32, u32, u32, u32) {
        c.cdp(Op::Sqr0);
        let (rc, rd) = c.read(Op::Rxmq);
        let (_, rb) = umull(rc, rc);
        let (_, rb) = umull(rb, rd);
        let rb = (rb << 3).wrapping_sub(0x8000_0000);
        let rc = smmlsr(rc, rc, rb);
        let (_, rb) = umull(rc, rc);
        let (ra, rb) = umull(rb, rd);
        // movs ra, ra, lsr #28 ; adc rb, ra, rb, lsl #4
        let carry = (ra >> 27) & 1;
        let rb = (ra >> 28).wrapping_add(rb << 4).wrapping_add(carry);
        let ra = smmulr(rb, rc);
        let rc = rc.wrapping_sub(asr(ra, 1));
        let (ra, rb) = umull(rc, rd);
        (rc, rd, ra, rb)
    }

    pub(super) fn fsqrt(c: &mut Cp, x: f32, fast: bool) -> f32 {
        c.write(Op::Wxyu, x.to_bits(), x.to_bits());
        let (_, rd, mut ra, mut rb) = root(c);
        if !fast {
            rb |= 63;
            ra = rb >> 5;
            ra = ra.wrapping_mul(ra);
            ra = (rd << 18).wrapping_sub(ra);
            rb &= !(ra >> 26);
        }
        c.write(Op::Wxfq, ra, rb);
        c.cdp(Op::Nrdf);
        f32::from_bits(c.read(Op::Rdfq).0)
    }

    pub(super) fn fcmp(c: &mut Cp, x: f32, y: f32) -> u32 {
        c.write(Op::Wxyu, x.to_bits(), y.to_bits());
        c.cdp(Op::Add0);
        c.read(Op::Rcmp).0
    }

    pub(super) fn dadd(c: &mut Cp, x: f64, y: f64) -> f64 {
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        c.write(Op::Wxup, xl, xh);
        c.write(Op::Wyup, yl, yh);
        c.cdp(Op::Add0);
        c.cdp(Op::Add1);
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rdda))
    }

    pub(super) fn dsub(c: &mut Cp, x: f64, y: f64) -> f64 {
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        c.write(Op::Wxup, xl, xh);
        c.write(Op::Wyup, yl, yh);
        c.cdp(Op::Add0);
        c.cdp(Op::Sub1);
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rdds))
    }

    pub(super) fn dmul(c: &mut Cp, x: f64, y: f64) -> f64 {
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        c.write(Op::Wxup, xl, xh);
        c.write(Op::Wyup, yl, yh);
        let (ra, rb) = c.read(Op::Rxms(0));
        let (rc, rd) = c.read(Op::Ryms(0));
        let (re, rf) = umull(ra, rc);
        let rg = 0;
        let (rf, rg) = umlal(rf, rg, ra, rd);
        let (rf, rg) = umlal(rf, rg, rb, rc);
        c.write(Op::Wxms, re, rf);
        let re = 0;
        let (rg, re) = umlal(rg, re, rb, rd);
        c.write(Op::Wxmo, rg, re);
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rddm))
    }

    pub(super) fn ddiv(c: &mut Cp, x: f64, y: f64, fast: bool) -> f64 {
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        c.write(Op::Wxup, xl, xh);
        c.write(Op::Wyup, yl, yh);
        let ra = reciprocal(c);
        let re = ra.wrapping_sub(ra >> 31);
        let (_, rd) = c.read(Op::Rxms(0));
        let rb = smmulr(re, rd);
        let (rc, rd) = c.read(Op::Ryms(1));
        let (_, ra) = umull(rb, rc);
        let ra = rb.wrapping_mul(rd).wrapping_add(ra);
        let (rc, _) = c.read(Op::Rxms(4));
        let ra = rc.wrapping_sub(ra);
        let rc = smmulr(ra, re);
        let rd = rb >> 4;
        // adds ra, rc, rb, lsl #28 ; adc rb, rd, rc, asr #31
        let (mut ra, carry) = rc.overflowing_add(rb << 28);
        let rb = rd.wrapping_add(asr(rc, 31)).wrapping_add(u32::from(carry));
        if !fast {
            ra |= rb >> 21;
            ra &= !(rb >> 22);
            ra &= !7;
            let (rc, _) = c.read(Op::Ryms(7));
            let (_, re) = umull(ra, rc);
            let (rc, rd) = c.read(Op::Ryms(7));
            let re = ra.wrapping_mul(rd).wrapping_add(re);
            let re = rb.wrapping_mul(rc).wrapping_add(re);
            let (rc, _) = c.read(Op::Rxms(0));
            let re = re.wrapping_sub(rc << 18);
            ra |= re >> 29;
            ra = ra.wrapping_sub(1);
        }
        c.write(Op::Wxdd, ra, rb);
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rddd))
    }

    pub(super) fn dsqrt(c: &mut Cp, x: f64, fast: bool) -> f64 {
        let (xl, xh) = halves(x);
        c.write(Op::Wxup, xl, xh);
        let (rc, _, _, rb) = root(c);
        let rb = rb >> 1;
        let (rd, _) = umull(rb, rb);
        let (ra, _) = c.read(Op::Rxms(6));
        if fast {
            let ra = ra.wrapping_sub(rd);
            let ra = smmulr(ra, rc);
            let rb = rb.wrapping_add(asr(ra, 28));
            let ra = ra << 4;
            c.write(Op::Wxdq, ra, rb);
        } else {
            let rd = ra.wrapping_sub(rd);
            let rd = smmulr(rd, rc);
            let rb = rb.wrapping_add(asr(rd, 28));
            let mut rd = rd << 4;
            rd &= !255;
            rd |= 128;
            let (_, rc) = umull(rd, rd);
            let re = rb.wrapping_mul(rb);
            let (rc, re) = umlal(rc, re, rb, rd);
            let (_, re) = umlal(rc, re, rb, rd);
            let re = re.wrapping_sub(ra);
            rd |= re >> 24;
            rd = rd.wrapping_sub(11);
            c.write(Op::Wxdq, rd, rb);
        }
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rddq))
    }

    pub(super) fn dcmp(c: &mut Cp, x: f64, y: f64) -> u32 {
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        c.write(Op::Wxup, xl, xh);
        c.write(Op::Wyup, yl, yh);
        c.cdp(Op::Add0);
        c.read(Op::Rcmp).0
    }

    pub(super) fn float2double(c: &mut Cp, x: f32) -> f64 {
        c.write(Op::Wxyu, x.to_bits(), x.to_bits());
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rddg))
    }

    pub(super) fn double2float(c: &mut Cp, x: f64) -> f32 {
        let (xl, xh) = halves(x);
        c.write(Op::Wxup, xl, xh);
        c.cdp(Op::Nrdf);
        f32::from_bits(c.read(Op::Rdfg).0)
    }

    pub(super) fn int2double(c: &mut Cp, x: u32, signed: bool) -> f64 {
        c.write(if signed { Op::Wxic } else { Op::Wxuc }, x, x);
        c.cdp(Op::Add0);
        c.cdp(Op::Sub1);
        c.cdp(Op::Nrdd);
        f64::from_bits(c.read64(Op::Rdds))
    }

    pub(super) fn int2float(c: &mut Cp, x: u32, signed: bool) -> f32 {
        c.write(if signed { Op::Wxic } else { Op::Wxuc }, x, x);
        c.cdp(Op::Add0);
        c.cdp(Op::Sub1);
        c.cdp(Op::Nrdf);
        f32::from_bits(c.read(Op::Rdfs).0)
    }

    /// `dcp_double2int_m` and its `uint`, `_r` variants.
    pub(super) fn double2int(c: &mut Cp, x: f64, signed: bool, round: bool) -> u32 {
        let (xl, xh) = halves(x);
        c.write(Op::Wxdc, xl, xh);
        to_int(c, signed, round)
    }

    pub(super) fn float2int(c: &mut Cp, x: f32, signed: bool, round: bool) -> u32 {
        c.write(Op::Wxfc, x.to_bits(), x.to_bits());
        to_int(c, signed, round)
    }

    fn to_int(c: &mut Cp, signed: bool, round: bool) -> u32 {
        c.cdp(Op::Add0);
        c.cdp(Op::Add1);
        c.cdp(if round { Op::Nrdc } else { Op::Ntdc });
        c.read(if signed { Op::Rdic } else { Op::Rduc }).0
    }
}

// -- operands ----------------------------------------------------------------

/// How many random cases a test runs: `n`, times `RSEMU_DCP_STRESS` when
/// that is set (the tables were chosen against a run at 1000).
fn rounds(n: u64) -> u64 {
    // The environment is `std`'s; a `no_std` test build runs the base count.
    #[cfg(feature = "std")]
    let factor = std::env::var("RSEMU_DCP_STRESS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1);
    #[cfg(not(feature = "std"))]
    let factor = 1;
    n * factor
}

/// xorshift64*: the tests' own generator, so a failure reproduces.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }

    /// A 52-bit fraction: random, or one with a long run of zeroes or ones
    /// at the bottom, which is where rounding goes wrong.
    fn fraction(&mut self) -> u64 {
        let f = self.next() & ((1 << 52) - 1);
        let run = (1u64 << self.below(53)) - 1;
        match self.below(4) {
            0 => f & !run,
            1 => f | run,
            _ => f,
        }
    }

    /// A normal double with an unbiased exponent in `-span..=span`.
    fn double(&mut self, span: i64) -> f64 {
        let e = (1023 + self.below(2 * span as u64 + 1) as i64 - span) as u64;
        f64::from_bits(self.below(2) << 63 | e << 52 | self.fraction())
    }

    fn single(&mut self, span: i64) -> f32 {
        let e = (127 + self.below(2 * span as u64 + 1) as i64 - span) as u32;
        let f = (self.fraction() >> 29) as u32;
        f32::from_bits((self.below(2) as u32) << 31 | e << 23 | f)
    }
}

/// What the DCP makes of a host result: denormals are zeroes.
fn flush(x: f64) -> f64 {
    if x.is_subnormal() {
        0f64.copysign(x)
    } else {
        x
    }
}

fn flushf(x: f32) -> f32 {
    if x.is_subnormal() {
        0f32.copysign(x)
    } else {
        x
    }
}

#[track_caller]
fn same(got: f64, want: f64, what: &str) {
    let want = flush(want);
    assert!(
        got.to_bits() == want.to_bits() || (got.is_nan() && want.is_nan()),
        "{what}: got {:#018x} ({got:e}), want {:#018x} ({want:e})",
        got.to_bits(),
        want.to_bits()
    );
}

#[track_caller]
fn samef(got: f32, want: f32, what: &str) {
    let want = flushf(want);
    assert!(
        got.to_bits() == want.to_bits() || (got.is_nan() && want.is_nan()),
        "{what}: got {:#010x} ({got:e}), want {:#010x} ({want:e})",
        got.to_bits(),
        want.to_bits()
    );
}

/// What a `_fast` operation promises: the special values exactly, and
/// anything else within a unit in the last place.
#[track_caller]
fn near(got: f64, want: f64, what: &str) {
    let want = flush(want);
    if want.is_finite() && want != 0.0 {
        assert!(ulps(got, want) <= 1, "{what}: got {got:e}, want {want:e}");
    } else {
        same(got, want, what);
    }
}

/// How many units in the last place apart two finite doubles of one sign
/// are.
fn ulps(a: f64, b: f64) -> u64 {
    a.to_bits().abs_diff(b.to_bits())
}

const SPECIALS: [f64; 14] = [
    0.0,
    -0.0,
    1.0,
    -1.0,
    1.5,
    -2.75,
    f64::INFINITY,
    f64::NEG_INFINITY,
    f64::NAN,
    f64::MAX,
    f64::MIN_POSITIVE,
    -f64::MIN_POSITIVE,
    4.9e-324,
    -2.5e-310,
];

const SPECIALS_F: [f32; 12] = [
    0.0,
    -0.0,
    1.0,
    -1.0,
    3.25,
    f32::INFINITY,
    f32::NEG_INFINITY,
    f32::NAN,
    f32::MAX,
    f32::MIN_POSITIVE,
    1e-45,
    -5e-39,
];

/// A denormal operand is a zero of its sign before the operation.
fn fl(x: f64) -> f64 {
    flush(x)
}

fn flf(x: f32) -> f32 {
    flushf(x)
}

// -- double arithmetic -------------------------------------------------------

#[test]
fn add_and_subtract_round_correctly() {
    let mut c = Cp::new();
    let mut rng = Rng(0x1234_5678_9abc_def1);
    for i in 0..rounds(40_000) {
        let x = rng.double(80);
        // Mostly close in magnitude, where alignment and cancellation are.
        let y = if i % 4 == 0 {
            rng.double(80)
        } else {
            let e = ((x.to_bits() >> 52) & 0x7ff) as i64 + rng.below(141) as i64 - 70;
            f64::from_bits(rng.below(2) << 63 | (e as u64) << 52 | rng.fraction())
        };
        same(canned::dadd(&mut c, x, y), x + y, &format!("{x:e} + {y:e}"));
        same(canned::dsub(&mut c, x, y), x - y, &format!("{x:e} - {y:e}"));
        assert!(!c.engaged());
    }
}

#[test]
fn add_and_subtract_handle_ties_cancellation_and_the_far_apart() {
    let mut c = Cp::new();
    let ulp = f64::EPSILON;
    let cases = [
        (1.0, ulp / 2.0),             // a tie: to even, down
        (1.0 + ulp, ulp / 2.0),       // a tie: to even, up
        (1.0, ulp / 2.0 + ulp / 8.0), // just past a tie
        (1.0, ulp * 0.499_999),
        (1.0, -ulp / 4.0), // a tie below a power of two
        (1.0, -ulp / 2.0),
        (1.0, -1.0),
        (1.0, -(1.0 - ulp / 2.0)), // one bit survives
        (1e300, 1e-300),           // further apart than the shifter reaches
        (-1e300, 1e-300),
        (1e-300, -1e300),
        (f64::MAX, f64::MAX), // overflow
        (f64::MAX, f64::MAX * ulp / 4.0),
        (f64::MAX, f64::MAX * ulp / 2.0), // rounds up into infinity
        (f64::MIN_POSITIVE * 2.0, -f64::MIN_POSITIVE), // lands on the smallest normal
        (f64::MIN_POSITIVE * 1.5, -f64::MIN_POSITIVE), // lands below it: zero
        (3.0, 5.0),
        (0.1, 0.2),
    ];
    for (x, y) in cases {
        for (x, y) in [(x, y), (-x, -y), (y, x)] {
            same(canned::dadd(&mut c, x, y), x + y, &format!("{x:e} + {y:e}"));
            same(canned::dsub(&mut c, x, y), x - y, &format!("{x:e} - {y:e}"));
        }
    }
}

#[test]
fn every_pairing_of_special_values_follows_ieee_754() {
    let mut c = Cp::new();
    for x in SPECIALS {
        for y in SPECIALS {
            let (fx, fy) = (fl(x), fl(y));
            let at = format!("{x:e}, {y:e}");
            same(canned::dadd(&mut c, x, y), fx + fy, &format!("add {at}"));
            same(canned::dsub(&mut c, x, y), fx - fy, &format!("sub {at}"));
            same(canned::dmul(&mut c, x, y), fx * fy, &format!("mul {at}"));
            same(
                canned::ddiv(&mut c, x, y, false),
                fx / fy,
                &format!("div {at}"),
            );
            near(
                canned::ddiv(&mut c, x, y, true),
                fx / fy,
                &format!("div_fast {at}"),
            );
        }
        let root = fl(x).sqrt();
        same(canned::dsqrt(&mut c, x, false), root, &format!("sqrt {x:e}"));
        near(canned::dsqrt(&mut c, x, true), root, &format!("sqrt_fast {x:e}"));
    }
    // The zero an addition of zeroes returns is the one both agree on.
    assert_eq!(canned::dadd(&mut c, -0.0, -0.0).to_bits(), 1 << 63);
    assert_eq!(canned::dadd(&mut c, -0.0, 0.0).to_bits(), 0);
    assert_eq!(canned::dsub(&mut c, -0.0, 0.0).to_bits(), 1 << 63);
    assert_eq!(canned::dsub(&mut c, 0.0, 0.0).to_bits(), 0);
    assert_eq!(canned::dsqrt(&mut c, -0.0, false).to_bits(), 1 << 63);
    // The NaN is the positive quiet one.
    assert_eq!(
        canned::dsub(&mut c, f64::INFINITY, f64::INFINITY).to_bits(),
        NAN_D
    );
    assert_eq!(canned::fmul(&mut c, 0.0, f32::INFINITY).to_bits(), NAN_F);
}

#[test]
fn multiply_rounds_correctly() {
    let mut c = Cp::new();
    let mut rng = Rng(0xfeed_face_cafe_beef);
    for _ in 0..rounds(40_000) {
        let (x, y) = (rng.double(400), rng.double(400));
        same(canned::dmul(&mut c, x, y), x * y, &format!("{x:e} * {y:e}"));
    }
    let ulp = f64::EPSILON;
    for (x, y) in [
        (1.0 + ulp, 1.0 + ulp),
        (1.0 + ulp, 1.0 - ulp / 2.0),
        (1.5, 1.0 + ulp), // a tie
        (3.0, 1.0 + ulp),
        (f64::MAX, 2.0),
        (f64::MAX, 1.0 + ulp),
        (1e-200, 1e-200),
        (f64::MIN_POSITIVE, 0.5),
        (f64::MIN_POSITIVE, 1.0),
        (f64::MIN_POSITIVE * 4.0, 0.25),
        (134_217_729.0, 134_217_729.0),
    ] {
        same(canned::dmul(&mut c, x, y), x * y, &format!("{x:e} * {y:e}"));
        same(canned::dmul(&mut c, -x, y), -x * y, &format!("-{x:e} * {y:e}"));
    }
}

/// Divisors on and beside every boundary of the reciprocal table.
fn divisors() -> Vec<f64> {
    let mut out = Vec::new();
    for i in 0..=256u64 {
        for delta in [-2i64, -1, 0, 1, 2] {
            let bits = ((1023u64 << 52) + (i << 44)).wrapping_add_signed(delta);
            out.push(f64::from_bits(bits));
        }
    }
    out
}

#[test]
fn divide_rounds_correctly() {
    let mut c = Cp::new();
    let mut rng = Rng(0x0dd_ba11_0123_4567);
    let mut off = 0u32;
    for _ in 0..rounds(40_000) {
        let (x, y) = (rng.double(300), rng.double(300));
        let want = x / y;
        same(canned::ddiv(&mut c, x, y, false), want, &format!("{x:e} / {y:e}"));
        let fast = canned::ddiv(&mut c, x, y, true);
        assert!(ulps(fast, want) <= 1, "{x:e} / {y:e}: fast gave {fast:e}");
        off += u32::from(fast != want);
    }
    // "These do not always give correctly rounded results": mostly they do.
    assert!(off < rounds(2_000) as u32, "{off} fast quotients were an ulp out");
    for y in divisors() {
        for x in [1.0, 1.5, 1.999_999_999_999_999_8, 3.0, 1e10, y, y * 3.0] {
            same(canned::ddiv(&mut c, x, y, false), x / y, &format!("{x:e} / {y:e}"));
            assert!(ulps(canned::ddiv(&mut c, x, y, true), x / y) <= 1);
        }
    }
    for (x, y) in [
        (1.0, 3.0),
        (2.0, 3.0),
        (1.0, 10.0),
        (f64::MAX, 0.5),
        (f64::MAX, f64::MIN_POSITIVE),
        (f64::MIN_POSITIVE, 2.0),
        (f64::MIN_POSITIVE, f64::MAX),
        (1e-300, 1e300),
        (-7.0, 7.0),
    ] {
        same(canned::ddiv(&mut c, x, y, false), x / y, &format!("{x:e} / {y:e}"));
    }
}

/// Radicands on and beside every boundary of the root table, in both
/// exponent parities.
fn radicands() -> Vec<f64> {
    let mut out = Vec::new();
    for e in [1023u64, 1024, 1000, 1101] {
        for i in 0..=256u64 {
            for delta in [-2i64, -1, 0, 1, 2] {
                let bits = ((e << 52) + (i << 44)).wrapping_add_signed(delta);
                out.push(f64::from_bits(bits));
            }
        }
        // The ends of the table, where the estimate is at its worst: the
        // first few thousand radicands above 1 (or 2) and below 4 (or 2).
        for step in 0..4_000u64 {
            out.push(f64::from_bits((e << 52) + step));
            out.push(f64::from_bits((e << 52) - 1 - step));
            out.push(f64::from_bits((e << 52) + (step << 40)));
            out.push(f64::from_bits((e << 52) - 1 - (step << 40)));
        }
    }
    out
}

#[test]
fn square_root_rounds_correctly() {
    let mut c = Cp::new();
    let mut rng = Rng(0x5eed_5eed_5eed_5eed);
    let mut off = 0u32;
    for _ in 0..rounds(40_000) {
        let x = rng.double(600).abs();
        let want = x.sqrt();
        same(canned::dsqrt(&mut c, x, false), want, &format!("sqrt {x:e}"));
        let fast = canned::dsqrt(&mut c, x, true);
        assert!(ulps(fast, want) <= 1, "sqrt {x:e}: fast gave {fast:e}");
        off += u32::from(fast != want);
    }
    assert!(off < rounds(2_000) as u32, "{off} fast roots were an ulp out");
    for x in radicands() {
        same(canned::dsqrt(&mut c, x, false), x.sqrt(), &format!("sqrt {x:e}"));
        assert!(ulps(canned::dsqrt(&mut c, x, true), x.sqrt()) <= 1, "{x:e}");
    }
    // Perfect squares, and their neighbours.
    for n in 1..2_000u32 {
        let x = f64::from(n) * f64::from(n);
        assert_eq!(canned::dsqrt(&mut c, x, false), f64::from(n));
        assert_eq!(canned::dsqrt(&mut c, x, true), f64::from(n));
        let above = f64::from_bits(x.to_bits() + 1);
        same(canned::dsqrt(&mut c, above, false), above.sqrt(), "above a square");
    }
    for x in [f64::MAX, f64::MIN_POSITIVE, 2.0, 0.5, 1e-300, 1e300] {
        same(canned::dsqrt(&mut c, x, false), x.sqrt(), &format!("sqrt {x:e}"));
    }
}

#[test]
fn the_normaliser_takes_a_product_with_its_leading_one_anywhere() {
    // What `fma` relies on: after `WXUP`/`WYUP`, `WXMS` and `WXMO` accept any
    // Q124 magnitude from 2⁻⁴ up to 16 as "the product", and `NRDD` rounds
    // it.
    let mut c = Cp::new();
    let mut rng = Rng(0xabcd_ef01_2345_6789);
    for _ in 0..rounds(20_000) {
        let (x, y) = (rng.double(50), rng.double(50));
        let top = 56 + rng.below(8);
        let high = (rng.next() | 1 << 63) >> (63 - top);
        let low = match rng.below(3) {
            0 => 0,
            1 => 1 << rng.below(64),
            _ => rng.next(),
        };
        // Sometimes exactly half way.
        let high = if rng.below(4) == 0 {
            (high >> (top - 53) | 1) << (top - 53)
        } else {
            high
        };
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        c.write(Op::Wxup, xl, xh);
        c.write(Op::Wyup, yl, yh);
        c.write(Op::Wxms, low as u32, (low >> 32) as u32);
        c.write(Op::Wxmo, high as u32, (high >> 32) as u32);
        c.cdp(Op::Nrdd);
        let got = f64::from_bits(c.read64(Op::Rddm));
        // The host rounds a `u128` to nearest-even; the scaling is exact.
        let magnitude = (u128::from(high) << 64 | u128::from(low)) as f64;
        let scale = |v: f64, e: i32| v * 2f64.powi(e);
        let e = ((x.to_bits() >> 52) & 0x7ff) as i32 + ((y.to_bits() >> 52) & 0x7ff) as i32 - 2046;
        let want = scale(magnitude, e - 124) * (x * y).signum();
        same(got, want, &format!("{high:#x}:{low:#x} at 2^{e}"));
    }
}

// -- single precision --------------------------------------------------------

#[test]
fn single_precision_arithmetic_rounds_correctly() {
    let mut c = Cp::new();
    let mut rng = Rng(0x0f10_a7f1_0a7f_10a7);
    let mut off = 0u32;
    for i in 0..rounds(40_000) {
        let x = rng.single(40);
        let y = if i % 3 == 0 {
            rng.single(40)
        } else {
            let e = ((x.to_bits() >> 23) & 0xff) as i64 + rng.below(61) as i64 - 30;
            let f = (rng.fraction() >> 29) as u32;
            f32::from_bits((rng.below(2) as u32) << 31 | (e as u32) << 23 | f)
        };
        let at = format!("{x:e}, {y:e}");
        samef(canned::fadd(&mut c, x, y), x + y, &format!("add {at}"));
        samef(canned::fsub(&mut c, x, y), x - y, &format!("sub {at}"));
        samef(canned::fmul(&mut c, x, y), x * y, &format!("mul {at}"));
        samef(canned::fdiv(&mut c, x, y, false), x / y, &format!("div {at}"));
        let fast = canned::fdiv(&mut c, x, y, true);
        assert!(fast.to_bits().abs_diff((x / y).to_bits()) <= 1, "div_fast {at}");
        off += u32::from(fast != x / y);
        let x = x.abs();
        samef(canned::fsqrt(&mut c, x, false), x.sqrt(), &format!("sqrt {x:e}"));
        let fast = canned::fsqrt(&mut c, x, true);
        assert!(fast.to_bits().abs_diff(x.sqrt().to_bits()) <= 1, "sqrt_fast {x:e}");
        off += u32::from(fast != x.sqrt());
        // The exact product, as a double.
        same(
            canned::fxprod(&mut c, x, y),
            f64::from(x) * f64::from(y),
            &format!("xprod {at}"),
        );
    }
    assert!(off < rounds(4_000) as u32, "{off} fast results were an ulp out");
    for x in SPECIALS_F {
        for y in SPECIALS_F {
            let (fx, fy) = (flf(x), flf(y));
            let at = format!("{x:e}, {y:e}");
            samef(canned::fadd(&mut c, x, y), fx + fy, &format!("add {at}"));
            samef(canned::fsub(&mut c, x, y), fx - fy, &format!("sub {at}"));
            samef(canned::fmul(&mut c, x, y), fx * fy, &format!("mul {at}"));
            samef(canned::fdiv(&mut c, x, y, false), fx / fy, &format!("div {at}"));
        }
        samef(canned::fsqrt(&mut c, x, false), flf(x).sqrt(), &format!("sqrt {x:e}"));
    }
    // Every single-precision square root of a small integer.
    for n in 1..4_000u32 {
        let x = n as f32;
        samef(canned::fsqrt(&mut c, x, false), x.sqrt(), &format!("sqrt {n}"));
    }
}

// -- comparison --------------------------------------------------------------

const N: u32 = 1 << 31;
const Z: u32 = 1 << 30;
const C: u32 = 1 << 29;
const V: u32 = 1 << 28;

#[test]
fn rcmp_is_the_flags_of_a_comparison() {
    let mut c = Cp::new();
    let mut rng = Rng(0xc0ffee);
    let check = |c: &mut Cp, x: f64, y: f64| {
        let flags = canned::dcmp(c, x, y);
        // `ADD0` engaged the coprocessor and `RCMP` reports that in N.
        assert_eq!(flags & N, N);
        let want = match fl(x).partial_cmp(&fl(y)) {
            None => V,
            Some(Ordering::Equal) => Z | C,
            Some(Ordering::Greater) => C,
            Some(Ordering::Less) => 0,
        };
        assert_eq!(flags & !N, want, "{x:e} ? {y:e}");
        assert!(!c.engaged());
    };
    for x in SPECIALS {
        for y in SPECIALS {
            check(&mut c, x, y);
        }
    }
    for _ in 0..rounds(20_000) {
        let x = rng.double(3);
        let y = match rng.below(4) {
            0 => x,
            1 => -x,
            2 => f64::from_bits(x.to_bits() ^ 1),
            _ => rng.double(3),
        };
        check(&mut c, x, y);
    }
    // And for singles.
    for x in SPECIALS_F {
        for y in SPECIALS_F {
            let want = match flf(x).partial_cmp(&flf(y)) {
                None => V,
                Some(Ordering::Equal) => Z | C,
                Some(Ordering::Greater) => C,
                Some(Ordering::Less) => 0,
            };
            assert_eq!(canned::fcmp(&mut c, x, y) & !N, want, "{x:e} ? {y:e}");
        }
    }
}

#[test]
fn rxvd_classifies_x() {
    let mut c = Cp::new();
    let mut classify = |x: f64| {
        let (lo, hi) = halves(x);
        c.write(Op::Wxup, lo, hi);
        let flags = c.read(Op::Rxvd).0;
        assert!(!c.engaged());
        (flags >> 28) as u8
    };
    assert_eq!(classify(1.0), 0);
    assert_eq!(classify(-1.0), F_SIGN);
    assert_eq!(classify(0.0), F_ZERO);
    assert_eq!(classify(-0.0), F_SIGN | F_ZERO);
    assert_eq!(classify(4.9e-324), F_ZERO, "a denormal is a zero");
    assert_eq!(classify(f64::INFINITY), F_INF);
    assert_eq!(classify(f64::NEG_INFINITY), F_SIGN | F_INF);
    assert_eq!(classify(f64::NAN), F_NAN);
}

// -- conversions -------------------------------------------------------------

#[test]
fn integers_convert_to_floating_point() {
    let mut c = Cp::new();
    let mut rng = Rng(0x1ee7);
    let mut check = |n: u32| {
        assert_eq!(canned::int2double(&mut c, n, true), f64::from(n as i32), "{n:#x}");
        assert_eq!(canned::int2double(&mut c, n, false), f64::from(n), "{n:#x}");
        assert_eq!(
            canned::int2float(&mut c, n, true).to_bits(),
            (n as i32 as f32).to_bits(),
            "{n:#x}"
        );
        assert_eq!(
            canned::int2float(&mut c, n, false).to_bits(),
            (n as f32).to_bits(),
            "{n:#x}"
        );
    };
    for n in [
        0,
        1,
        2,
        3,
        0x7fff_ffff,
        0x8000_0000,
        0x8000_0001,
        0xffff_ffff,
        0xffff_fffe,
        0x0100_0001, // a single-precision tie
        0x0100_0003,
        0x0300_0002,
        0xffff_ff80,
        0xffff_ff7f,
        0x7fff_ffc0,
    ] {
        check(n);
    }
    for _ in 0..rounds(20_000) {
        let n = rng.next() as u32 >> rng.below(32);
        check(n);
        check(n.wrapping_neg());
    }
    // Zero is +0.
    assert_eq!(canned::int2double(&mut c, 0, true).to_bits(), 0);
}

#[test]
fn floating_point_converts_to_integers_saturating() {
    let mut c = Cp::new();
    let mut rng = Rng(0x7e57_7e57);
    let mut check = |x: f64| {
        let at = format!("{x:e}");
        assert_eq!(canned::double2int(&mut c, x, true, false), x as i32 as u32, "int {at}");
        assert_eq!(canned::double2int(&mut c, x, false, false), x as u32, "uint {at}");
        let r = x.round_ties_even();
        assert_eq!(canned::double2int(&mut c, x, true, true), r as i32 as u32, "int_r {at}");
        assert_eq!(canned::double2int(&mut c, x, false, true), r as u32, "uint_r {at}");
        let f = x as f32;
        assert_eq!(canned::float2int(&mut c, f, true, false), f as i32 as u32, "f int {at}");
        assert_eq!(canned::float2int(&mut c, f, false, false), f as u32, "f uint {at}");
    };
    for x in [
        0.0,
        -0.0,
        0.25,
        0.5,
        0.75,
        1.0,
        1.5,
        2.5,
        3.5,
        0.999_999_999_999_999_9,
        1e-300,
        4.9e-324,
        2_147_483_646.5,
        2_147_483_647.0,
        2_147_483_647.5,
        2_147_483_648.0,
        2_147_483_648.5,
        4_294_967_294.5,
        4_294_967_295.0,
        4_294_967_295.5,
        4_294_967_296.0,
        4_503_599_627_370_496.0,
        4_503_603_922_337_792.0, // 2⁵²+2³², the constant itself
        9.3e18,
        1e19,
        1e300,
        f64::MAX,
        f64::INFINITY,
    ] {
        check(x);
        check(-x);
    }
    for _ in 0..rounds(40_000) {
        let e = (1023 + rng.below(70) as i64 - 20) as u64;
        check(f64::from_bits(rng.below(2) << 63 | e << 52 | rng.fraction()));
    }
    // A NaN goes by its sign, as an infinity does: what pico-sdk's own
    // software conversions do with one.
    assert_eq!(canned::double2int(&mut c, f64::NAN, true, false), 0x7fff_ffff);
    assert_eq!(canned::double2int(&mut c, -f64::NAN, true, false), 0x8000_0000);
    assert_eq!(canned::double2int(&mut c, f64::NAN, false, false), 0xffff_ffff);
    assert_eq!(canned::double2int(&mut c, -f64::NAN, false, false), 0);
}

#[test]
fn the_two_precisions_convert_to_each_other() {
    let mut c = Cp::new();
    let mut rng = Rng(0xd0_0b1e);
    for _ in 0..rounds(40_000) {
        let x = rng.double(140);
        samef(canned::double2float(&mut c, x), x as f32, &format!("{x:e}"));
        let f = rng.single(100);
        same(canned::float2double(&mut c, f), f64::from(f), &format!("{f:e}"));
    }
    for x in SPECIALS {
        let want = fl(x) as f32;
        // The host rounds into the single denormals; the DCP flushes.
        let want = if want.is_subnormal() { 0f32.copysign(want) } else { want };
        samef(canned::double2float(&mut c, x), want, &format!("{x:e}"));
    }
    for x in [
        3.402_823_5e38_f64,
        3.402_823_6e38,
        3.402_823_7e38,
        1e39,
        1.0 + 2f64.powi(-24), // a tie: to even
        1.0 + 3.0 * 2f64.powi(-24),
        1.0 + 2f64.powi(-24) + 2f64.powi(-50),
        1e-40,
        -1e-40,
        f64::from(f32::MIN_POSITIVE),
        f64::from(f32::MIN_POSITIVE) * 0.75,
    ] {
        samef(canned::double2float(&mut c, x), x as f32, &format!("{x:e}"));
    }
    assert_eq!(canned::double2float(&mut c, 3.402_823_7e38), f32::INFINITY);
    assert_eq!(canned::double2float(&mut c, 1.0 + 2f64.powi(-24)), 1.0);
    for f in SPECIALS_F {
        same(canned::float2double(&mut c, f), f64::from(flf(f)), &format!("{f:e}"));
    }
}

// -- state -------------------------------------------------------------------

#[test]
fn an_interrupted_sequence_resumes_from_its_saved_state() {
    let mut rng = Rng(0x5a5e);
    for step in 0..5 {
        let (x, y) = (rng.double(20), rng.double(20));
        let mut c = Cp::new();
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        // A `dsub`, interrupted after `step` of its instructions.
        let body: [&dyn Fn(&mut Cp); 5] = [
            &|c| c.write(Op::Wxup, xl, xh),
            &|c| c.write(Op::Wyup, yl, yh),
            &|c| c.cdp(Op::Add0),
            &|c| c.cdp(Op::Sub1),
            &|c| c.cdp(Op::Nrdd),
        ];
        for f in &body[..step] {
            f(&mut c);
        }
        // The handler: `PCMP; bmi` finds it engaged (once anything has run)...
        let engaged = c.peek(Op::Rcmp) as u32 & N != 0;
        assert_eq!(engaged, step > 0);
        // ...saves (`PXMD`, `PYMD`, `REFD`)...
        let saved = [c.peek(Op::Rxmd), c.peek(Op::Rymd), c.read64(Op::Refd)];
        assert_eq!(c.engaged(), engaged, "REFD is its own peek");
        // ...does arithmetic of its own...
        same(canned::ddiv(&mut c, 355.0, 113.0, false), 355.0 / 113.0, "handler");
        assert!(!c.engaged());
        // ...and restores (`WXMD`, `WYMD`, `WEFD`).
        c.write(Op::Wxmd, saved[0] as u32, (saved[0] >> 32) as u32);
        c.write(Op::Wymd, saved[1] as u32, (saved[1] >> 32) as u32);
        c.write(Op::Wefd, saved[2] as u32, (saved[2] >> 32) as u32);
        assert_eq!(c.engaged(), engaged);
        for f in &body[step..] {
            f(&mut c);
        }
        same(f64::from_bits(c.read64(Op::Rdds)), x - y, "resumed");
    }
}

#[test]
fn the_saved_state_carries_the_flags_where_fma_looks_for_them() {
    // `double_fma_dcp.S` ORs the two words of `PEFD` and tests 0x70000000:
    // "were any of the arguments zero/inf/NaN?"
    let mut c = Cp::new();
    let mut flags = |x: f64, y: f64| {
        let ((xl, xh), (yl, yh)) = (halves(x), halves(y));
        c.write(Op::Wxup, xl, xh);
        c.write(Op::Wyup, yl, yh);
        let word = c.peek(Op::Refd);
        (word as u32 & 0xf000_0000, (word >> 32) as u32 & 0xf000_0000)
    };
    assert_eq!(flags(1.0, 2.0), (0, 0));
    assert_eq!(flags(-1.0, 2.0), (0x8000_0000, 0));
    assert_eq!(flags(0.0, -2.0), (0x4000_0000, 0x8000_0000));
    assert_eq!(flags(1.0, f64::NEG_INFINITY), (0, 0xa000_0000));
    assert_eq!(flags(f64::NAN, 0.0), (0x1000_0000, 0x4000_0000));
}

#[test]
fn engaged_is_set_inside_a_sequence_and_cleared_at_its_end() {
    let mut c = Cp::new();
    assert!(!c.engaged());
    c.write(Op::Wxup, 0, 0x3ff0_0000);
    assert!(c.engaged(), "a write engages");
    // A mid-sequence read keeps it engaged; the multiply depends on that.
    c.read(Op::Rxms(0));
    assert!(c.engaged());
    assert_eq!(c.peek(Op::Rdda), 0x3ff0_0000_0000_0000, "a peek reads");
    assert!(c.engaged(), "and leaves it engaged");
    c.read(Op::Rdda);
    assert!(!c.engaged(), "the read ends the sequence");
    c.cdp(Op::Add0);
    assert!(c.engaged());
    c.read(Op::Rxmd);
    assert!(c.engaged(), "RXMD is PXMD");
    c.read(Op::Rymd);
    assert!(!c.engaged(), "RYMD clears it");
    c.cdp(Op::Norm);
    c.cdp(Op::Init);
    assert_eq!(c.0, Engine::default(), "INIT zeroes everything");
    // What pico-sdk's start-up does to a coprocessor it has never used.
    assert_eq!(c.read(Op::Rcmp).0, 0);
}

// -- the device --------------------------------------------------------------

fn mcrr(opc1: u8, crm: u8) -> Encoding {
    Encoding {
        form: Form::Mcrr,
        opc1,
        opc2: 0,
        crn: 0,
        crm,
        crd: 0,
    }
}

fn mrrc(opc1: u8, crm: u8) -> Encoding {
    Encoding {
        form: Form::Mrrc,
        ..mcrr(opc1, crm)
    }
}

fn mrc(crm: u8, opc2: u8) -> Encoding {
    Encoding {
        form: Form::Mrc,
        opc2,
        ..mcrr(0, crm)
    }
}

fn cdp(opc1: u8, crm: u8, opc2: u8) -> Encoding {
    Encoding {
        form: Form::Cdp,
        opc2,
        ..mcrr(opc1, crm)
    }
}

#[test]
fn every_mnemonic_decodes_from_its_encoding() {
    // `dcp_instr.inc.S`, line by line.
    let table = [
        (cdp(0, 0, 0), Op::Init),
        (cdp(0, 1, 0), Op::Add0),
        (cdp(1, 1, 0), Op::Add1),
        (cdp(1, 1, 1), Op::Sub1),
        (cdp(2, 1, 0), Op::Sqr0),
        (cdp(8, 2, 0), Op::Norm),
        (cdp(8, 2, 1), Op::Nrdf),
        (cdp(8, 0, 1), Op::Nrdd),
        (cdp(8, 0, 2), Op::Ntdc),
        (cdp(8, 0, 3), Op::Nrdc),
        (mcrr(0, 0), Op::Wxmd),
        (mcrr(0, 1), Op::Wymd),
        (mcrr(0, 2), Op::Wefd),
        (mcrr(1, 0), Op::Wxup),
        (mcrr(1, 1), Op::Wyup),
        (mcrr(1, 2), Op::Wxyu),
        (mcrr(2, 0), Op::Wxms),
        (mcrr(3, 0), Op::Wxmo),
        (mcrr(4, 0), Op::Wxdd),
        (mcrr(5, 0), Op::Wxdq),
        (mcrr(6, 0), Op::Wxuc),
        (mcrr(7, 0), Op::Wxic),
        (mcrr(8, 0), Op::Wxdc),
        (mcrr(9, 2), Op::Wxfc),
        (mcrr(10, 0), Op::Wxfm),
        (mcrr(11, 0), Op::Wxfd),
        (mcrr(12, 0), Op::Wxfq),
        (mrc(0, 0), Op::Rxvd),
        (mrc(0, 1), Op::Rcmp),
        (mrc(2, 0), Op::Rdfa),
        (mrc(2, 1), Op::Rdfs),
        (mrc(2, 2), Op::Rdfm),
        (mrc(2, 3), Op::Rdfd),
        (mrc(2, 4), Op::Rdfq),
        (mrc(2, 5), Op::Rdfg),
        (mrc(3, 0), Op::Rdic),
        (mrc(3, 1), Op::Rduc),
        (mrrc(0, 8), Op::Rxmd),
        (mrrc(0, 9), Op::Rymd),
        (mrrc(0, 10), Op::Refd),
        (mrrc(0, 4), Op::Rxms(0)),
        (mrrc(6, 4), Op::Rxms(6)),
        (mrrc(1, 5), Op::Ryms(1)),
        (mrrc(7, 5), Op::Ryms(7)),
        (mrrc(1, 1), Op::Rxyh),
        (mrrc(2, 1), Op::Rymr),
        (mrrc(4, 1), Op::Rxmq),
        (mrrc(1, 0), Op::Rdda),
        (mrrc(3, 0), Op::Rdds),
        (mrrc(5, 0), Op::Rddm),
        (mrrc(7, 0), Op::Rddd),
        (mrrc(9, 0), Op::Rddq),
        (mrrc(11, 0), Op::Rddg),
    ];
    for (encoding, op) in table {
        assert_eq!(Op::decode(encoding), Some(op), "{encoding:?}");
    }
    for encoding in [
        cdp(0, 2, 0),
        cdp(3, 1, 0),
        cdp(8, 0, 0),
        Encoding { crd: 1, ..cdp(0, 1, 0) },
        Encoding { crn: 1, ..cdp(0, 1, 0) },
        mcrr(13, 0),
        mcrr(2, 1),
        mcrr(9, 0),
        mrc(1, 0),
        mrc(2, 6),
        mrc(3, 2),
        Encoding { opc1: 1, ..mrc(0, 1) },
        Encoding { crn: 2, ..mrc(0, 1) },
        mrrc(0, 0),
        mrrc(2, 0),
        mrrc(3, 1),
        mrrc(0, 11),
        Encoding { form: Form::Mcr, ..mrc(0, 1) },
    ] {
        assert_eq!(Op::decode(encoding), None, "{encoding:?}");
    }
}

fn dcp() -> Dcp {
    Dcp::new(&Props::new()).unwrap()
}

#[test]
fn the_device_runs_the_datasheets_addition_through_its_encodings() {
    // Table 117, with 1.5 in r0:r1 and 2.25 in r2:r3.
    let d = dcp();
    let run = |e: Encoding, data: u64| d.execute(4, e, true, data, true).unwrap();
    run(mcrr(1, 0), 1.5f64.to_bits());
    run(mcrr(1, 1), 2.25f64.to_bits());
    run(cdp(0, 1, 0), 0);
    run(cdp(1, 1, 0), 0);
    run(cdp(8, 0, 1), 0);
    assert_eq!(d.engine(false).status & ST_ENGAGED, ST_ENGAGED);
    assert_eq!(f64::from_bits(run(mrrc(1, 0), 0)), 3.75);
    assert_eq!(d.engine(false).status & ST_ENGAGED, 0);
}

#[test]
fn each_security_state_has_its_own_instance() {
    let d = dcp();
    let one = 1f64.to_bits();
    // Secure code on CP4 is the Secure instance...
    d.execute(4, mcrr(1, 0), true, one, true).unwrap();
    assert_eq!(d.engine(false).xm, ONE);
    assert_eq!(d.engine(true), Engine::default());
    // ...and on CP5 the Non-secure one, which is CP4 to Non-secure code.
    d.execute(5, mcrr(1, 1), true, one, true).unwrap();
    assert_eq!(d.engine(true).ym, ONE);
    assert_eq!(d.engine(false).ym, 0);
    assert_eq!(d.execute(4, mrrc(0, 9), true, 0, false), Some(ONE));
    assert_eq!(d.execute(4, mrrc(0, 8), true, 0, false), Some(0));
    // CP5 is not Non-secure code's to use.
    assert_eq!(d.execute(5, mrrc(0, 9), true, 0, false), None);
    Device::reset(&d, ResetKind::Warm);
    assert_eq!(d.engine(false), Engine::default());
    assert_eq!(d.engine(true), Engine::default());
}

#[test]
fn only_the_reads_have_a_second_form() {
    let d = dcp();
    assert_eq!(d.execute(4, mrc(0, 1), false, 0, true), Some(0), "PCMP");
    assert_eq!(d.execute(4, mrrc(0, 8), false, 0, true), Some(0), "PXMD");
    assert_eq!(d.execute(4, cdp(0, 1, 0), false, 0, true), None);
    assert_eq!(d.execute(4, mcrr(1, 0), false, 0, true), None);
    assert_eq!(d.execute(4, cdp(0, 2, 0), true, 0, true), None);
}

#[test]
fn a_snapshot_resumes_a_sequence_in_flight() {
    let saved = dcp();
    let run = |d: &Dcp, cp: u8, e: Encoding, data: u64| d.execute(cp, e, true, data, true).unwrap();
    // Secure: half way through 10 / 4. Non-secure: a comparison pending.
    run(&saved, 4, mcrr(1, 0), 10f64.to_bits());
    run(&saved, 4, mcrr(1, 1), (-4f64).to_bits());
    run(&saved, 4, cdp(0, 1, 0), 0);
    run(&saved, 5, mcrr(1, 2), u64::from(2.5f32.to_bits()) << 32 | u64::from(f32::NAN.to_bits()));
    run(&saved, 5, cdp(0, 1, 0), 0);
    let restored = dcp();
    crate::dev::rp2::round_trip(&saved, &restored);
    for bank in [false, true] {
        assert_eq!(saved.engine(bank), restored.engine(bank));
        assert_ne!(saved.engine(bank), Engine::default());
    }
    for d in [&saved, &restored] {
        run(d, 4, cdp(1, 1, 1), 0);
        run(d, 4, cdp(8, 0, 1), 0);
        assert_eq!(f64::from_bits(run(d, 4, mrrc(3, 0), 0)), 14.0);
        assert_eq!(run(d, 5, mrc(0, 1), 0) as u32, N | V);
    }
}

#[test]
fn the_class_takes_no_properties() {
    assert!(Dcp::new(&Props::new().with("bogus", PropValue::from(1u64))).is_err());
    assert_eq!(CLASS.name, "rp.dcp");
    assert_eq!(schemas().len(), 1);
}
