//! The conformance corpus: self-checking programs, and the known-failures
//! ledger they are judged against.
//!
//! # Why this corpus, and what it is worth
//!
//! No permissively licensed Xtensa conformance suite exists to download, and
//! no Xtensa assembler is installed on the build hosts (the host LLVM lacks
//! the experimental Xtensa target; no `xtensa-*-elf-as` is present), so the
//! programs here are **hand-encoded** with `asm`'s field-layout encoders. The
//! instructions' expected behaviour is the *ISA Reference Manual*'s, and each
//! program checks its own results: the values it compares against are either
//! worked out from the manual and written down, or computed on the host by
//! an independent model (`crate::float` for the floating-point ones, plain
//! Rust integer arithmetic for the rest). The one exception to hand
//! encoding is `s3/pie-vectors`, whose vector instructions are words the GNU
//! assembler produced (run once, as a tool, off the build hosts) and are
//! written beside the source lines they came from.
//!
//! Each program runs on a fresh processor at the reset vector, sets up `PS`
//! and its stack as boot code does, and reports by storing to `RESULT`: 1 is
//! a pass, anything else is the number of the check that failed. The window
//! handlers of §4.7.1.6 are installed at their vectors for every program.
//!
//! # The ledger
//!
//! `ROADMAP.md` §0 asks every core to ship a known-failures ledger that only
//! ever shrinks. This one is `tests/conformance/ledgers/cpu-xtensa.txt`, and
//! the runner enforces both halves of the rule: a program that fails and is
//! not listed fails the run, and a listed program that now passes fails it
//! too, naming the line to delete. Every entry names a program here, and
//! every listed program tests what the manual says *should* happen — so the
//! entries are real failures, not placeholders.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::float::{self, B32};

use super::asm::Asm;
use super::fpu::{DEFAULT_NAN, ENV};
use super::rig::{DRAM, IRAM, RESULT, Rig, STACK};
use super::{Config, ps};

const MISC0: u32 = 244;
const MISC1: u32 = 245;
const MISC2: u32 = 246;
const MISC3: u32 = 247;
const PS: u32 = 230;
const INTENABLE: u32 = 228;
const CCOUNT: u32 = 234;
const CCOMPARE0: u32 = 240;
const CCOMPARE1: u32 = 241;
const EXCCAUSE: u32 = 232;
const EPC1: u32 = 177;
const EXCSAVE3: u32 = 211;
const SCOMPARE1: u32 = 12;
const ACCLO: u32 = 16;
const ACCHI: u32 = 17;
const CPENABLE: u32 = 224;
const DEBUGCAUSE: u32 = 233;
const IBREAKENABLE: u32 = 96;
const IBREAKA0: u32 = 128;
const ICOUNT: u32 = 236;
const ICOUNTLEVEL: u32 = 237;
const DBREAKA0: u32 = 144;
const DBREAKC0: u32 = 160;

/// Scratch data the programs and their setup share.
const DATA: u32 = DRAM + 0x1000;
const DATA2: u32 = DRAM + 0x2000;

/// The ledger, as committed.
const LEDGER: &str = include_str!("../../../tests/conformance/ledgers/cpu-xtensa.txt");

/// One program of the corpus.
struct Program {
    name: &'static str,
    cfg: Config,
    /// Write data into memory before the run.
    setup: fn(&Rig),
    /// Install handlers at vectors.
    vectors: fn(&Rig),
    /// The program, at the reset vector.
    body: fn(&mut Asm),
    /// Cycles before it is declared hung.
    budget: u64,
}

fn none(_: &Rig) {}

// ---------------------------------------------------------------------------
// Program building blocks
// ---------------------------------------------------------------------------

/// Load a 32-bit constant into `reg` through a literal.
fn li(a: &mut Asm, reg: u32, value: u32) {
    let over = a.label();
    let lit = a.label();
    a.j(over);
    a.align(4, 0);
    a.bind(lit);
    a.word(value);
    a.bind(over);
    a.l32r(reg, lit);
}

/// What boot code does: a stack, `PS` for windowed user code at level 0, the
/// result address in `MISC3`, and a caller's stack pointer below the
/// outermost frame for the overflow handlers to use.
fn boot(a: &mut Asm) {
    li(a, 1, STACK);
    li(a, 2, ps::WOE | ps::UM);
    a.wsr(2, PS);
    a.isync();
    li(a, 15, RESULT);
    a.wsr(15, MISC3);
    a.addi(3, 1, -12);
    a.addmi(4, 1, 0x100);
    a.s32i(4, 3, 0);
}

/// Report `code` and stop. Clobbers a14 and a15.
fn report(a: &mut Asm, code: i32) {
    a.movi(14, code);
    a.rsr(15, MISC3);
    a.s32i(14, 15, 0);
    let spin = a.mark();
    a.j(spin);
}

fn pass(a: &mut Asm) {
    report(a, 1);
}

/// Fail with `code` unless `x == y`.
fn check_eq(a: &mut Asm, x: u32, y: u32, code: i32) {
    let ok = a.label();
    a.beq(x, y, ok);
    report(a, code);
    a.bind(ok);
}

/// Fail with `code` unless `reg == value`. Clobbers a13.
fn check_const(a: &mut Asm, reg: u32, value: u32, code: i32) {
    li(a, 13, value);
    check_eq(a, reg, 13, code);
}

// ---------------------------------------------------------------------------
// The programs
// ---------------------------------------------------------------------------

/// A host model of the ALU sweep below.
fn alu_model() -> u32 {
    let mut acc = 0x1234_5678u32;
    let mut x = 7u32;
    for _ in 0..64 {
        x = x.wrapping_mul(5).wrapping_add(3);
        acc = acc.wrapping_add(x << 3);
        acc ^= x >> 2;
        acc = acc.rotate_left(1);
        acc = acc.wrapping_sub((x as i32 >> 1) as u32);
    }
    acc
}

fn alu_sweep(a: &mut Asm) {
    boot(a);
    let end = a.label();
    li(a, 2, 0x1234_5678); // acc
    a.movi(3, 7); // x
    a.movi(4, 64);
    a.lp(8, 4, end);
    // x = x * 5 + 3
    a.addx(2, 3, 3, 3); // x*4 + x
    a.addi(3, 3, 3);
    // acc += x << 3
    a.slli(5, 3, 3);
    a.add(2, 2, 5);
    // acc ^= x >> 2
    a.srli(5, 3, 2);
    a.xor(2, 2, 5);
    // acc = rotl(acc, 1) via SRC with SAR = 31
    a.ssai(31);
    a.src(2, 2, 2);
    // acc -= (x as i32) >> 1
    a.srai(5, 3, 1);
    a.sub(2, 2, 5);
    a.bind(end);
    check_const(a, 2, alu_model(), 2);
    pass(a);
}

/// `fib` with `CALL8`, deep enough to spill and refill.
fn fib_call8(a: &mut Asm) {
    boot(a);
    let fib = a.label();
    let base = a.label();
    let main = a.label();
    a.j(main);
    a.align(4, 0);
    a.bind(fib);
    a.entry(1, 32);
    a.bi1(2, 2, 2, base); // bltui a2, 2
    a.addi(10, 2, -1);
    a.call(2, fib);
    a.mov(4, 10);
    a.addi(10, 2, -2);
    a.call(2, fib);
    a.add(2, 4, 10);
    a.retw();
    a.bind(base);
    a.retw_n();
    a.bind(main);
    a.movi(10, 15);
    a.call(2, fib);
    a.movi(4, 610);
    check_eq(a, 10, 4, 2);
    pass(a);
}

/// The same with `CALL12` and `CALL4`, so all three overflow and underflow
/// handlers run.
fn fib_mixed(a: &mut Asm) {
    boot(a);
    let fib12 = a.label();
    let fib4 = a.label();
    let base12 = a.label();
    let base4 = a.label();
    let main = a.label();
    a.j(main);
    a.align(4, 0);
    a.bind(fib12);
    a.entry(1, 48);
    a.bi1(2, 2, 2, base12);
    a.addi(6, 2, -1); // CALL4 passes a2 in our a6
    a.call(1, fib4);
    a.mov(4, 6);
    a.addi(14, 2, -2); // CALL12 passes in our a14
    a.call(3, fib12);
    a.add(2, 4, 14);
    a.retw();
    a.bind(base12);
    a.retw_n();
    a.align(4, 0);
    a.bind(fib4);
    // 48, not 32: a function that calls with CALL12 needs the 32-byte extra
    // save area the overflow-12 handler spills its a4..a11 into (§4.7.1.6
    // stores them at -48..-20 from its caller's stack pointer).
    a.entry(1, 48);
    a.bi1(2, 2, 2, base4);
    a.addi(14, 2, -1);
    a.call(3, fib12);
    a.mov(3, 14);
    a.addi(14, 2, -2);
    a.call(3, fib12);
    a.add(2, 3, 14);
    a.retw();
    a.bind(base4);
    a.retw_n();
    a.bind(main);
    a.movi(14, 17);
    a.call(3, fib12);
    li(a, 4, 1597);
    check_eq(a, 14, 4, 2);
    pass(a);
}

/// Fill, copy and compare 200 bytes with zero-overhead loops.
fn memcpy_loops(a: &mut Asm) {
    boot(a);
    let (fill, copy, cmp) = (a.label(), a.label(), a.label());
    li(a, 2, DATA);
    li(a, 3, DATA2);
    a.movi(4, 200);
    a.movi(5, 0);
    a.mov(6, 2);
    a.lp(8, 4, fill);
    a.s8i(5, 6, 0);
    a.addi(5, 5, 7);
    a.addi(6, 6, 1);
    a.bind(fill);
    a.mov(6, 2);
    a.mov(7, 3);
    a.lp(8, 4, copy);
    a.l8ui(8, 6, 0);
    a.s8i(8, 7, 0);
    a.addi_n(6, 6, 1);
    a.addi_n(7, 7, 1);
    a.bind(copy);
    // Compare, and count the bytes compared.
    a.mov(6, 2);
    a.mov(7, 3);
    a.movi(9, 0);
    let bad = a.label();
    a.lp(10, 4, cmp);
    a.l8ui(8, 6, 0);
    a.l8ui(10, 7, 0);
    a.bne(8, 10, bad);
    a.addi(6, 6, 1);
    a.addi(7, 7, 1);
    a.addi(9, 9, 1);
    a.bind(cmp);
    check_eq(a, 9, 4, 3);
    a.l8ui(8, 3, 199);
    check_const(a, 8, (199u32 * 7) & 0xff, 4);
    pass(a);
    a.bind(bad);
    report(a, 2);
}

const SORT_N: u32 = 24;

fn sort_data() -> Vec<u32> {
    let mut x = 0x2545_f491u32;
    (0..SORT_N)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x
        })
        .collect()
}

fn sort_setup(r: &Rig) {
    for (i, v) in sort_data().iter().enumerate() {
        r.w32(DATA + 4 * i as u32, *v);
    }
}

/// Bubble sort, unsigned, then check the order and the sum.
fn bubble_sort(a: &mut Asm) {
    boot(a);
    let (outer, inner, noswap, check, bad) =
        (a.label(), a.label(), a.label(), a.label(), a.label());
    li(a, 2, DATA);
    a.movi(3, SORT_N as i32 - 1); // passes
    a.bind(outer);
    a.mov(4, 2);
    a.movi(5, SORT_N as i32 - 1);
    a.lp(8, 5, inner);
    a.l32i(6, 4, 0);
    a.l32i(7, 4, 4);
    a.bgeu(7, 6, noswap);
    a.s32i(7, 4, 0);
    a.s32i(6, 4, 4);
    a.bind(noswap);
    a.addi(4, 4, 4);
    a.bind(inner);
    a.addi(3, 3, -1);
    a.bnez(3, outer);
    // Check ascending and sum.
    a.mov(4, 2);
    a.movi(5, SORT_N as i32 - 1);
    a.l32i(8, 4, 0); // running sum
    a.lp(8, 5, check);
    a.l32i(6, 4, 0);
    a.l32i(7, 4, 4);
    a.bltu(7, 6, bad);
    a.add(8, 8, 7);
    a.addi(4, 4, 4);
    a.bind(check);
    let sum = sort_data().iter().fold(0u32, |s, v| s.wrapping_add(*v));
    check_const(a, 8, sum, 3);
    pass(a);
    a.bind(bad);
    report(a, 2);
}

/// A level-1 timer interrupt, three times, through `WAITI`.
fn timer_level1(a: &mut Asm) {
    boot(a);
    let wait = a.label();
    li(a, 2, DATA);
    a.wsr(2, MISC2);
    a.movi(3, 0);
    a.s32i(3, 2, 0);
    a.movi(3, 1 << 6);
    a.wsr(3, INTENABLE);
    a.rsr(3, CCOUNT);
    a.addi(3, 3, 120);
    a.wsr(3, CCOMPARE0);
    a.bind(wait);
    a.waiti(0);
    a.l32i(4, 2, 0);
    a.bi0(1, 4, 3, wait); // bnei a4, 3
    pass(a);
}

fn timer_level1_vectors(r: &Rig) {
    let v = r.cpu.config().vectors;
    r.asm_at(v.vecbase_reset + v.user, |a| {
        a.wsr(2, MISC0);
        a.wsr(3, MISC1);
        a.rsr(2, EXCCAUSE);
        let ok = a.label();
        a.bi0(0, 2, 4, ok); // beqi a2, 4 (Level1InterruptCause)
        report(a, 9);
        a.bind(ok);
        a.rsr(2, MISC2);
        a.l32i(3, 2, 0);
        a.addi(3, 3, 1);
        a.s32i(3, 2, 0);
        a.rsr(3, CCOUNT);
        a.addi(3, 3, 120);
        a.wsr(3, CCOMPARE0); // clears the request
        a.rsr(2, MISC0);
        a.rsr(3, MISC1);
        a.rfe();
    });
}

/// `CCOMPARE1` raises interrupt 15 at level 3: its own vector, `EPS3`,
/// `EXCSAVE3`, and `RFI 3` back.
fn timer_level3(a: &mut Asm) {
    boot(a);
    let spin = a.label();
    li(a, 2, DATA);
    a.wsr(2, MISC2);
    a.movi(3, 0);
    a.s32i(3, 2, 0);
    li(a, 3, 1 << 15);
    a.wsr(3, INTENABLE);
    a.rsr(3, CCOUNT);
    a.addi(3, 3, 64);
    a.wsr(3, CCOMPARE1);
    a.bind(spin);
    a.l32i(4, 2, 0);
    a.beqz(4, spin);
    a.rsr(5, PS);
    a.extui(5, 5, 0, 4);
    check_const(a, 5, 0, 3); // RFI restored INTLEVEL 0
    pass(a);
}

fn timer_level3_vectors(r: &Rig) {
    let v = r.cpu.config().vectors;
    r.asm_at(v.vecbase_reset + v.level[3], |a| {
        a.wsr(2, EXCSAVE3);
        a.rsr(2, MISC2);
        a.wsr(3, MISC1);
        a.movi(3, 1);
        a.s32i(3, 2, 0);
        a.wsr(3, CCOMPARE1); // clears the request
        a.rsr(3, MISC1);
        a.rsr(2, EXCSAVE3);
        a.rfi(3);
    });
}

/// `SYSCALL` through the user vector and back with `RFE`.
fn syscall_roundtrip(a: &mut Asm) {
    boot(a);
    a.movi(2, 0);
    a.syscall();
    check_const(a, 2, 77, 2);
    a.rsr(3, PS);
    a.extui(3, 3, 4, 1);
    check_const(a, 3, 0, 3); // EXCM clear again
    pass(a);
}

fn syscall_vectors(r: &Rig) {
    let v = r.cpu.config().vectors;
    r.asm_at(v.vecbase_reset + v.user, |a| {
        a.rsr(2, EXCCAUSE);
        let ok = a.label();
        a.bi0(0, 2, 1, ok); // beqi a2, 1
        report(a, 9);
        a.bind(ok);
        a.rsr(2, EPC1);
        a.addi(2, 2, 3);
        a.wsr(2, EPC1);
        a.movi(2, 77);
        a.rfe();
    });
}

const DOT_N: u32 = 16;

fn dot_data() -> (Vec<i16>, Vec<i16>) {
    let a = (0..DOT_N).map(|i| (i as i16 * 1237) ^ 0x2b5).collect();
    let b = (0..DOT_N)
        .map(|i| (i as i16).wrapping_mul(-3001) + 17)
        .collect();
    (a, b)
}

fn dot_setup(r: &Rig) {
    let (x, y) = dot_data();
    for i in 0..DOT_N as usize / 2 {
        let pack = |v: &[i16]| u32::from(v[2 * i] as u16) | (u32::from(v[2 * i + 1] as u16) << 16);
        r.w32(DATA + 4 * i as u32, pack(&x));
        r.w32(DATA2 + 4 * i as u32, pack(&y));
    }
}

/// A 16-term dot product of signed halfwords with MAC16: `MULA.AA` on
/// address registers for the first half, `LDINC` and `MULA.DD` on the MAC16
/// registers for the second.
fn mac16_dot_product(a: &mut Asm) {
    boot(a);
    let first = a.label();
    let second = a.label();
    li(a, 2, DATA);
    li(a, 3, DATA2);
    a.movi(4, 0);
    a.wsr(4, ACCLO);
    a.wsr(4, ACCHI);
    // Pairs 0..3 from address registers.
    a.movi(5, 4);
    a.lp(8, 5, first);
    a.l32i(6, 2, 0);
    a.l32i(7, 3, 0);
    a.mac(7, 2, 0, 0, 6, 7); // mula.aa.ll a6, a7
    a.mac(7, 2, 3, 0, 6, 7); // mula.aa.hh a6, a7
    a.addi(2, 2, 4);
    a.addi(3, 3, 4);
    a.bind(first);
    // Pairs 4..7 through m0 (x) and m2 (y). LDINC pre-increments, so start
    // one word back.
    a.addi(2, 2, -4);
    a.addi(3, 3, -4);
    a.movi(5, 4);
    a.lp(8, 5, second);
    a.ldinc(0, 2); // m0 <- x pair
    a.ldinc(2, 3); // m2 <- y pair
    a.mac(2, 2, 0, 0, 0, 0); // mula.dd.ll m0, m2
    a.mac(2, 2, 3, 0, 0, 0); // mula.dd.hh m0, m2
    a.bind(second);
    a.rsr(8, ACCLO);
    let (x, y) = dot_data();
    let dot: i64 = x
        .iter()
        .zip(&y)
        .map(|(p, q)| i64::from(*p) * i64::from(*q))
        .sum();
    check_const(a, 8, dot as u32, 2);
    a.rsr(9, ACCHI);
    check_const(a, 9, ((dot >> 32) as i8) as i32 as u32, 3);
    pass(a);
}

/// The divide operands, and what `crate::float` says each quotient is.
fn divide_cases() -> Vec<(u32, u32, u32)> {
    let pairs: &[(u32, u32)] = &[
        (0x3f80_0000, 0x4040_0000), // 1 / 3
        (0x4120_0000, 0x40e0_0000), // 10 / 7
        (0x7f7f_ffff, 0x0080_0000), // max / min normal: overflow
        (0x0080_0000, 0x4b00_0000), // into the subnormals
        (0xc2f6_e979, 0x3f9d_70a4), // -123.456 / 1.23
        (0x0000_0000, 0x0000_0000), // invalid
        (0x3f80_0000, 0x8000_0000), // 1 / -0
        (0x0000_0003, 0x4000_0000), // subnormal / 2, inexact
    ];
    pairs
        .iter()
        .map(|&(x, y)| {
            let (q, _) = float::div::<B32>(u64::from(x), u64::from(y), ENV);
            let q = q as u32;
            let q = if q & 0x7fff_ffff > 0x7f80_0000 {
                DEFAULT_NAN
            } else {
                q
            };
            (x, y, q)
        })
        .collect()
}

fn divide_setup(r: &Rig) {
    for (i, (x, y, q)) in divide_cases().iter().enumerate() {
        let at = DATA + 16 * i as u32;
        r.w32(at, *x);
        r.w32(at + 4, *y);
        r.w32(at + 8, *q);
    }
}

/// The *ISA Summary* §4.3.11.5 divide sequence, through real instructions,
/// over a table of operands.
fn fp_divide(a: &mut Asm) {
    boot(a);
    li(a, 2, 1);
    a.wsr(2, CPENABLE);
    li(a, 2, DATA);
    a.movi(12, divide_cases().len() as i32);
    a.movi(11, 10); // failure code
    let top = a.mark();
    a.lsi(0, 2, 0); // a
    a.lsi(1, 2, 4); // b
    a.fp1op(7, 2, 1); // div0.s y0, b
    a.fp1op(11, 3, 1); // nexp01.s bN, b
    a.fp1op(3, 4, 1); // const.s e, 1
    a.fp0(6, 4, 3, 2); // maddn.s e, bN, y0
    a.fp1op(0, 5, 2); // mov.s y, y0
    a.fp1op(0, 7, 1); // mov.s ex, b
    a.fp1op(11, 8, 0); // nexp01.s aN, a
    a.fp0(6, 5, 4, 2); // maddn.s y, e, y0
    a.fp1op(3, 4, 1); // const.s e, 1
    a.fp1op(3, 6, 0); // const.s q, 0
    a.fp1op(6, 9, 8); // neg.s r, aN
    a.fp0(6, 4, 3, 5); // maddn.s e, bN, y
    a.fp0(6, 6, 9, 2); // maddn.s q, r, y0
    a.fp1op(13, 7, 0); // mkdadj.s ex, a
    a.fp0(6, 5, 4, 5); // maddn.s y, e, y
    a.fp0(6, 9, 3, 6); // maddn.s r, bN, q
    a.fp1op(3, 4, 1); // const.s e, 1
    a.fp0(6, 4, 3, 5); // maddn.s e, bN, y
    a.fp0(6, 6, 9, 5); // maddn.s q, r, y
    a.fp1op(6, 9, 8); // neg.s r, aN
    a.fp0(6, 5, 4, 5); // maddn.s y, e, y
    a.fp0(6, 9, 3, 6); // maddn.s r, bN, q
    a.fp1op(15, 6, 7); // addexpm.s q, ex
    a.fp1op(14, 5, 7); // addexp.s y, ex
    a.fp0(7, 6, 9, 5); // divn.s q, r, y
    a.rfr(3, 6);
    a.l32i(4, 2, 8);
    let ok = a.label();
    a.beq(3, 4, ok);
    a.mov(14, 11);
    a.rsr(15, MISC3);
    a.s32i(14, 15, 0);
    let spin = a.mark();
    a.j(spin);
    a.bind(ok);
    a.addi(2, 2, 16);
    a.addi(11, 11, 1);
    a.addi(12, 12, -1);
    a.bnez(12, top);
    pass(a);
}

/// `S32C1I` as a lock-free counter: 50 increments through a compare-and-
/// swap retry loop.
fn s32c1i_counter(a: &mut Asm) {
    boot(a);
    li(a, 2, DATA);
    a.movi(3, 0);
    a.s32i(3, 2, 0);
    a.movi(6, 50);
    let outer = a.mark();
    let retry = a.mark();
    a.l32i(3, 2, 0);
    a.wsr(3, SCOMPARE1);
    a.addi(4, 3, 1);
    a.s32c1i(4, 2, 0);
    a.bne(4, 3, retry);
    a.addi(6, 6, -1);
    a.bnez(6, outer);
    a.l32i(5, 2, 0);
    check_const(a, 5, 50, 2);
    pass(a);
}

// -- What the manual says should happen and this core does not do yet -----

/// `IBREAKA0` with `IBREAKENABLE[0]`: executing the address raises a debug
/// exception with `DEBUGCAUSE.IB` (§4.7.6.3).
fn debug_ibreak(a: &mut Asm) {
    boot(a);
    li(a, 3, IBREAK_TARGET);
    a.wsr(3, IBREAKA0);
    a.movi(4, 1);
    a.wsr(4, IBREAKENABLE);
    a.isync();
    a.jx(3);
}

/// Where `debug-ibreak` sets its breakpoint.
const IBREAK_TARGET: u32 = IRAM + 0x8000;

fn ibreak_vectors(r: &Rig) {
    debug_vectors(r);
    r.asm_at(IBREAK_TARGET, |a| report(a, 2));
}

/// `ICOUNT` about to reach zero with `ICOUNTLEVEL` above the current level:
/// a debug exception with `DEBUGCAUSE.IC` (§4.7.6.5).
fn debug_icount(a: &mut Asm) {
    boot(a);
    a.movi(2, -2);
    a.wsr(2, ICOUNT);
    a.movi(2, 15);
    a.wsr(2, ICOUNTLEVEL);
    a.isync();
    a.nop();
    a.nop();
    a.nop();
    report(a, 2);
}

/// A store to `DBREAKA0` with `DBREAKC0.SB` set: a debug exception with
/// `DEBUGCAUSE.DB` (§4.7.6.3).
fn debug_dbreak(a: &mut Asm) {
    boot(a);
    li(a, 2, DATA);
    a.wsr(2, DBREAKA0);
    li(a, 3, 0x8000_003f); // store break, exact-word mask
    a.wsr(3, DBREAKC0);
    a.isync();
    a.s32i(3, 2, 0);
    report(a, 2);
}

fn debug_vectors(r: &Rig) {
    let v = r.cpu.config().vectors;
    r.asm_at(v.vecbase_reset + v.level[6], |a| {
        a.rsr(2, DEBUGCAUSE);
        a.extui(2, 2, 0, 3); // IC, IB, DB
        let ok = a.label();
        a.bnez(2, ok);
        report(a, 3);
        a.bind(ok);
        pass(a);
    });
}

/// `WER`/`RER` reach the processor-external register bus (§4.7.2): a write
/// then a read back of an ERI register, with no exception.
fn extern_regs(a: &mut Asm) {
    boot(a);
    li(a, 2, 0x1000_0000);
    a.movi(3, 0x5a);
    a.w3(super::asm::rrr(0, 0, 4, 7, 2, 3)); // wer a3, a2
    a.w3(super::asm::rrr(0, 0, 4, 6, 2, 4)); // rer a4, a2
    pass(a);
}

/// The PIE program's two vectors: bytes that saturate both ways when added.
fn pie_data() -> ([i8; 16], [i8; 16]) {
    let x = core::array::from_fn(|i| ((i as i32 * 53) % 256 - 128) as i8);
    let y = core::array::from_fn(|i| ((i as i32 * 97 + 31) % 256 - 128) as i8);
    (x, y)
}

fn pie_setup(r: &Rig) {
    let (x, y) = pie_data();
    r.load(DATA, &x.map(|b| b as u8));
    r.load(DATA + 16, &y.map(|b| b as u8));
}

/// A host model of the PIE program: the halfword dot product, the
/// saturating byte sums, and the byte products saturated through `QACC`
/// (ESP32-S3 TRM v1.8 §1.8, `EE.VMULAS.S16.ACCX`, `EE.VADDS.S8`,
/// `EE.VMULAS.S8.QACC` and `EE.SRCMB.S8.QACC`).
fn pie_model() -> (u32, [u32; 4], [u32; 4]) {
    let (x, y) = pie_data();
    let half = |v: &[i8; 16], i: usize| {
        i64::from(i16::from_le_bytes([v[2 * i] as u8, v[2 * i + 1] as u8]))
    };
    let dot: i64 = (0..8).map(|i| half(&x, i) * half(&y, i)).sum();
    let bytes = |f: &dyn Fn(usize) -> i64| -> [u32; 4] {
        core::array::from_fn(|w| {
            (0..4).fold(0, |acc, k| {
                acc | (u32::from(f(4 * w + k).clamp(-128, 127) as i8 as u8) << (8 * k))
            })
        })
    };
    let sums = bytes(&|i| i64::from(x[i]) + i64::from(y[i]));
    let products = bytes(&|i| i64::from(x[i]) * i64::from(y[i]));
    (
        dot.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32 as u32,
        sums,
        products,
    )
}

/// The S3's vector unit (coprocessor 3) end to end: load two vectors, a
/// dot product into `ACCX`, saturating adds, multiply-accumulate into
/// `QACC` and its saturating read-out, stored and checked word by word.
/// The PIE words are the GNU assembler's (run as a tool) for the lines
/// beside them.
fn pie_vectors(a: &mut Asm) {
    boot(a);
    a.movi(3, 0b1000);
    a.wsr(3, CPENABLE);
    a.isync();
    li(a, 2, DATA);
    a.movi(4, 0);
    a.w3(0x830124); // ee.vld.128.ip q0, a2, 16
    a.w3(0x838124); // ee.vld.128.ip q1, a2, 16
    a.w3(0x250804); // ee.zero.accx
    a.w3(0x1a0884); // ee.vmulas.s16.accx q0, q1
    a.w3(0x7e1544); // ee.srs.accx a5, a4, 0
    a.w3(0x9e0884); // ee.vadds.s8 q2, q0, q1
    a.w3(0x9a0124); // ee.vst.128.ip q2, a2, 16
    a.w3(0x250844); // ee.zero.qacc
    a.w3(0x1a28c4); // ee.vmulas.s8.qacc q0, q1
    a.w3(0xddfa44); // ee.srcmb.s8.qacc q3, a4, 0
    a.w3(0x9a8124); // ee.vst.128.ip q3, a2, 16
    let (dot, sums, products) = pie_model();
    check_const(a, 5, dot, 2);
    li(a, 7, DATA + 32);
    for (k, w) in sums.iter().chain(products.iter()).enumerate() {
        a.l32i(6, 7, 4 * k as u32);
        check_const(a, 6, *w, 3 + k as i32);
    }
    li(a, 7, DATA + 64);
    check_eq(a, 2, 7, 11);
    pass(a);
}

fn fail_on_exception(r: &Rig) {
    let v = r.cpu.config().vectors;
    for off in [v.user, v.kernel, v.double] {
        r.asm_at(v.vecbase_reset + off, |a| report(a, 8));
    }
}

fn corpus() -> Vec<Program> {
    let p = |name, body: fn(&mut Asm)| Program {
        name,
        cfg: Config::ESP32,
        setup: none,
        vectors: fail_on_exception,
        body,
        budget: 200_000,
    };
    let mut v = alloc::vec![
        p("alu-sweep", alu_sweep),
        p("fib-call8", fib_call8),
        p("fib-call4-call12", fib_mixed),
        p("memcpy-loops", memcpy_loops),
        Program {
            setup: sort_setup,
            ..p("bubble-sort", bubble_sort)
        },
        Program {
            vectors: timer_level1_vectors,
            ..p("timer-level1-waiti", timer_level1)
        },
        Program {
            vectors: timer_level3_vectors,
            ..p("timer-level3-rfi", timer_level3)
        },
        Program {
            vectors: syscall_vectors,
            ..p("syscall-rfe", syscall_roundtrip)
        },
        Program {
            setup: dot_setup,
            ..p("mac16-dot-product", mac16_dot_product)
        },
        Program {
            setup: divide_setup,
            ..p("fp-divide-sequence", fp_divide)
        },
        p("s32c1i-counter", s32c1i_counter),
        Program {
            vectors: ibreak_vectors,
            ..p("debug-ibreak", debug_ibreak)
        },
        Program {
            vectors: debug_vectors,
            ..p("debug-icount", debug_icount)
        },
        Program {
            vectors: debug_vectors,
            ..p("debug-dbreak", debug_dbreak)
        },
        p("extern-regs", extern_regs),
    ];
    // The same integer programs on the LX7 configuration.
    for (name, body) in [
        ("s3/fib-call4-call12", fib_mixed as fn(&mut Asm)),
        ("s3/memcpy-loops", memcpy_loops),
        ("s3/s32c1i-counter", s32c1i_counter),
    ] {
        v.push(Program {
            cfg: Config::ESP32S3,
            ..p(name, body)
        });
    }
    v.push(Program {
        cfg: Config::ESP32S3,
        setup: pie_setup,
        ..p("s3/pie-vectors", pie_vectors)
    });
    v
}

/// Run one program: its outcome is `Ok(())` for a pass, or why not.
fn run(p: &Program) -> Result<(), String> {
    let r = Rig::new(p.cfg);
    r.window_vectors();
    r.parking_vectors();
    (p.vectors)(&r);
    (p.setup)(&r);
    r.program(p.body);
    let mut spent = 0;
    while spent < p.budget {
        spent += r.cpu.run(997);
        match r.r32(RESULT) {
            0 => {}
            1 => return Ok(()),
            code => return Err(format!("check {code} failed at pc {:08x}", r.cpu.pc())),
        }
    }
    Err(format!(
        "no result after {spent} cycles, pc {:08x}",
        r.cpu.pc()
    ))
}

/// The ledger's entries: `name # why`, with `#` lines as comments.
fn ledger() -> Vec<&'static str> {
    LEDGER
        .lines()
        .filter_map(|line| {
            let body = line.split('#').next().unwrap_or("").trim();
            (!body.is_empty()).then_some(body)
        })
        .collect()
}

#[test]
fn the_corpus_passes_except_for_what_the_ledger_lists() {
    let listed = ledger();
    let programs = corpus();
    let mut problems = Vec::new();
    for name in &listed {
        if !programs.iter().any(|p| p.name == *name) {
            problems.push(format!(
                "ledger entry `{name}` names no program in the corpus"
            ));
        }
    }
    let mut passed = 0;
    for p in &programs {
        let outcome = run(p);
        let excused = listed.contains(&p.name);
        match (outcome, excused) {
            (Ok(()), false) => passed += 1,
            (Ok(()), true) => problems.push(format!(
                "`{}` passes now: delete its line from tests/conformance/ledgers/cpu-xtensa.txt",
                p.name
            )),
            (Err(why), false) => problems.push(format!("`{}` failed: {why}", p.name)),
            (Err(_), true) => {}
        }
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
    assert_eq!(
        passed + listed.len(),
        programs.len(),
        "every program either passes or is on the ledger"
    );
}
