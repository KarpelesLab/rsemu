//! Directed tests, one group per instruction class, each written from the
//! *ISA Reference Manual*'s operation for the instructions it exercises.
//!
//! Every program is assembled by `asm` from the manual's field layouts
//! (no Xtensa assembler is available on the build hosts — see `asm`), and
//! `the_assembler_agrees_with_the_table` decodes every encoder's output back
//! through `isa::TABLE`, so the encoder and the decoder are two independent
//! readings of chapter 7 that have to agree.

use alloc::vec::Vec;

use crate::core::device::{Device, ResetKind};
use crate::core::error::Result;
use crate::core::exec::{ExitMask, ExitReason, ExitingCore};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

use super::asm::Asm;
use super::isa::{self, Op};
use super::rig::{DRAM, IRAM, Rig, STACK};
use super::{CLASS, Config, Cpu, cause, debugcause, ps};

const PS: u32 = 230;
const EPC1: u32 = 177;
const EXCCAUSE: u32 = 232;
const EXCVADDR: u32 = 238;
const INTENABLE: u32 = 228;
const INTERRUPT: u32 = 226;
const INTCLEAR: u32 = 227;
const CCOUNT: u32 = 234;
const CCOMPARE0: u32 = 240;
const CPENABLE: u32 = 224;
const WINDOWBASE: u32 = 72;
const WINDOWSTART: u32 = 73;
const LCOUNT: u32 = 2;
const SAR: u32 = 3;
const BR: u32 = 4;
const SCOMPARE1: u32 = 12;
const ACCLO: u32 = 16;
const ACCHI: u32 = 17;
const DEPC: u32 = 192;
const DEBUGCAUSE: u32 = 233;
const PRID: u32 = 235;

const VEC: u32 = IRAM;
const USER_VEC: u32 = VEC + 0x340;
const KERNEL_VEC: u32 = VEC + 0x300;
const DOUBLE_VEC: u32 = VEC + 0x3c0;

/// A program at the reset vector, run with an OS-like `PS`.
fn run(f: impl FnOnce(&mut Asm)) -> Rig {
    let rig = Rig::esp32();
    rig.normal_ps();
    rig.program(f);
    rig
}

/// Run straight-line code to its end and return the processor.
fn exec(n: usize, f: impl FnOnce(&mut Asm)) -> Rig {
    let rig = run(f);
    rig.steps(n);
    rig
}

// ---------------------------------------------------------------------------
// The assembler and the table agree
// ---------------------------------------------------------------------------

#[test]
fn the_assembler_agrees_with_the_table() {
    let mut a = Asm::new(0);
    let mut want: Vec<Op> = Vec::new();
    macro_rules! e {
        ($op:expr, $($t:tt)*) => {{ a.$($t)*; want.push($op); }};
    }
    e!(Op::And, and(1, 2, 3));
    e!(Op::Or, or(1, 2, 3));
    e!(Op::Xor, xor(1, 2, 3));
    e!(Op::Add, add(1, 2, 3));
    e!(Op::Addx4, addx(2, 1, 2, 3));
    e!(Op::Subx8, subx(3, 1, 2, 3));
    e!(Op::Sub, sub(1, 2, 3));
    e!(Op::Neg, neg(1, 2));
    e!(Op::Abs, abs(1, 2));
    e!(Op::Addi, addi(1, 2, -5));
    e!(Op::Addmi, addmi(1, 2, -512));
    e!(Op::Movi, movi(1, -2048));
    e!(Op::Moveqz, moveqz(1, 2, 3));
    e!(Op::Movgez, movgez(1, 2, 3));
    e!(Op::Min, min(1, 2, 3));
    e!(Op::Maxu, maxu(1, 2, 3));
    e!(Op::Sext, sext(1, 2, 7));
    e!(Op::Clamps, clamps(1, 2, 22));
    e!(Op::Nsa, nsa(1, 2));
    e!(Op::Nsau, nsau(1, 2));
    e!(Op::Extui, extui(1, 2, 17, 16));
    e!(Op::Slli, slli(1, 2, 1));
    e!(Op::Slli, slli(1, 2, 31));
    e!(Op::Srai, srai(1, 2, 31));
    e!(Op::Srli, srli(1, 2, 15));
    e!(Op::Src, src(1, 2, 3));
    e!(Op::Srl, srl(1, 2));
    e!(Op::Sll, sll(1, 2));
    e!(Op::Sra, sra(1, 2));
    e!(Op::Ssr, ssr(2));
    e!(Op::Ssl, ssl(2));
    e!(Op::Ssa8l, ssa8l(2));
    e!(Op::Ssa8b, ssa8b(2));
    e!(Op::Ssai, ssai(31));
    e!(Op::Mul16u, mul16u(1, 2, 3));
    e!(Op::Mul16s, mul16s(1, 2, 3));
    e!(Op::Mull, mull(1, 2, 3));
    e!(Op::Muluh, muluh(1, 2, 3));
    e!(Op::Mulsh, mulsh(1, 2, 3));
    e!(Op::Quou, quou(1, 2, 3));
    e!(Op::Quos, quos(1, 2, 3));
    e!(Op::Remu, remu(1, 2, 3));
    e!(Op::Rems, rems(1, 2, 3));
    e!(Op::Rsr, rsr(2, PS));
    e!(Op::Wsr, wsr(2, PS));
    e!(Op::Xsr, xsr(2, PS));
    e!(Op::Rur, rur(2, 231));
    e!(Op::Wur, wur(2, 231));
    e!(Op::Rsil, rsil(2, 3));
    e!(Op::Waiti, waiti(0));
    e!(Op::Nop, nop());
    e!(Op::Ill, ill());
    e!(Op::Isync, isync());
    e!(Op::Memw, memw());
    e!(Op::Ret, ret());
    e!(Op::Retw, retw());
    e!(Op::Rfe, rfe());
    e!(Op::Rfde, rfde());
    e!(Op::Rfwo, rfwo());
    e!(Op::Rfwu, rfwu());
    e!(Op::Rfi, rfi(3));
    e!(Op::Syscall, syscall());
    e!(Op::Break, brk(1, 15));
    e!(Op::Jx, jx(2));
    e!(Op::Callx0, callx(0, 2));
    e!(Op::Callx8, callx(2, 2));
    e!(Op::Movsp, movsp(1, 2));
    e!(Op::Rotw, rotw(-1));
    e!(Op::Entry, entry(1, 32));
    e!(Op::L8ui, l8ui(1, 2, 3));
    e!(Op::L16ui, l16ui(1, 2, 4));
    e!(Op::L16si, l16si(1, 2, 4));
    e!(Op::L32i, l32i(1, 2, 8));
    e!(Op::S8i, s8i(1, 2, 3));
    e!(Op::S16i, s16i(1, 2, 4));
    e!(Op::S32i, s32i(1, 2, 8));
    e!(Op::L32ai, l32ai(1, 2, 8));
    e!(Op::S32ri, s32ri(1, 2, 8));
    e!(Op::S32c1i, s32c1i(1, 2, 8));
    e!(Op::L32e, l32e(1, 2, -16));
    e!(Op::S32e, s32e(1, 2, -4));
    e!(Op::L32iN, l32i_n(1, 2, 60));
    e!(Op::S32iN, s32i_n(1, 2, 4));
    e!(Op::AddN, add_n(1, 2, 3));
    e!(Op::AddiN, addi_n(1, 2, -1));
    e!(Op::MoviN, movi_n(1, -32));
    e!(Op::MovN, mov_n(1, 2));
    e!(Op::RetN, ret_n());
    e!(Op::RetwN, retw_n());
    e!(Op::NopN, nop_n());
    e!(Op::BreakN, break_n(3));
    e!(Op::Andb, andb(1, 2, 3));
    e!(Op::Orbc, orbc(1, 2, 3));
    e!(Op::Xorb, xorb(1, 2, 3));
    e!(Op::Any4, any4(1, 4));
    e!(Op::All4, all4(1, 4));
    e!(Op::Movt, movt(1, 2, 3));
    e!(Op::Movf, movf(1, 2, 3));
    e!(Op::Wdtlb, wdtlb(1, 2));
    e!(Op::Witlb, witlb(1, 2));
    e!(Op::Rdtlb1, rdtlb1(1, 2));
    e!(Op::MulAa, mac(7, 1, 0, 0, 2, 3));
    e!(Op::UmulAa, mac(7, 0, 3, 0, 2, 3));
    e!(Op::MulaDd, mac(2, 2, 1, 0, 0, 4));
    e!(Op::MulsAd, mac(3, 3, 2, 0, 2, 4));
    e!(Op::MulaDaLdinc, mac(4, 2, 0, 1, 2, 3));
    e!(Op::MulaDdLddec, mac(1, 2, 0, 1, 2, 0));
    e!(Op::Ldinc, ldinc(1, 2));
    e!(Op::Lddec, lddec(1, 2));
    e!(Op::AddS, fp0(0, 1, 2, 3));
    e!(Op::MaddS, fp0(4, 1, 2, 3));
    e!(Op::DivnS, fp0(7, 1, 2, 3));
    e!(Op::FloatS, fp0(12, 1, 2, 3));
    e!(Op::Div0S, fp1op(7, 1, 2));
    e!(Op::ConstS, fp1op(3, 1, 1));
    e!(Op::Wfr, wfr(1, 2));
    e!(Op::Rfr, rfr(1, 2));
    e!(Op::OltS, fp1(4, 1, 2, 3));
    e!(Op::MovtS, fp1(13, 1, 2, 3));
    e!(Op::Lsi, lsi(1, 2, 8));
    e!(Op::Ssi, ssi(1, 2, 8));
    e!(Op::Lsip, lsip(1, 2, 8));
    e!(Op::Ssip, ssip(1, 2, 8));
    let code = a.finish();
    let mut at = 0usize;
    for op in want {
        let len = usize::from(isa::length(code[at], true));
        let mut word = 0u32;
        for i in 0..len {
            word |= u32::from(code[at + i]) << (8 * i);
        }
        let insn = isa::decode(word).unwrap_or_else(|| panic!("{word:06x} did not decode"));
        assert_eq!(insn.op, op, "{word:06x}");
        assert_eq!(usize::from(insn.len), len, "{word:06x}");
        at += len;
    }
}

// ---------------------------------------------------------------------------
// ALU
// ---------------------------------------------------------------------------

#[test]
fn arithmetic_and_logic() {
    let r = exec(14, |a| {
        a.movi(2, 100);
        a.movi(3, -7);
        a.add(4, 2, 3); // 93
        a.sub(5, 2, 3); // 107
        a.addx(2, 6, 2, 3); // 100*4 - 7 = 393
        a.subx(3, 7, 2, 3); // 800 + 7 = 807
        a.and(8, 2, 3); // 100 & -7
        a.or(9, 2, 3);
        a.xor(10, 2, 3);
        a.neg(11, 3); // 7
        a.abs(12, 3); // 7
        a.addi(13, 2, -128); // -28
        a.addmi(14, 2, 0x7f00); // 100 + 0x7f00
        a.movi(15, 2047);
    });
    let c = &r.cpu;
    assert_eq!(c.a(4), 93);
    assert_eq!(c.a(5), 107);
    assert_eq!(c.a(6), 393);
    assert_eq!(c.a(7), 807);
    assert_eq!(c.a(8), 100 & (-7i32 as u32));
    assert_eq!(c.a(9), 100 | (-7i32 as u32));
    assert_eq!(c.a(10), 100 ^ (-7i32 as u32));
    assert_eq!(c.a(11), 7);
    assert_eq!(c.a(12), 7);
    assert_eq!(c.a(13), -28i32 as u32);
    assert_eq!(c.a(14), 100 + 0x7f00);
    assert_eq!(c.a(15), 2047);
}

#[test]
fn abs_of_the_most_negative_number_is_itself() {
    // §6, ABS: "AR[r] ← if AR[t]31 then −AR[t] else AR[t]" in 32 bits.
    let r = exec(3, |a| {
        a.movi(2, 1);
        a.slli(2, 2, 31);
        a.abs(3, 2);
    });
    assert_eq!(r.cpu.a(3), 0x8000_0000);
}

#[test]
fn conditional_moves_min_max_sext_clamps() {
    let r = exec(16, |a| {
        a.movi(2, 0);
        a.movi(3, -1);
        a.movi(4, 55);
        a.movi(5, 1);
        a.moveqz(6, 4, 2); // taken: 55
        a.movnez(7, 4, 2); // not taken: 0
        a.movltz(8, 4, 3); // taken
        a.movgez(9, 4, 3); // not
        a.min(10, 3, 4); // -1
        a.max(11, 3, 4); // 55
        a.minu(12, 3, 4); // 55
        a.maxu(13, 3, 4); // 0xffffffff
        a.movi(14, 0x0f0);
        a.sext(15, 14, 7); // bit 7 set: 0xfffffff0
        a.movi(2, 300);
        a.clamps(3, 2, 7); // clamp to a signed 8-bit range: 127
    });
    let c = &r.cpu;
    assert_eq!(c.a(6), 55);
    assert_eq!(c.a(7), 0);
    assert_eq!(c.a(8), 55);
    assert_eq!(c.a(9), 0);
    assert_eq!(c.a(10), u32::MAX);
    assert_eq!(c.a(11), 55);
    assert_eq!(c.a(12), 55);
    assert_eq!(c.a(13), u32::MAX);
    assert_eq!(c.a(15), 0xffff_fff0);
    assert_eq!(c.a(3), 127);
}

#[test]
fn nsa_nsau_and_extui() {
    let r = exec(9, |a| {
        a.movi(2, 1);
        a.nsau(3, 2); // 31
        a.nsa(4, 2); // 30
        a.movi(5, -1);
        a.nsa(6, 5); // 31
        a.movi(7, 0);
        a.nsau(8, 7); // 32
        a.movi(9, 0x5a5);
        a.extui(10, 9, 4, 4); // 0xa
    });
    let c = &r.cpu;
    assert_eq!(c.a(3), 31);
    assert_eq!(c.a(4), 30);
    assert_eq!(c.a(6), 31);
    assert_eq!(c.a(8), 32);
    assert_eq!(c.a(10), 0xa);
}

#[test]
fn narrow_alu() {
    let r = exec(6, |a| {
        a.movi_n(2, 95);
        a.movi_n(3, -32);
        a.add_n(4, 2, 3); // 63
        a.addi_n(5, 4, -1); // 62
        a.addi_n(6, 4, 15); // 78
        a.mov_n(7, 6);
    });
    let c = &r.cpu;
    assert_eq!(c.a(2), 95);
    assert_eq!(c.a(3), -32i32 as u32);
    assert_eq!(c.a(4), 63);
    assert_eq!(c.a(5), 62);
    assert_eq!(c.a(6), 78);
    assert_eq!(c.a(7), 78);
    assert_eq!(c.pc(), 0x4000_0400 + 12, "six two-byte instructions");
}

// ---------------------------------------------------------------------------
// Shifts
// ---------------------------------------------------------------------------

#[test]
fn shifts_by_immediate_and_by_sar() {
    let r = exec(17, |a| {
        a.movi(2, -16); // 0xfffffff0
        a.slli(3, 2, 4); // 0xffffff00
        a.srai(4, 2, 4); // 0xffffffff
        a.srli(5, 2, 4); // 0x0fffffff
        a.movi(6, 8);
        a.ssr(6); // SAR = 8
        a.srl(7, 2); // 0x00ffffff
        a.sra(8, 2); // 0xffffffff
        a.ssl(6); // SAR = 24
        a.sll(9, 2); // 0xfffff000
        a.movi(10, 0x123);
        a.movi(11, 0x456);
        a.ssai(4);
        a.src(12, 10, 11); // (0x123:0x456) >> 4 = 0x30000045
        a.movi(13, 1);
        a.ssa8l(13); // SAR = 8
        a.rsr(14, SAR);
    });
    let c = &r.cpu;
    assert_eq!(c.a(3), 0xffff_ff00);
    assert_eq!(c.a(4), 0xffff_ffff);
    assert_eq!(c.a(5), 0x0fff_ffff);
    assert_eq!(c.a(7), 0x00ff_ffff);
    assert_eq!(c.a(8), 0xffff_ffff);
    assert_eq!(c.a(9), 0xffff_f000);
    assert_eq!(c.a(12), 0x3000_0045);
    assert_eq!(c.a(14), 8);
}

#[test]
fn ssa8b_and_a_sar_of_32() {
    // SSA8B: SAR ← 32 − 8 * AR[s][1:0]; SSL of 0 gives SAR = 32, and SLL
    // then shifts by 32 − 32 = 0.
    let r = exec(6, |a| {
        a.movi(2, 1);
        a.ssa8b(2);
        a.rsr(3, SAR); // 24
        a.movi(4, 0);
        a.ssl(4);
        a.sll(5, 2); // 1 << 0
    });
    assert_eq!(r.cpu.a(3), 24);
    assert_eq!(r.cpu.a(5), 1);
}

// ---------------------------------------------------------------------------
// Multiply and divide
// ---------------------------------------------------------------------------

#[test]
fn multiplies() {
    let r = exec(10, |a| {
        a.movi(2, -3);
        a.movi(3, 0x7ff);
        a.mul16u(4, 2, 3); // 0xfffd * 0x7ff
        a.mul16s(5, 2, 3); // -3 * 2047
        a.mull(6, 2, 3);
        a.muluh(7, 2, 3); // (0xfffffffd * 0x7ff) >> 32 = 0x7fe
        a.mulsh(8, 2, 3); // -1
        a.movi(9, -1);
        a.muluh(10, 9, 9); // 0xfffffffe
        a.mulsh(11, 9, 9); // 0
    });
    let c = &r.cpu;
    assert_eq!(c.a(4), 0xfffd * 0x7ff);
    assert_eq!(c.a(5), (-3i32 * 2047) as u32);
    assert_eq!(c.a(6), (-3i32 * 2047) as u32);
    assert_eq!(c.a(7), 0x7fe);
    assert_eq!(c.a(8), u32::MAX);
    assert_eq!(c.a(10), 0xffff_fffe);
    assert_eq!(c.a(11), 0);
}

#[test]
fn divides_including_the_overflow_case() {
    let r = exec(12, |a| {
        a.movi(2, -7);
        a.movi(3, 2);
        a.quos(4, 2, 3); // -3 (toward zero)
        a.rems(5, 2, 3); // -1
        a.quou(6, 2, 3); // 0x7ffffffc
        a.remu(7, 2, 3); // 1
        a.movi(8, 1);
        a.slli(8, 8, 31); // 0x80000000
        a.movi(9, -1);
        a.quos(10, 8, 9); // wraps: 0x80000000
        a.rems(11, 8, 9); // 0
        a.nop();
    });
    let c = &r.cpu;
    assert_eq!(c.a(4), -3i32 as u32);
    assert_eq!(c.a(5), -1i32 as u32);
    assert_eq!(c.a(6), 0x7fff_fffc);
    assert_eq!(c.a(7), 1);
    assert_eq!(c.a(10), 0x8000_0000);
    assert_eq!(c.a(11), 0);
}

#[test]
fn a_zero_divisor_raises_integer_divide_by_zero() {
    let r = run(|a| {
        a.movi(2, 5);
        a.movi(3, 0);
        a.quou(4, 2, 3);
    });
    r.parking_vectors();
    r.steps(3);
    let c = &r.cpu;
    assert_eq!(c.pc(), USER_VEC, "PS.UM is set, so the user vector");
    assert_eq!(c.sr(EXCCAUSE), Some(cause::DIVIDE_BY_ZERO));
    assert_eq!(c.sr(EPC1), Some(0x4000_0406), "EPC names the faulting quou");
    assert_ne!(c.sr(PS).unwrap() & ps::EXCM, 0);
}

// ---------------------------------------------------------------------------
// Loads and stores
// ---------------------------------------------------------------------------

#[test]
fn loads_and_stores_of_every_width() {
    let r = run(|a| {
        let lit = a.label();
        let over = a.label();
        a.j(over);
        a.align(4, 0);
        a.bind(lit);
        a.word(DRAM + 0x100);
        a.bind(over);
        a.l32r(2, lit);
        a.movi(3, -2); // 0xfffffffe
        a.s32i(3, 2, 0);
        a.l8ui(4, 2, 0); // 0xfe
        a.l16ui(5, 2, 0); // 0xfffe
        a.l16si(6, 2, 0); // -2
        a.movi(7, 0x5a);
        a.s8i(7, 2, 1);
        a.l32i(8, 2, 0); // 0xffff5afe
        a.movi(9, 0x234);
        a.s16i(9, 2, 2);
        a.l32i_n(10, 2, 0); // 0x12345afe
        a.s32i_n(10, 2, 4);
        a.l32i(11, 2, 4);
    });
    r.steps(15);
    let c = &r.cpu;
    assert_eq!(c.a(2), DRAM + 0x100);
    assert_eq!(c.a(4), 0xfe);
    assert_eq!(c.a(5), 0xfffe);
    assert_eq!(c.a(6), -2i32 as u32);
    assert_eq!(c.a(8), 0xffff_5afe);
    assert_eq!(c.a(10), 0x0234_5afe);
    assert_eq!(c.a(11), 0x0234_5afe);
}

#[test]
fn an_unaligned_word_is_handled_by_the_hardware() {
    // core-isa.h: XCHAL_UNALIGNED_LOAD_HW / _STORE_HW on both parts.
    let r = Rig::esp32();
    r.normal_ps();
    r.w32(DRAM, 0x4433_2211);
    r.w32(DRAM + 4, 0x8877_6655);
    r.cpu.set_a(2, DRAM + 1);
    r.program(|a| a.l32i(3, 2, 0));
    r.steps(1);
    assert_eq!(r.cpu.a(3), 0x5544_3322);
}

#[test]
fn a_load_from_nothing_raises_load_store_error_with_the_address() {
    let r = Rig::esp32();
    r.normal_ps();
    r.parking_vectors();
    r.cpu.set_a(2, 0x6000_0000);
    r.program(|a| a.l32i(3, 2, 8));
    r.steps(1);
    let c = &r.cpu;
    assert_eq!(c.pc(), USER_VEC);
    assert_eq!(c.sr(EXCCAUSE), Some(cause::LOAD_STORE_ERROR));
    assert_eq!(c.sr(EXCVADDR), Some(0x6000_0008));
    assert_eq!(c.bus_faults(), 1);
}

#[test]
fn region_protection_refuses_by_attribute() {
    // Table 4–104: attribute 15 is illegal for every access; the ESP32's
    // startup code sets it on the region at zero to catch NULL.
    let r = run(|a| {
        a.movi(2, 0);
        a.movi(3, 15);
        a.wdtlb(3, 2);
        a.rdtlb1(4, 2);
        a.l32i(5, 2, 0);
    });
    r.parking_vectors();
    r.steps(5);
    let c = &r.cpu;
    assert_eq!(c.a(4), 15);
    assert_eq!(c.pc(), USER_VEC);
    assert_eq!(c.sr(EXCCAUSE), Some(cause::LOAD_PROHIBITED));
    assert_eq!(c.sr(EXCVADDR), Some(0));
}

#[test]
fn a_fetch_from_a_forbidden_region_is_inst_fetch_prohibited() {
    let r = run(|a| {
        a.movi(2, 0);
        a.slli(2, 2, 1);
        a.movi(3, 15);
        a.movi(4, 0x3f);
        a.slli(4, 4, 26); // 0xfc000000 -> region 7
        a.witlb(3, 4);
        a.jx(4);
    });
    r.parking_vectors();
    r.steps(8);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::INSTR_FETCH_PROHIBITED));
    assert_eq!(r.cpu.sr(EXCVADDR), Some(0xfc00_0000));
}

// ---------------------------------------------------------------------------
// Branches, jumps and calls
// ---------------------------------------------------------------------------

/// Run a two-way branch test: `setup` loads registers, `branch` emits the
/// branch to a "taken" label; the result says which way it went.
fn taken(setup: impl FnOnce(&mut Asm), branch: impl FnOnce(&mut Asm, super::asm::L)) -> bool {
    let r = run(|a| {
        let yes = a.label();
        let done = a.label();
        setup(a);
        branch(a, yes);
        a.movi(15, 0);
        a.j(done);
        a.bind(yes);
        a.movi(15, 1);
        a.bind(done);
        a.nop();
    });
    for _ in 0..20 {
        r.cpu.step();
    }
    r.cpu.a(15) == 1
}

fn regs(x: i32, y: i32) -> impl FnOnce(&mut Asm) {
    move |a: &mut Asm| {
        a.movi(2, x);
        a.movi(3, y);
    }
}

#[test]
fn the_b_group_compares_as_the_manual_says() {
    // Table 7-238's r field: 0 BNONE, 1 BEQ, 2 BLT, 3 BLTU, 4 BALL, 5 BBC,
    // 8 BANY, 9 BNE, 10 BGE, 11 BGEU, 12 BNALL, 13 BBS.
    let cases: &[(u32, i32, i32, bool)] = &[
        (0, 0b1010, 0b0101, true),
        (0, 0b1010, 0b0010, false),
        (1, 5, 5, true),
        (1, 5, 6, false),
        (2, -1, 0, true),
        (2, 0, -1, false),
        (3, -1, 0, false),
        (3, 0, -1, true),
        (4, 0b1110, 0b0110, true),
        (4, 0b1010, 0b0110, false),
        (5, 0b100, 2, false),
        (5, 0b100, 1, true),
        (8, 0b1010, 0b0010, true),
        (9, 5, 6, true),
        (10, 0, -1, true),
        (10, -2, -1, false),
        (11, -1, 0, true),
        (12, 0b1010, 0b0110, true),
        (12, 0b1110, 0b0110, false),
        (13, 0b100, 2, true),
        (13, 0b100, 0x21, false), // the bit number is taken mod 32
    ];
    for &(cond, x, y, want) in cases {
        assert_eq!(
            taken(regs(x, y), |a, l| a.b(cond, 2, 3, l)),
            want,
            "cond {cond} with {x}, {y}"
        );
    }
}

#[test]
fn the_named_branches_are_the_b_group_rows() {
    assert!(taken(regs(4, 4), |a, l| a.beq(2, 3, l)));
    assert!(taken(regs(4, 5), |a, l| a.bne(2, 3, l)));
    assert!(taken(regs(0, -1), |a, l| a.bltu(2, 3, l)));
    assert!(taken(regs(-1, 0), |a, l| a.bgeu(2, 3, l)));
    // And on the default configuration, which is the ESP32's.
    assert_eq!(Config::default(), Config::ESP32);
}

#[test]
fn branches_against_zero_and_constants() {
    assert!(taken(regs(0, 0), |a, l| a.beqz(2, l)));
    assert!(!taken(regs(1, 0), |a, l| a.beqz(2, l)));
    assert!(taken(regs(1, 0), |a, l| a.bnez(2, l)));
    assert!(taken(regs(-1, 0), |a, l| a.bz(2, 2, l))); // bltz
    assert!(taken(regs(0, 0), |a, l| a.bz(3, 2, l))); // bgez
    // B4CONST[0] is -1, [11] is 16.
    assert!(taken(regs(-1, 0), |a, l| a.bi0(0, 2, 0, l))); // beqi -1
    assert!(taken(regs(16, 0), |a, l| a.bi0(0, 2, 11, l))); // beqi 16
    assert!(taken(regs(15, 0), |a, l| a.bi0(2, 2, 11, l))); // blti 16
    assert!(!taken(regs(16, 0), |a, l| a.bi0(2, 2, 11, l)));
    assert!(taken(regs(3, 0), |a, l| a.bi0(1, 2, 2, l))); // bnei 2
    // B4CONSTU[0] is 32768.
    assert!(taken(regs(-1, 0), |a, l| a.bi1(3, 2, 0, l))); // bgeui 32768
    assert!(taken(regs(5, 0), |a, l| a.bi1(2, 2, 0, l))); // bltui 32768
    // BBCI/BBSI on bits 0, 16 and 31.
    assert!(taken(regs(1, 0), |a, l| a.bbsi(2, 0, l)));
    assert!(taken(regs(-2, 0), |a, l| a.bbci(2, 0, l)));
    assert!(taken(regs(-1, 0), |a, l| a.bbsi(2, 31, l)));
    assert!(!taken(regs(0x7ff, 0), |a, l| a.bbsi(2, 16, l)));
    // BEQZ.N / BNEZ.N reach forward only.
    assert!(taken(regs(0, 0), |a, l| a.beqz_n(2, l)));
    assert!(taken(regs(9, 0), |a, l| a.bnez_n(2, l)));
}

#[test]
fn call0_callx0_ret_and_jx() {
    let r = run(|a| {
        let f = a.label();
        let g = a.label();
        let end = a.label();
        a.call(0, f);
        a.mov(5, 2); // after return: a2 = 7
        a.movi(6, 0);
        a.callx(0, 7); // to g through a7
        a.j(end);
        a.align(4, 0);
        a.bind(f);
        a.movi(2, 7);
        a.ret();
        a.align(4, 0);
        a.bind(g);
        a.movi(6, 9);
        a.ret_n();
        a.bind(end);
        a.movi(8, 1);
    });
    // `g` sits at the second aligned slot after `f`'s six bytes.
    let g = 0x4000_0400 + 15 + 1 + 8;
    r.cpu.set_a(7, g);
    r.steps(10);
    assert_eq!(r.cpu.a(5), 7);
    assert_eq!(r.cpu.a(6), 9, "callx0 reached g and ret.n came back");
    assert_eq!(r.cpu.a(8), 1);
}

#[test]
fn a_call_saves_the_address_after_itself_and_targets_a_word() {
    // CALL0's target is ((PC & ~3) + (offset << 2) + 4) — from an address
    // that is not word-aligned, the call still lands on a word.
    let r = run(|a| {
        let f = a.label();
        a.nop_n(); // misalign the call
        a.call(0, f);
        a.nop();
        a.align(4, 0);
        a.bind(f);
        a.nop();
    });
    r.steps(2);
    assert_eq!(r.cpu.pc() & 3, 0);
    assert_eq!(r.cpu.a(0), 0x4000_0402 + 3);
}

// ---------------------------------------------------------------------------
// The register window
// ---------------------------------------------------------------------------

#[test]
fn call4_entry_retw_rotate_and_return() {
    let r = run(|a| {
        let f = a.label();
        let done = a.label();
        a.movi(6, 21); // the callee's a2
        a.call(1, f);
        a.mov(10, 6); // the callee's result came back in a6
        a.j(done);
        a.align(4, 0);
        a.bind(f);
        a.entry(1, 32);
        a.add(2, 2, 2);
        a.retw_n();
        a.bind(done);
        a.nop();
    });
    r.cpu.set_a(1, STACK);
    r.steps(3); // movi a6, call4, entry
    assert_eq!(r.cpu.sr(WINDOWBASE), Some(1), "ENTRY rotated by CALLINC");
    assert_eq!(r.cpu.a(1), STACK - 32, "and allocated the frame");
    assert_eq!(r.cpu.a(2), 21);
    assert_eq!(
        r.cpu.a(0) >> 30,
        1,
        "the return address carries the increment"
    );
    assert_eq!(r.cpu.sr(WINDOWSTART), Some(0b11));
    r.steps(2); // add, retw.n
    assert_eq!(r.cpu.sr(WINDOWBASE), Some(0));
    assert_eq!(
        r.cpu.sr(WINDOWSTART),
        Some(0b01),
        "RETW clears the callee's bit"
    );
    r.steps(1);
    assert_eq!(r.cpu.a(10), 42);
}

/// Recursive `sum(n) = n + sum(n - 1)` with `CALL8`, deep enough to spill
/// and refill the whole register file several times.
fn recursion(depth: i32) -> Rig {
    let r = Rig::esp32();
    r.normal_ps();
    r.window_vectors();
    r.program(|a| {
        let f = a.label();
        let base = a.label();
        let done = a.label();
        a.movi(10, depth); // the callee's a2
        a.call(2, f);
        a.mov(2, 10);
        a.j(done);
        a.align(4, 0);
        a.bind(f);
        a.entry(1, 32);
        a.beqz(2, base);
        a.addi(10, 2, -1);
        a.call(2, f);
        a.add(2, 2, 10);
        a.retw();
        a.bind(base);
        a.retw_n();
        a.bind(done);
        let spin = a.mark();
        a.j(spin);
    });
    r.cpu.set_a(1, STACK);
    // The outermost frame has no caller, but the overflow-8 handler reads
    // "call[j-1]'s sp" from 12 bytes below its stack pointer to find where
    // to put a4..a7 (§4.7.1.6). Give it somewhere real, as a thread's
    // initial stack frame does.
    r.w32(STACK - 12, STACK + 0x100);
    r
}

#[test]
fn deep_recursion_spills_and_refills_through_the_window_handlers() {
    let r = recursion(40);
    let (mut overflows, mut underflows, mut last) = (0, 0, 0);
    for _ in 0..20_000 {
        let pc = r.cpu.pc();
        if pc == VEC + 0x80 {
            overflows += 1;
        }
        if pc == VEC + 0xc0 {
            underflows += 1;
        }
        r.cpu.step();
        if r.cpu.pc() == pc && last == pc {
            break;
        }
        last = pc;
    }
    assert_eq!(r.cpu.a(2), (1..=40).sum::<u32>(), "sum of 1..=40");
    // Sixteen quads hold eight CALL8 frames; forty calls deep spill and
    // refill the rest, one frame at a time.
    assert!(overflows >= 32, "{overflows} overflows");
    assert_eq!(overflows, underflows, "every spilled frame comes back");
    assert_eq!(r.cpu.sr(WINDOWBASE), Some(0));
    assert_eq!(r.cpu.sr(WINDOWSTART), Some(1));
}

#[test]
fn movsp_raises_alloca_when_the_caller_is_not_in_the_file() {
    // §6, MOVSP: WindowStart[WindowBase-3..WindowBase-1] all zero → Alloca.
    let r = run(|a| a.movsp(1, 2));
    r.parking_vectors();
    r.steps(1);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::ALLOCA));
    // With the caller's bit set it is a plain move.
    let r = run(|a| a.movsp(1, 2));
    r.cpu.set_sr(WINDOWBASE, 1);
    r.cpu.set_sr(WINDOWSTART, 0b11);
    r.cpu.set_a(2, 0x1234);
    r.steps(1);
    assert_eq!(r.cpu.a(1), 0x1234);
}

#[test]
fn rotw_moves_the_window_and_a_reference_into_an_occupied_quad_overflows() {
    let r = run(|a| {
        a.rotw(3);
        a.rotw(-3);
        a.movi(4, 1); // quad 1: WindowStart[WB+1] set below → overflow
    });
    r.window_vectors();
    // Quad 1 holds a four-register frame (the next frame starts at quad 2).
    r.cpu.set_sr(WINDOWSTART, 0b111);
    r.steps(2);
    assert_eq!(r.cpu.sr(WINDOWBASE), Some(0));
    r.steps(1);
    assert_eq!(r.cpu.pc(), VEC, "WindowOverflow4: WindowStart[m+1] is set");
    assert_eq!(r.cpu.sr(WINDOWBASE), Some(1));
    assert_ne!(r.cpu.sr(PS).unwrap() & ps::EXCM, 0);
    assert_eq!((r.cpu.sr(PS).unwrap() >> 8) & 15, 0, "PS.OWB");
}

#[test]
fn retw_with_no_increment_is_illegal() {
    let r = run(|a| {
        a.movi(0, 0x100);
        a.retw();
    });
    r.parking_vectors();
    r.steps(2);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::ILLEGAL));
}

// ---------------------------------------------------------------------------
// Loops
// ---------------------------------------------------------------------------

#[test]
fn a_zero_overhead_loop_runs_its_count() {
    let r = run(|a| {
        let end = a.label();
        a.movi(2, 10);
        a.movi(3, 0);
        a.lp(8, 2, end);
        a.addi(3, 3, 3);
        a.bind(end);
        a.nop();
    });
    r.steps(3 + 10);
    assert_eq!(r.cpu.a(3), 30);
    assert_eq!(r.cpu.sr(LCOUNT), Some(0));
}

#[test]
fn loopnez_and_loopgtz_skip_an_empty_count() {
    for (kind, count) in [(9u32, 0i32), (10, 0), (10, -5)] {
        let r = run(|a| {
            let end = a.label();
            a.movi(2, count);
            a.movi(3, 0);
            a.lp(kind, 2, end);
            a.addi(3, 3, 1);
            a.bind(end);
            a.addi(3, 3, 100);
        });
        r.steps(4);
        assert_eq!(r.cpu.a(3), 100, "kind {kind} count {count}");
    }
}

#[test]
fn a_taken_branch_to_lend_leaves_the_loop() {
    // §4.3.2.4: only the sequential nextPC loops back.
    let r = run(|a| {
        let end = a.label();
        a.movi(2, 5);
        a.movi(3, 0);
        a.lp(8, 2, end);
        a.addi(3, 3, 1);
        a.j(end);
        a.bind(end);
        a.addi(3, 3, 100);
    });
    r.steps(6);
    assert_eq!(r.cpu.a(3), 101);
}

#[test]
fn loops_do_not_loop_with_excm_set() {
    let r = run(|a| {
        let end = a.label();
        a.movi(2, 5);
        a.movi(3, 0);
        a.lp(8, 2, end);
        a.addi(3, 3, 1);
        a.bind(end);
        a.addi(3, 3, 100);
    });
    r.cpu.set_sr(PS, ps::WOE | ps::EXCM);
    r.steps(5);
    assert_eq!(r.cpu.a(3), 101, "CLOOPENABLE is PS.EXCM = 0");
}

// ---------------------------------------------------------------------------
// Exceptions
// ---------------------------------------------------------------------------

#[test]
fn syscall_goes_to_the_user_or_kernel_vector_by_ps_um() {
    for (um, vec) in [(true, USER_VEC), (false, KERNEL_VEC)] {
        let r = run(|a| a.syscall());
        r.parking_vectors();
        r.cpu
            .set_sr(PS, if um { ps::UM | ps::WOE } else { ps::WOE });
        r.steps(1);
        assert_eq!(r.cpu.pc(), vec);
        assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::SYSCALL));
        assert_eq!(r.cpu.sr(EPC1), Some(0x4000_0400));
    }
}

#[test]
fn rfe_returns_and_clears_excm() {
    let r = run(|a| a.syscall());
    r.asm_at(USER_VEC, |a| {
        a.rsr(2, EPC1);
        a.addi(2, 2, 3);
        a.wsr(2, EPC1);
        a.rfe();
    });
    r.steps(5);
    assert_eq!(r.cpu.pc(), 0x4000_0403);
    assert_eq!(r.cpu.sr(PS).unwrap() & ps::EXCM, 0);
}

#[test]
fn an_exception_with_excm_set_is_a_double_exception() {
    let r = run(|a| a.ill());
    r.parking_vectors();
    r.cpu.set_sr(PS, ps::UM | ps::WOE | ps::EXCM);
    r.steps(1);
    assert_eq!(r.cpu.pc(), DOUBLE_VEC);
    assert_eq!(r.cpu.sr(DEPC), Some(0x4000_0400));
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::ILLEGAL));
}

#[test]
fn an_unknown_encoding_and_a_missing_special_register_are_illegal() {
    // op0 = 14 is reserved on both parts (Table 7-192).
    let r = run(|a| a.bytes(&[0x0e, 0, 0]));
    r.parking_vectors();
    r.steps(1);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::ILLEGAL));
    // LITBASE (5) is an option neither part has.
    let r = run(|a| a.rsr(2, 5));
    r.parking_vectors();
    r.steps(1);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::ILLEGAL));
    // PRID is read-only.
    let r = run(|a| a.wsr(2, PRID));
    r.parking_vectors();
    r.steps(1);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::ILLEGAL));
}

#[test]
fn break_raises_the_debug_exception_below_debuglevel_only() {
    let r = run(|a| a.brk(1, 2));
    r.parking_vectors();
    r.steps(1);
    assert_eq!(r.cpu.pc(), VEC + 0x280, "InterruptVector[DEBUGLEVEL = 6]");
    assert_eq!(r.cpu.sr(DEBUGCAUSE), Some(debugcause::BREAK));
    assert_eq!(r.cpu.sr(182), Some(0x4000_0400), "EPC6");
    assert_eq!(r.cpu.sr(PS).unwrap() & ps::INTLEVEL, 6);
    // At INTLEVEL 6 it is a no-op.
    let r = run(|a| a.break_n(0));
    r.cpu.set_sr(PS, ps::WOE | 6);
    r.steps(1);
    assert_eq!(r.cpu.pc(), 0x4000_0402);
}

#[test]
fn armed_exits_leave_the_core_instead_of_vectoring() {
    let r = run(|a| {
        a.syscall();
        a.brk(0, 0);
    });
    r.cpu
        .set_exit_mask(ExitMask::USER.with(ExitReason::BREAKPOINT));
    let (_, exit) = r.cpu.step_to_exit();
    let exit = exit.expect("syscall exits");
    assert_eq!(exit.reason, ExitReason::SYSCALL);
    assert_eq!(exit.pc, 0x4000_0400);
    assert_eq!(exit.resume_pc(), 0x4000_0403);
    r.cpu.set_pc(0x4000_0403);
    let (_, exit) = r.cpu.step_to_exit();
    assert_eq!(exit.unwrap().reason, ExitReason::BREAKPOINT);
}

// ---------------------------------------------------------------------------
// Interrupts and timers
// ---------------------------------------------------------------------------

#[test]
fn a_level_one_interrupt_is_taken_through_the_general_vector() {
    // Interrupt 0 is level-sensitive, level 1 (ESP32 TRM Table 8.3-2).
    let r = run(|a| {
        a.nop();
        a.nop();
    });
    r.parking_vectors();
    r.cpu.set_sr(INTENABLE, 1);
    r.steps(1);
    r.cpu.set_interrupt(0, true);
    r.steps(1);
    assert_eq!(r.cpu.pc(), USER_VEC);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::LEVEL1_INTERRUPT));
    assert_eq!(
        r.cpu.sr(EPC1),
        Some(0x4000_0403),
        "the instruction not yet run"
    );
    assert_eq!(
        r.cpu.sr(INTERRUPT).unwrap() & 1,
        1,
        "a level shows the live pin"
    );
}

#[test]
fn a_high_priority_interrupt_uses_its_own_epc_eps_and_vector() {
    // Interrupt 24 is level 4.
    let r = run(|a| {
        a.nop();
        a.nop();
    });
    r.parking_vectors();
    r.asm_at(VEC + 0x200, |a| a.rfi(4));
    r.cpu.set_sr(INTENABLE, 1 << 24);
    r.cpu.set_interrupt(24, true);
    let before = r.cpu.sr(PS).unwrap();
    r.steps(1);
    assert_eq!(r.cpu.pc(), VEC + 0x200);
    assert_eq!(r.cpu.sr(180), Some(0x4000_0400), "EPC4");
    assert_eq!(r.cpu.sr(196), Some(before), "EPS4");
    assert_eq!(r.cpu.sr(PS).unwrap() & ps::INTLEVEL, 4);
    r.cpu.set_interrupt(24, false);
    r.steps(1); // rfi 4
    assert_eq!(r.cpu.pc(), 0x4000_0400);
    assert_eq!(r.cpu.sr(PS), Some(before));
}

#[test]
fn excm_masks_up_to_excmlevel_and_no_further() {
    let r = run(|a| a.nop());
    r.parking_vectors();
    // Level 3 (interrupt 23) is masked under EXCM; level 4 (24) is not.
    r.cpu.set_sr(PS, ps::WOE | ps::UM | ps::EXCM);
    r.cpu.set_sr(INTENABLE, (1 << 23) | (1 << 24));
    r.cpu.set_interrupt(23, true);
    r.steps(1);
    assert_eq!(r.cpu.pc(), 0x4000_0403, "level 3 is masked by EXCMLEVEL");
    r.cpu.set_pc(0x4000_0400);
    r.cpu.set_interrupt(24, true);
    r.steps(1);
    assert_eq!(r.cpu.pc(), VEC + 0x200, "level 4 is above it");
}

#[test]
fn the_highest_pending_level_wins() {
    let r = run(|a| a.nop());
    r.parking_vectors();
    r.cpu.set_sr(INTENABLE, u32::MAX);
    r.cpu.set_interrupt(0, true); // level 1
    r.cpu.set_interrupt(19, true); // level 2
    r.cpu.set_interrupt(26, true); // level 5
    r.steps(1);
    assert_eq!(r.cpu.pc(), VEC + 0x240);
}

#[test]
fn the_nmi_is_taken_whatever_the_level_and_only_on_an_edge() {
    let r = run(|a| {
        a.nop();
        a.nop();
    });
    r.parking_vectors();
    r.cpu.set_sr(PS, ps::WOE | 15);
    r.cpu.set_interrupt(14, true);
    r.steps(1);
    assert_eq!(r.cpu.pc(), VEC + 0x2c0);
    assert_eq!(r.cpu.sr(183), Some(0x4000_0400), "EPC7");
    // Still asserted: no second NMI.
    r.cpu.set_pc(0x4000_0400);
    r.steps(1);
    assert_eq!(r.cpu.pc(), 0x4000_0403);
}

#[test]
fn edge_and_software_interrupts_latch_until_intclear() {
    let r = run(|a| a.nop());
    // 10 is an edge, 7 is software.
    r.cpu.set_interrupt(10, true);
    r.cpu.set_interrupt(10, false);
    r.cpu.set_sr(PS, ps::WOE | 15);
    r.steps(1);
    assert_eq!(r.cpu.sr(INTERRUPT).unwrap() & (1 << 10), 1 << 10, "latched");
    assert!(r.cpu.set_sr(INTERRUPT, (1 << 7) | (1 << 0))); // INTSET
    assert_eq!(
        r.cpu.sr(INTERRUPT).unwrap() & 0x481,
        0x480,
        "INTSET sets software bits only"
    );
    r.cpu.set_sr(INTCLEAR, (1 << 10) | (1 << 7));
    assert_eq!(r.cpu.sr(INTERRUPT).unwrap() & 0x480, 0);
}

#[test]
fn ccount_counts_accesses_and_ccompare_raises_its_timer() {
    let r = run(|a| {
        a.rsr(2, CCOUNT);
        a.l32i(3, 1, 0);
        a.rsr(4, CCOUNT);
        a.nop();
        a.nop();
        a.nop();
    });
    r.cpu.set_a(1, DRAM);
    r.steps(3);
    // rsr = fetch (1, counted before the read); l32i = fetch + load;
    // rsr = fetch.
    assert_eq!(r.cpu.a(2), 1);
    assert_eq!(r.cpu.a(4), 4);
    let now = r.cpu.sr(CCOUNT).unwrap();
    r.cpu.set_sr(CCOMPARE0, now + 2);
    r.steps(1);
    assert_eq!(r.cpu.sr(INTERRUPT).unwrap() & (1 << 6), 0);
    r.steps(1);
    assert_eq!(
        r.cpu.sr(INTERRUPT).unwrap() & (1 << 6),
        1 << 6,
        "timer 0 is interrupt 6"
    );
    r.cpu.set_sr(CCOMPARE0, 0);
    assert_eq!(
        r.cpu.sr(INTERRUPT).unwrap() & (1 << 6),
        0,
        "writing CCOMPARE clears it"
    );
}

#[test]
fn waiti_sleeps_to_the_next_timer_match_exactly() {
    // Stepping one idle cycle at a time and skipping must agree.
    let build = || {
        let r = run(|a| {
            a.waiti(0);
            a.movi(2, 1);
        });
        r.parking_vectors();
        r.cpu.set_sr(INTENABLE, 1 << 6);
        r.cpu.set_sr(CCOMPARE0, 1000);
        r
    };
    let stepped = build();
    let mut n = 0;
    while stepped.cpu.pc() != USER_VEC && n < 5000 {
        stepped.cpu.step();
        n += 1;
    }
    let skipped = build();
    let used = skipped.cpu.run(1003);
    assert!(used >= 1003);
    assert_eq!(skipped.cpu.pc(), USER_VEC);
    assert_eq!(stepped.cpu.sr(EPC1), Some(0x4000_0403));
    assert_eq!(skipped.cpu.sr(EPC1), Some(0x4000_0403));
    // Both woke at the match and spent the same cycles getting there.
    assert_eq!(
        stepped.cpu.cycles() - u64::from(stepped.cpu.sr(CCOUNT).unwrap()),
        skipped.cpu.cycles() - u64::from(skipped.cpu.sr(CCOUNT).unwrap())
    );
}

// ---------------------------------------------------------------------------
// MAC16
// ---------------------------------------------------------------------------

#[test]
fn mac16_multiplies_accumulates_and_loads() {
    let r = run(|a| {
        a.movi(2, -3); // low half 0xfffd
        a.movi(3, 0x7ff);
        a.slli(4, 3, 16); // high half 0x7ff
        a.mac(7, 1, 0, 0, 2, 3); // mul.aa.ll: -3 * 2047
        a.mac(7, 2, 2, 0, 2, 4); // mula.aa.lh: + (-3 * 2047)
        a.rsr(5, ACCLO);
        a.rsr(6, ACCHI);
        a.mac(7, 0, 0, 0, 2, 3); // umul.aa.ll: 0xfffd * 0x7ff
        a.rsr(7, ACCLO);
        a.ldinc(0, 8); // m0 <- [a8 + 4], a8 += 4
        a.ldinc(2, 8); // m2 <- [a8 + 4]
        a.mac(2, 1, 0, 0, 0, 0); // mul.dd.ll m0, m2
        a.rsr(9, ACCLO);
    });
    r.cpu.set_a(8, DRAM);
    r.w32(DRAM + 4, 100);
    r.w32(DRAM + 8, (-5i32) as u32);
    r.steps(13);
    let c = &r.cpu;
    assert_eq!(c.a(5), (-2 * 3 * 2047i32) as u32);
    assert_eq!(c.a(6), u32::MAX, "ACCHI reads sign-extended");
    assert_eq!(c.a(7), 0xfffd * 0x7ff);
    assert_eq!(c.a(8), DRAM + 8);
    assert_eq!(c.a(9), (-500i32) as u32);
}

// ---------------------------------------------------------------------------
// Booleans
// ---------------------------------------------------------------------------

#[test]
fn boolean_registers_reduce_combine_move_and_branch() {
    let r = run(|a| {
        let yes = a.label();
        a.movi(2, 0b0110_0000);
        a.wsr(2, BR);
        a.any4(0, 4); // b0 = any(b4..b7) = 1
        a.all4(1, 4); // b1 = all(b4..b7) = 0
        a.xorb(2, 0, 1); // b2 = 1
        a.orbc(3, 1, 0); // b3 = 0 | !1 = 0
        a.movi(3, 9);
        a.movi(4, 0);
        a.movt(4, 3, 2); // b2 true: a4 = 9
        a.bt(0, yes);
        a.movi(5, 1);
        a.bind(yes);
        a.rsr(6, BR);
    });
    r.steps(11);
    let c = &r.cpu;
    assert_eq!(c.a(4), 9);
    assert_eq!(c.a(5), 0, "bt b0 was taken");
    assert_eq!(c.a(6) & 0xf, 0b0101);
}

// ---------------------------------------------------------------------------
// Atomics and special registers
// ---------------------------------------------------------------------------

#[test]
fn s32c1i_stores_only_on_a_match_and_returns_the_old_value() {
    let r = run(|a| {
        a.movi(2, 5);
        a.wsr(2, SCOMPARE1);
        a.movi(3, 9);
        a.s32c1i(3, 1, 0); // memory 5 == 5: store 9, a3 = 5
        a.movi(4, 7);
        a.s32c1i(4, 1, 0); // memory 9 != 5: no store, a4 = 9
    });
    r.cpu.set_a(1, DRAM);
    r.w32(DRAM, 5);
    r.steps(6);
    assert_eq!(r.cpu.a(3), 5);
    assert_eq!(r.cpu.a(4), 9);
    assert_eq!(r.r32(DRAM), 9);
}

#[test]
fn xsr_rsil_threadptr_prid() {
    let r = run(|a| {
        a.movi(2, 0x55);
        a.wsr(2, 244); // MISC0
        a.movi(3, 0x66);
        a.xsr(3, 244); // a3 = 0x55, MISC0 = 0x66
        a.rsr(4, 244);
        a.rsil(5, 3); // a5 = old PS, PS.INTLEVEL = 3
        a.rsr(6, PS);
        a.movi(7, 0x123);
        a.wur(7, 231);
        a.rur(8, 231);
        a.rsr(9, PRID);
    });
    r.steps(11);
    let c = &r.cpu;
    assert_eq!(c.a(3), 0x55);
    assert_eq!(c.a(4), 0x66);
    assert_eq!(c.a(5), ps::WOE | ps::UM);
    assert_eq!(c.a(6), ps::WOE | ps::UM | 3);
    assert_eq!(c.a(8), 0x123);
    assert_eq!(c.a(9), 0xcdcd);
}

// ---------------------------------------------------------------------------
// The floating-point coprocessor
// ---------------------------------------------------------------------------

#[test]
fn a_float_instruction_with_cpenable_clear_raises_coprocessor0_disabled() {
    let r = run(|a| a.fp0(0, 0, 1, 2));
    r.parking_vectors();
    r.steps(1);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::COPROCESSOR0_DISABLED));
    // So does RUR.FCR — it is coprocessor 0's state.
    let r = run(|a| a.rur(2, 232));
    r.parking_vectors();
    r.steps(1);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::COPROCESSOR0_DISABLED));
}

fn fp(n: usize, f: impl FnOnce(&mut Asm)) -> Rig {
    let r = run(f);
    r.cpu.set_sr(CPENABLE, 1);
    r.steps(n);
    r
}

#[test]
fn float_arithmetic_conversion_and_comparison() {
    let r = fp(15, |a| {
        a.movi(2, 3);
        a.fp0(12, 0, 2, 0); // float.s f0, a2, 0  -> 3.0
        a.movi(3, 1);
        a.fp0(12, 1, 3, 2); // float.s f1, a3, 2  -> 0.25
        a.fp0(0, 2, 0, 1); // add.s f2 = 3.25
        a.fp0(2, 3, 2, 1); // mul.s f3 = 0.8125
        a.fp0(9, 4, 2, 4); // trunc.s a4, f2, 4 -> 52
        a.fp1op(6, 5, 2); // neg.s f5 = -3.25
        a.fp0(14, 5, 5, 0); // utrunc.s a5, f5, 0 -> as trunc.s: -3
        a.fp1(4, 0, 5, 2); // olt.s b0, f5, f2 -> 1
        a.fp1(2, 1, 2, 5); // oeq.s b1 -> 0
        a.rsr(6, BR);
        a.fp0(4, 2, 0, 0); // madd.s f2 += 3*3 -> 12.25
        a.rfr(7, 2);
        a.fp1op(3, 8, 2); // const.s f8, 2 (2.0)
    });
    let c = &r.cpu;
    assert_eq!(c.fr(0), 0x4040_0000);
    assert_eq!(c.fr(1), 0x3e80_0000);
    assert_eq!(c.fr(3), 0x3f50_0000);
    assert_eq!(c.a(4), 52);
    assert_eq!(c.a(5), -3i32 as u32);
    assert_eq!(c.a(6) & 3, 0b01);
    assert_eq!(c.a(7), 0x4144_0000);
    assert_eq!(c.fr(8), 0x4000_0000);
    let (_, fsr) = c.fcr_fsr();
    assert_eq!(fsr & (1 << 7), 1 << 7, "utrunc.s of -3.25 was inexact");
}

#[test]
fn float_conversions_saturate_as_the_summary_says() {
    let r = fp(8, |a| {
        a.movi(2, 0x7f);
        a.slli(2, 2, 24);
        a.wfr(0, 2); // 0x7f000000, huge
        a.fp0(9, 3, 0, 0); // trunc.s -> 0x7fffffff
        a.fp0(14, 4, 0, 0); // utrunc.s -> 0xffffffff
        a.fp1op(6, 1, 0); // neg.s
        a.fp0(9, 5, 1, 0); // trunc.s -> 0x80000000
        a.rur(6, 233);
    });
    let c = &r.cpu;
    assert_eq!(c.a(3), 0x7fff_ffff);
    assert_eq!(c.a(4), 0xffff_ffff);
    assert_eq!(c.a(5), 0x8000_0000);
    assert_ne!(c.a(6) & (1 << 11), 0, "invalid");
}

#[test]
fn rounding_follows_fcr_rm() {
    // 1 / 3 rounds differently up and down.
    for (rm, want) in [
        (0u32, 0x3eaa_aaab),
        (1, 0x3eaa_aaaa),
        (2, 0x3eaa_aaab),
        (3, 0x3eaa_aaaa),
    ] {
        let r = fp(6, |a| {
            a.movi(2, rm as i32);
            a.wur(2, 232);
            a.movi(3, 1);
            a.fp0(12, 0, 3, 0);
            a.movi(4, 3);
            a.fp0(12, 1, 4, 0);
        });
        // Run the published divide sequence through real instructions.
        let seq = |a: &mut Asm| {
            // f0 = a (1.0), f1 = b (3.0); result in f6.
            a.fp1op(7, 2, 1); // div0.s y0(f2), b
            a.fp1op(11, 3, 1); // nexp01.s bN(f3), b
            a.fp1op(3, 4, 1); // const.s e(f4), 1
            a.fp0(6, 4, 3, 2); // maddn.s e, bN, y0
            a.fp1op(0, 5, 2); // mov.s y(f5), y0
            a.fp1op(0, 7, 1); // mov.s ex(f7), b
            a.fp1op(11, 8, 0); // nexp01.s aN(f8), a
            a.fp0(6, 5, 4, 2); // maddn.s y, e, y0
            a.fp1op(3, 4, 1); // const.s e, 1
            a.fp1op(3, 6, 0); // const.s q(f6), 0
            a.fp1op(6, 9, 8); // neg.s r(f9), aN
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
        };
        r.asm_at(0x4000_0400 + 6 * 3, seq);
        r.steps(25);
        assert_eq!(r.cpu.fr(6), want, "rm {rm}");
    }
}

#[test]
fn lsip_post_increments_and_lsi_does_not() {
    let r = run(|a| {
        a.lsip(0, 2, 8);
        a.lsi(1, 2, 0);
        a.ssip(1, 3, 4);
        a.ssi(0, 3, 0);
    });
    r.cpu.set_sr(CPENABLE, 1);
    r.cpu.set_a(2, DRAM);
    r.cpu.set_a(3, DRAM + 0x100);
    r.w32(DRAM, 0x1111);
    r.w32(DRAM + 8, 0x2222);
    r.steps(4);
    assert_eq!(
        r.cpu.fr(0),
        0x1111,
        "post-increment loads from the old base"
    );
    assert_eq!(r.cpu.a(2), DRAM + 8);
    assert_eq!(r.cpu.fr(1), 0x2222);
    assert_eq!(r.r32(DRAM + 0x100), 0x2222);
    assert_eq!(r.cpu.a(3), DRAM + 0x104);
    assert_eq!(r.r32(DRAM + 0x104), 0x1111);
}

// ---------------------------------------------------------------------------
// The two configurations
// ---------------------------------------------------------------------------

#[test]
fn the_s3_has_coprocessor_3_and_not_the_esp32s_double_precision_registers() {
    let r = Rig::new(Config::ESP32S3);
    r.normal_ps();
    r.cpu.set_sr(CPENABLE, 0xff);
    assert_eq!(r.cpu.sr(CPENABLE), Some(0xff));
    r.parking_vectors();
    r.program(|a| a.rur(2, 234));
    r.steps(1);
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::ILLEGAL));
    // The ESP32 has them, and they are not coprocessor 0's: they work with
    // CPENABLE clear, which is how ESP-IDF's context switch saves them.
    let r = Rig::esp32();
    r.normal_ps();
    r.cpu.set_sr(CPENABLE, 0);
    r.program(|a| {
        a.movi(2, 77);
        a.wur(2, 234);
        a.rur(3, 234);
    });
    r.steps(3);
    assert_eq!(r.cpu.a(3), 77);
}

#[test]
fn from_props_picks_the_variant_and_prid() {
    let props = crate::core::props::Props::new()
        .with("variant", "esp32s3")
        .with("prid", 0xabab_u64);
    let cpu = Cpu::from_props(&props).unwrap();
    assert_eq!(cpu.config().release, super::Release::Lx7);
    assert_eq!(cpu.sr(PRID), Some(0xabab));
    let bad = crate::core::props::Props::new().with("variant", "esp8266");
    assert!(Cpu::from_props(&bad).is_err());
}

// ---------------------------------------------------------------------------
// Snapshots, reset, determinism
// ---------------------------------------------------------------------------

fn save_bytes(cpu: &Cpu) -> Result<Vec<u8>> {
    let mut shape = MachineShape::new();
    shape.add_device("cpu", CLASS.name)?;
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("cpu", CLASS.name, CLASS.version)?;
        cpu.save(&mut chunk)?;
    }
    w.to_vec()
}

fn load_into(cpu: &Cpu, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes)?;
    let chunk = reader.load("cpu", CLASS.name, CLASS.version, &Migrations::new())?;
    let mut cr = chunk.reader();
    cpu.load(&mut cr)?;
    cr.end()?;
    Ok(())
}

#[test]
fn a_snapshot_round_trips_to_identical_bytes_and_identical_futures() -> Result<()> {
    let a = recursion(30);
    a.cpu.set_sr(CPENABLE, 1);
    a.cpu.set_fr(3, 0x4049_0fdb);
    a.cpu.set_sr(INTENABLE, 0x1234);
    for _ in 0..700 {
        a.cpu.step();
    }
    let bytes = save_bytes(&a.cpu)?;
    let b = recursion(30);
    load_into(&b.cpu, &bytes)?;
    assert_eq!(
        save_bytes(&b.cpu)?,
        bytes,
        "identical state hash after load"
    );
    // The data RAM holds spilled frames; copy it so both futures see it.
    let mut ram = alloc::vec![0u8; 0x2_0000];
    a.dram.read_at(0, &mut ram).unwrap();
    b.dram.write_at(0, &ram).unwrap();
    for _ in 0..3000 {
        a.cpu.step();
        b.cpu.step();
    }
    assert_eq!(save_bytes(&a.cpu)?, save_bytes(&b.cpu)?);
    assert_eq!(a.cpu.a(2), (1..=30).sum::<u32>());
    Ok(())
}

#[test]
fn a_reset_returns_to_the_reset_vector_with_excm_and_intlevel_15() {
    let r = exec(2, |a| {
        a.movi(2, 1);
        a.movi(3, 2);
    });
    r.cpu.reset(ResetKind::Cold);
    assert_eq!(r.cpu.pc(), 0x4000_0400);
    assert_eq!(r.cpu.sr(PS), Some(ps::EXCM | 15));
    assert_eq!(r.cpu.sr(WINDOWSTART), Some(1));
    assert_eq!(r.cpu.sr(231), Some(0x4000_0000), "VECBASE");
}

#[test]
fn two_identical_runs_are_identical() -> Result<()> {
    let a = recursion(25);
    let b = recursion(25);
    a.cpu.run(10_000);
    b.cpu.run(10_000);
    assert_eq!(save_bytes(&a.cpu)?, save_bytes(&b.cpu)?);
    Ok(())
}

#[test]
fn the_disassembler_reads_through_debug_attributes() {
    let r = run(|a| {
        a.entry(1, 48);
        a.movi_n(2, 5);
        a.retw_n();
    });
    let lines = r.cpu.disassemble(0x4000_0400, 3);
    let text: Vec<_> = lines.iter().map(|l| l.text.as_str()).collect();
    assert_eq!(text, ["entry a1, 48", "movi.n a2, 5", "retw.n"]);
    assert_eq!(lines[1].len, 2);
}

#[test]
fn describe_lists_every_row() {
    let text = super::describe_isa();
    assert_eq!(text.lines().count(), isa::TABLE.len());
    assert!(text.contains("retw.n"));
}

#[test]
fn a_narrow_or_misaligned_access_to_the_instruction_bus_is_a_load_store_error() {
    // The test board's IRAM is at 0x4000_0000, on the instruction bus: a
    // word load is fine and a byte load raises LoadStoreErrorCause.
    for (load, addr) in [(true, IRAM + 0x200), (false, IRAM + 0x202)] {
        let r = run(|a| {
            if load {
                a.l32i(4, 3, 0);
                a.l8ui(5, 3, 0);
            } else {
                a.nop();
                a.s32i(4, 3, 0);
            }
        });
        r.w32(IRAM + 0x200, 0x1122_3344);
        r.cpu.set_a(3, addr);
        r.steps(1);
        if load {
            assert_eq!(r.cpu.a(4), 0x1122_3344);
        }
        r.steps(1);
        assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::LOAD_STORE_ERROR));
        assert_eq!(r.cpu.sr(EXCVADDR), Some(addr));
        assert_eq!(r.cpu.pc(), USER_VEC);
    }

    // A board can lift the rule.
    let r = Rig::new(Config::ESP32.with_word_only(None));
    r.normal_ps();
    r.w32(IRAM + 0x200, 0x1122_3344);
    r.cpu.set_a(3, IRAM + 0x200);
    r.program(|a| {
        a.l8ui(5, 3, 1);
        a.s8i(5, 3, 0);
    });
    r.steps(2);
    assert_eq!(r.cpu.a(5), 0x33);
    assert_eq!(r.r32(IRAM + 0x200), 0x1122_3333);
}

#[test]
fn a_held_processor_executes_nothing_and_its_count_stands_still() {
    let r = run(|a| {
        a.movi(2, 7);
        a.movi(3, 9);
    });
    r.cpu.lines().set_hold(true);
    assert_eq!(r.cpu.run_budget(1000), 1000, "the budget passes");
    assert_eq!(r.cpu.pc(), 0x4000_0400);
    assert_eq!(r.cpu.cycles(), 0);
    r.cpu.lines().set_hold(false);
    r.steps(2);
    assert_eq!((r.cpu.a(2), r.cpu.a(3)), (7, 9));
}

#[test]
fn a_reset_address_from_the_board_replaces_the_vector() {
    use crate::core::device::{Export, ExportId};
    use crate::core::sync::Ordering;

    let r = Rig::esp32();
    r.asm_at(IRAM + 0x800, |a| a.movi(2, 42));
    let Some(Export::Cell(cell)) = r.cpu.export(ExportId::RESET_ADDRESS) else {
        panic!("the core publishes its reset address");
    };
    assert_eq!(cell.load(Ordering::Relaxed), super::NO_RESET_ADDRESS);
    cell.store(u64::from(IRAM + 0x800), Ordering::Relaxed);
    r.cpu.reset(ResetKind::Cold);
    assert_eq!(r.cpu.pc(), IRAM + 0x800);
    r.steps(1);
    assert_eq!(r.cpu.a(2), 42);
    // A reset request on the pin goes there too.
    r.cpu.request_reset();
    r.steps(1);
    assert_eq!(r.cpu.pc(), IRAM + 0x803);
    assert_eq!(r.cpu.reset_address(), Some(IRAM + 0x800));
    r.cpu.set_reset_address(None);
    r.cpu.reset(ResetKind::Warm);
    assert_eq!(r.cpu.pc(), 0x4000_0400);
}

#[test]
fn a_core_asleep_in_waiti_says_how_long_it_is_parked() {
    // CCOMPARE0 (interrupt 6, level 1) 500 cycles on, enabled; WAITI 0.
    let r = run(|a| {
        a.movi(2, 500);
        a.wsr(2, CCOMPARE0);
        a.movi(2, 1 << 6);
        a.wsr(2, INTENABLE);
        a.waiti(0);
    });
    assert_eq!(r.cpu.parked(), None, "awake");
    r.steps(5);
    assert!(r.cpu.is_waiting());
    let left = r.cpu.parked().expect("parked");
    let ccount = r.cpu.sr(CCOUNT).unwrap();
    assert_eq!(left, u64::from(500 - ccount));
    // A pin that would wake it, raised, ends the park.
    r.cpu.lines().set_pin(0, true);
    assert_eq!(r.cpu.parked(), None, "an edge waits to be taken");
    let r = run(|a| a.waiti(0));
    r.steps(1);
    assert_eq!(
        r.cpu.parked(),
        Some(u64::MAX),
        "nothing of its own wakes it"
    );
    r.cpu.lines().set_hold(true);
    assert_eq!(r.cpu.parked(), Some(u64::MAX));
}
