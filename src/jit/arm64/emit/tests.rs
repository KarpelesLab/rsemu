use super::*;
use alloc::vec::Vec;

/// One instruction's worth of bytes, as a word.
fn one(f: impl FnOnce(&mut Asm)) -> u32 {
    let mut a = Asm::new();
    f(&mut a);
    let code = a.finish();
    assert_eq!(code.len(), 4, "one instruction is one word");
    u32::from_le_bytes([code[0], code[1], code[2], code[3]])
}

fn words(f: impl FnOnce(&mut Asm)) -> Vec<u32> {
    let mut a = Asm::new();
    f(&mut a);
    a.finish()
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_le_bytes(*c))
        .collect()
}

/// The encodings, against the words DDI 0487 C6.2 specifies for the same
/// mnemonics.
///
/// Worth having as words rather than left to a functional test for the
/// same reason the x86 backend asserts its bytes: a wrong bit in an `Rm`
/// field is a wrong *register*, which a functional test finds only if that
/// register happens to be live — and this backend's functional tests can
/// only run on an aarch64 host, so on every other host these assertions
/// are the only thing standing between a typo and a silent regression.
#[test]
fn the_encodings_are_the_manuals() {
    // `mov x0, #0` — MOVZ with every field zero.
    assert_eq!(one(|a| a.movz(Reg::X0, 0, 0)), 0xd280_0000);
    assert_eq!(one(|a| a.movk(Reg::X0, 0, 0)), 0xf280_0000);
    assert_eq!(one(|a| a.movn(Reg::X0, 0, 0)), 0x9280_0000);
    // `movz x9, #0x1234, lsl #32`.
    assert_eq!(one(|a| a.movz(Reg::X9, 0x1234, 2)), 0xd2c2_4689);

    assert_eq!(one(|a| a.add(64, Reg::X0, Reg::X0, Reg::X0)), 0x8b00_0000);
    assert_eq!(one(|a| a.sub(64, Reg::X0, Reg::X0, Reg::X0)), 0xcb00_0000);
    assert_eq!(one(|a| a.cmp(64, Reg::X0, Reg::X0)), 0xeb00_001f);
    // `add x9, x10, x11` — the register fields, which is where an
    // off-by-one is a wrong answer rather than a wrong instruction.
    assert_eq!(one(|a| a.add(64, Reg::X9, Reg::X10, Reg::X11)), 0x8b0b_0149);
    // The same at 32 bits: `sf` clear.
    assert_eq!(one(|a| a.add(32, Reg::X9, Reg::X10, Reg::X11)), 0x0b0b_0149);

    assert_eq!(
        one(|a| a.logic(64, Logic::And, Reg::X0, Reg::X0, Reg::X0)),
        0x8a00_0000
    );
    assert_eq!(
        one(|a| a.logic(64, Logic::Orr, Reg::X0, Reg::X0, Reg::X0)),
        0xaa00_0000
    );
    assert_eq!(
        one(|a| a.logic(64, Logic::Eor, Reg::X0, Reg::X0, Reg::X0)),
        0xca00_0000
    );
    // `BIC` — `N` set, which is the whole of the IR's `andc`.
    assert_eq!(
        one(|a| a.logic(64, Logic::Bic, Reg::X0, Reg::X0, Reg::X0)),
        0x8a20_0000
    );
    assert_eq!(one(|a| a.not(64, Reg::X0, Reg::X0)), 0xaa20_03e0);
    assert_eq!(one(|a| a.neg(64, Reg::X0, Reg::X0)), 0xcb00_03e0);
    assert_eq!(one(|a| a.mov(64, Reg::X9, Reg::X10)), 0xaa0a_03e9);
    // `mov w9, w10`, which is also the mask to 32 bits.
    assert_eq!(one(|a| a.mov(32, Reg::X9, Reg::X10)), 0x2a0a_03e9);

    assert_eq!(one(|a| a.mul(64, Reg::X0, Reg::X0, Reg::X0)), 0x9b00_7c00);
    // `umulh x0, x0, x0` and `smulh x0, x0, x0`: the same encoding with
    // `U` at bit 23, which is the one bit between an unsigned high half
    // and a signed one — and a wrong answer rather than a wrong
    // instruction if it is the wrong way round.
    assert_eq!(one(|a| a.umulh(Reg::X0, Reg::X0, Reg::X0)), 0x9bc0_7c00);
    assert_eq!(one(|a| a.smulh(Reg::X0, Reg::X0, Reg::X0)), 0x9b40_7c00);
    // `umulh x11, x9, x10` — the register fields, which is where this
    // backend actually uses it.
    assert_eq!(one(|a| a.umulh(Reg::X11, Reg::X9, Reg::X10)), 0x9bca_7d2b);
    // `udiv x0, x1, x2`, `sdiv x0, x1, x2` and `udiv w0, w1, w2`: `o1` at
    // bit 10 is the one bit between a signed quotient and an unsigned one.
    assert_eq!(
        one(|a| a.div(64, false, Reg::X0, Reg::X1, Reg::X2)),
        0x9ac2_0820
    );
    assert_eq!(
        one(|a| a.div(64, true, Reg::X0, Reg::X1, Reg::X2)),
        0x9ac2_0c20
    );
    assert_eq!(
        one(|a| a.div(32, false, Reg::X0, Reg::X1, Reg::X2)),
        0x1ac2_0820
    );
    // `msub x0, x1, x2, x3`: `x3 - x1 * x2`, with `Ra` in bits 10..15.
    assert_eq!(
        one(|a| a.msub(64, Reg::X0, Reg::X1, Reg::X2, Reg::X3)),
        0x9b02_8c20
    );
    assert_eq!(one(|a| a.add_imm(64, Reg::SP, Reg::SP, 0)), 0x9100_03ff);
    assert_eq!(one(|a| a.cmp_imm(64, Reg::X9, 64)), 0xf101_013f);

    assert_eq!(
        one(|a| a.shift(64, ShiftOp::Lsl, Reg::X0, Reg::X0, Reg::X0)),
        0x9ac0_2000
    );
    assert_eq!(
        one(|a| a.shift(64, ShiftOp::Lsr, Reg::X0, Reg::X0, Reg::X0)),
        0x9ac0_2400
    );
    assert_eq!(
        one(|a| a.shift(64, ShiftOp::Asr, Reg::X0, Reg::X0, Reg::X0)),
        0x9ac0_2800
    );
    assert_eq!(
        one(|a| a.shift(64, ShiftOp::Ror, Reg::X0, Reg::X0, Reg::X0)),
        0x9ac0_2c00
    );
    // `ror w0, w0, w0` — the 32-bit form, whose amount is masked to five
    // bits, which is a rotate within 32 bits.
    assert_eq!(
        one(|a| a.shift(32, ShiftOp::Ror, Reg::X0, Reg::X0, Reg::X0)),
        0x1ac0_2c00
    );

    assert_eq!(one(|a| a.clz(64, Reg::X0, Reg::X0)), 0xdac0_1000);
    assert_eq!(one(|a| a.clz(32, Reg::X0, Reg::X0)), 0x5ac0_1000);
    assert_eq!(one(|a| a.rbit(64, Reg::X0, Reg::X0)), 0xdac0_0000);
    assert_eq!(one(|a| a.rev(64, 16, Reg::X0, Reg::X0)), 0xdac0_0400);
    assert_eq!(one(|a| a.rev(64, 32, Reg::X0, Reg::X0)), 0xdac0_0800);
    assert_eq!(one(|a| a.rev(64, 64, Reg::X0, Reg::X0)), 0xdac0_0c00);
    // `rev w0, w0` is `opc = 10` with `sf` clear — the case where the
    // lane and the register are the same width at 32 bits.
    assert_eq!(one(|a| a.rev(32, 32, Reg::X0, Reg::X0)), 0x5ac0_0800);

    assert_eq!(
        one(|a| a.csel(64, Reg::X0, Reg::X0, Reg::X0, Cond::Eq)),
        0x9a80_0000
    );
    // `cset x0, eq` is `csinc x0, xzr, xzr, ne`.
    assert_eq!(one(|a| a.cset(64, Reg::X0, Cond::Eq)), 0x9a9f_17e0);

    // `ubfx x0, x0, #0, #1`, `sbfx`, and `bfxil`'s underlying `BFM`.
    assert_eq!(one(|a| a.ubfx(64, Reg::X0, Reg::X0, 0, 1)), 0xd340_0000);
    assert_eq!(one(|a| a.sbfx(64, Reg::X0, Reg::X0, 0, 1)), 0x9340_0000);
    assert_eq!(one(|a| a.ubfx(32, Reg::X0, Reg::X0, 0, 1)), 0x5300_0000);
    // `sxtw x9, w9` is `sbfx x9, x9, #0, #32`, and the manual gives
    // `SXTW` as exactly that alias.
    assert_eq!(one(|a| a.sbfx(64, Reg::X9, Reg::X9, 0, 32)), 0x9340_7d29);
    // `lsl x9, x9, #1` is `ubfm x9, x9, #63, #62`.
    assert_eq!(one(|a| a.lsl_imm(64, Reg::X9, Reg::X9, 1)), 0xd37f_f929);
    // `lsr x9, x9, #12`.
    assert_eq!(one(|a| a.lsr_imm(64, Reg::X9, Reg::X9, 12)), 0xd34c_fd29);
    // `asr x9, x9, #63`.
    assert_eq!(one(|a| a.asr_imm(64, Reg::X9, Reg::X9, 63)), 0x937f_fd29);
    // `bfi x9, x10, #8, #4`: immr = 64 - 8, imms = 3.
    assert_eq!(one(|a| a.bfi(64, Reg::X9, Reg::X10, 8, 4)), 0xb378_0d49);

    assert_eq!(one(|a| assert!(a.ldr(Reg::X0, Reg::X0, 0))), 0xf940_0000);
    assert_eq!(one(|a| assert!(a.str(Reg::X0, Reg::X0, 0))), 0xf900_0000);
    // `ldr x9, [x19, #32]` — offset 32 scales to an immediate of 4.
    assert_eq!(one(|a| assert!(a.ldr(Reg::X9, Reg::X19, 32))), 0xf940_1269);
    assert_eq!(
        one(|a| assert!(a.load_zx(Reg::X0, Reg::X0, 0, 1))),
        0x3940_0000
    );
    assert_eq!(
        one(|a| assert!(a.load_zx(Reg::X0, Reg::X0, 0, 2))),
        0x7940_0000
    );
    assert_eq!(
        one(|a| assert!(a.load_zx(Reg::X0, Reg::X0, 0, 4))),
        0xb940_0000
    );
    assert_eq!(
        one(|a| assert!(a.store_trunc(Reg::X0, Reg::X0, 0, 1))),
        0x3900_0000
    );
    assert_eq!(
        one(|a| assert!(a.store_trunc(Reg::X0, Reg::X0, 0, 2))),
        0x7900_0000
    );
    assert_eq!(
        one(|a| assert!(a.store_trunc(Reg::X0, Reg::X0, 0, 8))),
        0xf900_0000
    );

    assert_eq!(one(|a| a.stp(Reg::X0, Reg::X0, Reg::SP, 0)), 0xa900_03e0);
    assert_eq!(one(|a| a.ldp(Reg::X0, Reg::X0, Reg::SP, 0)), 0xa940_03e0);
    // `stp x19, x20, [sp, #32]` — the immediate is scaled by eight.
    assert_eq!(one(|a| a.stp(Reg::X19, Reg::X20, Reg::SP, 32)), 0xa902_53f3);

    // The `popcount` quartet, as the manual writes it: `fmov d16, x9`,
    // `cnt v16.8b, v16.8b`, `addv b16, v16.8b`, `fmov x9, d16`. The two
    // `FMOV`s differ in one bit of `opcode` (111 into the vector, 110 out
    // of it) and swapping them would move a value the wrong way, so both
    // directions are pinned.
    assert_eq!(
        one(|a| a.fmov_to_vec(VReg::V16, Reg::X9)),
        0x9e67_0130,
        "fmov d16, x9"
    );
    assert_eq!(
        one(|a| a.fmov_from_vec(Reg::X9, VReg::V16)),
        0x9e66_0209,
        "fmov x9, d16"
    );
    assert_eq!(one(|a| a.cnt_8b(VReg::V16, VReg::V16)), 0x0e20_5a10);
    assert_eq!(one(|a| a.addv_8b(VReg::V16, VReg::V16)), 0x0e31_ba10);
    // `Q` is bit 30 and it is clear in both: the 8-byte arrangement, not
    // the 16-byte one. `CNT` over `v16.16b` would count bytes the `FMOV`
    // never wrote, and `ADDV` over it would add them in.
    assert_eq!(one(|a| a.cnt_8b(VReg::V16, VReg::V16)) >> 30 & 1, 0);
    assert_eq!(one(|a| a.addv_8b(VReg::V16, VReg::V16)) >> 30 & 1, 0);

    assert_eq!(one(|a| a.blr(Reg::X16)), 0xd63f_0200);
    assert_eq!(one(Asm::ret), 0xd65f_03c0);
    assert_eq!(one(Asm::dmb_ish), 0xd503_3bbf);
    assert_eq!(one(Asm::dsb_ish), 0xd503_3b9f);
    assert_eq!(one(Asm::isb), 0xd503_3fdf);
}

/// The barrier, on its own, because it is the encoding this backend is
/// most likely to get quietly wrong.
///
/// `DMB ISH` is `CRm = 0b1011`; `DMB ISHST` is `0b1010` and `DMB ISHLD`
/// `0b1001`, and both of those are weaker in exactly the direction that
/// would let a guest barrier stop forbidding store-then-load without any
/// test noticing on a host that does not reorder. One word, asserted.
#[test]
fn the_barrier_is_the_full_inner_shareable_one() {
    let w = one(Asm::dmb_ish);
    assert_eq!(w, 0xd503_3bbf);
    // CRm sits at bits 11..8 of the word.
    assert_eq!((w >> 8) & 0xf, 0b1011, "ISH, not ISHST and not ISHLD");
}

#[test]
fn a_constant_is_built_from_as_few_halfwords_as_it_needs() {
    // One instruction for a halfword.
    assert_eq!(words(|a| a.mov_imm(Reg::X9, 0)).len(), 1);
    assert_eq!(words(|a| a.mov_imm(Reg::X9, 0xffff)).len(), 1);
    // Four for a full-width constant, and two for one with a zero
    // halfword in the middle.
    assert_eq!(
        words(|a| a.mov_imm(Reg::X9, 0x1234_5678_9abc_def0)).len(),
        4
    );
    assert_eq!(
        words(|a| a.mov_imm(Reg::X9, 0x1234_0000_0000_5678)).len(),
        2
    );
    // `MOVN` where it is shorter, which is every mask with high ones: a
    // page mask's complement, an all-ones word and a small negative are
    // one instruction each rather than four.
    assert_eq!(words(|a| a.mov_imm(Reg::X9, !0xfff)).len(), 1);
    assert_eq!(words(|a| a.mov_imm(Reg::X9, u64::MAX)).len(), 1);
    assert_eq!(words(|a| a.mov_imm(Reg::X9, u64::MAX - 3)).len(), 1);
    // `movn x9, #0xfff` is `!0xfff`, which is the one worth pinning as a
    // word: it is the constant a TLB probe would need if it masked the
    // page offset with a register instead of shifting twice.
    assert_eq!(one(|a| a.mov_imm(Reg::X9, !0xfff)), 0x9281_ffe9);
}

#[test]
fn a_forward_branch_is_patched_to_where_it_lands() {
    let mut a = Asm::new();
    let f = a.b_cond(Cond::Eq);
    a.ret();
    a.bind(f);
    a.ret();
    let code = a.finish();
    let branch = u32::from_le_bytes([code[0], code[1], code[2], code[3]]);
    // Two instructions ahead: imm19 = 2, at bit 5.
    assert_eq!(branch, 0x5400_0040);
}

#[test]
fn a_backward_branch_is_a_negative_displacement() {
    let mut a = Asm::new();
    let target = a.here();
    a.ret();
    let f = a.b();
    a.bind_to(f, target);
    let code = a.finish();
    let branch = u32::from_le_bytes([code[4], code[5], code[6], code[7]]);
    // One instruction back: imm26 = -1, so every one of the 26 bits is
    // set.
    assert_eq!(branch, 0x17ff_ffff);
}

#[test]
fn a_branch_that_does_not_reach_is_recorded_rather_than_emitted_wrong() {
    // A `TBZ` reaches ±32 KiB. Bind one past that and the assembler must
    // say so, because the alternative is a branch into the middle of
    // somebody else's block.
    let mut a = Asm::new();
    let f = a.tbz(Reg::X9, 0, true);
    assert!(!a.overflowed());
    a.bind_to(f, 1 << 20);
    assert!(
        a.overflowed(),
        "a displacement that does not fit is a refusal"
    );
}

#[test]
fn an_offset_a_scaled_immediate_cannot_reach_is_refused() {
    let mut a = Asm::new();
    // 4095 * 8 is the last representable 64-bit offset.
    assert!(a.ldr(Reg::X9, Reg::X20, 4095 * 8));
    assert!(!a.ldr(Reg::X9, Reg::X20, 4096 * 8));
    // And an unaligned one has no encoding at all.
    assert!(!a.ldr(Reg::X9, Reg::X20, 4));
}
