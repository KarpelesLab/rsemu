use super::*;
use alloc::vec;

/// The encodings, against what an assembler produces for the same
/// mnemonics. Transcribed from *Intel SDM* volume 2's tables, and worth
/// having as bytes: an off-by-one in a REX bit is a wrong *register*, which
/// a functional test finds only if that register happens to be live.
#[test]
fn the_encodings_are_the_manuals() {
    let mut a = Asm::new();
    a.mov_rr(Reg::Rax, Reg::Rcx);
    assert_eq!(a.code(), &[0x48, 0x89, 0xc8]);

    let mut a = Asm::new();
    a.mov_rr(Reg::R12, Reg::R13);
    assert_eq!(a.code(), &[0x4d, 0x89, 0xec]);

    let mut a = Asm::new();
    a.mov_ri(Reg::Rdx, 0x1122_3344_5566_7788);
    assert_eq!(
        a.code(),
        &[0x48, 0xba, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11]
    );

    // `[r12 + disp32]` is the case that needs a SIB byte.
    let mut a = Asm::new();
    a.mov_rm(Reg::Rax, Reg::R12, 0x18);
    assert_eq!(a.code(), &[0x49, 0x8b, 0x84, 0x24, 0x18, 0x00, 0x00, 0x00]);

    let mut a = Asm::new();
    a.alu_rr(Alu::Add, Reg::Rax, Reg::Rcx);
    assert_eq!(a.code(), &[0x48, 0x01, 0xc8]);
    let mut a = Asm::new();
    a.alu_rr(Alu::Cmp, Reg::Rsi, Reg::Rdi);
    assert_eq!(a.code(), &[0x48, 0x39, 0xfe]);

    let mut a = Asm::new();
    a.shift_ri(Shift::Sar, Reg::Rax, 63);
    assert_eq!(a.code(), &[0x48, 0xc1, 0xf8, 0x3f]);

    let mut a = Asm::new();
    a.imul_rr(Reg::Rax, Reg::Rcx);
    assert_eq!(a.code(), &[0x48, 0x0f, 0xaf, 0xc1]);

    let mut a = Asm::new();
    a.bswap64(Reg::Rax);
    assert_eq!(a.code(), &[0x48, 0x0f, 0xc8]);

    // `mfence`, from the manual's own page: three bytes, no REX, no
    // operand. `0f ae f8` would be `sfence` and `0f ae e8` `lfence`, and
    // neither orders a store against a later load — which is the whole
    // reason a guest barrier reaches this instruction.
    let mut a = Asm::new();
    a.mfence();
    assert_eq!(a.code(), &[0x0f, 0xae, 0xf0]);

    // The forced REX on `setcc`: `sil`, not `dh`.
    let mut a = Asm::new();
    a.setcc(Cc::E, Reg::Rsi);
    assert_eq!(a.code(), &[0x40, 0x0f, 0x94, 0xc6, 0x48, 0x0f, 0xb6, 0xf6]);

    // The four widths of a truncating store, into `[rdx]`.
    let mut a = Asm::new();
    a.store_trunc(Reg::Rdx, 0, Reg::Rax, 1);
    assert_eq!(a.code(), &[0x40, 0x88, 0x82, 0x00, 0x00, 0x00, 0x00]);
    let mut a = Asm::new();
    a.store_trunc(Reg::Rdx, 0, Reg::Rax, 2);
    assert_eq!(a.code(), &[0x66, 0x89, 0x82, 0x00, 0x00, 0x00, 0x00]);
    let mut a = Asm::new();
    a.store_trunc(Reg::Rdx, 0, Reg::Rax, 4);
    assert_eq!(a.code(), &[0x89, 0x82, 0x00, 0x00, 0x00, 0x00]);
    let mut a = Asm::new();
    a.store_trunc(Reg::Rdx, 0, Reg::Rax, 8);
    assert_eq!(a.code(), &[0x48, 0x89, 0x82, 0x00, 0x00, 0x00, 0x00]);

    // And the forced REX on the byte form, for the same reason `setcc` has
    // one: without it, source register 6 is `dh` rather than `sil`, so
    // `mov [rdx], sil` would write the wrong half of the wrong register.
    // The lowering happens to use `rax` today, which is why this is
    // asserted on the encoding rather than left to a functional test.
    let mut a = Asm::new();
    a.store_trunc(Reg::Rdx, 0, Reg::Rsi, 1);
    assert_eq!(a.code(), &[0x40, 0x88, 0xb2, 0x00, 0x00, 0x00, 0x00]);

    let mut a = Asm::new();
    a.call_m(Reg::R14, 0x10);
    assert_eq!(a.code(), &[0x41, 0xff, 0x96, 0x10, 0x00, 0x00, 0x00]);

    // `mov esi, 7` — no REX, and the zero extension is the encoding's.
    let mut a = Asm::new();
    a.mov_ri32(Reg::Rsi, 7);
    assert_eq!(a.code(), &[0xbe, 0x07, 0x00, 0x00, 0x00]);
    let mut a = Asm::new();
    a.mov_ri32(Reg::R9, 0x1234);
    assert_eq!(a.code(), &[0x41, 0xb9, 0x34, 0x12, 0x00, 0x00]);

    // `add qword [rbx + 0x88], 1`.
    let mut a = Asm::new();
    a.alu_mi(Alu::Add, Reg::Rbx, 0x88, 1);
    assert_eq!(
        a.code(),
        &[
            0x48, 0x81, 0x83, 0x88, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00
        ]
    );

    let mut a = Asm::new();
    a.load_zx(Reg::Rax, Reg::Rdx, 0, 1);
    assert_eq!(a.code(), &[0x0f, 0xb6, 0x82, 0x00, 0x00, 0x00, 0x00]);

    let mut a = Asm::new();
    a.alu_rm(Alu::Cmp, Reg::Rdx, Reg::Rcx, 0);
    assert_eq!(a.code(), &[0x48, 0x3b, 0x91, 0x00, 0x00, 0x00, 0x00]);
}

#[test]
fn a_forward_jump_is_patched_to_where_it_lands() {
    let mut a = Asm::new();
    let f = a.jcc(Cc::E);
    a.ret();
    a.bind(f);
    a.ret();
    // `0f 84 rel32` then `c3`, so the displacement is one.
    assert_eq!(a.code(), &[0x0f, 0x84, 0x01, 0x00, 0x00, 0x00, 0xc3, 0xc3]);
}

#[test]
fn a_backward_jump_is_a_negative_displacement() {
    let mut a = Asm::new();
    let target = a.here();
    a.ret();
    let f = a.jmp();
    a.bind_to(f, target);
    assert_eq!(a.code(), vec![0xc3, 0xe9, 0xfa, 0xff, 0xff, 0xff]);
}
