use super::*;

/// Assemble one instruction and hand back the bytes it produced.
fn one(f: impl FnOnce(&mut Asm)) -> Vec<u8> {
    let mut a = Asm::new(64, 0x00);
    f(&mut a);
    let n = a.here() as usize;
    a.finish()[..n].to_vec()
}

#[test]
fn the_encodings_match_the_opcode_map() {
    // Spot checks against SDM Vol. 2 Appendix A, chosen because each is a
    // different shape: short form, ModR/M with a register, ModR/M with an
    // absolute address, a group opcode with a /digit, and a prefix.
    assert_eq!(one(|a| a.movi(AX, 0x1234)), [0xb8, 0x34, 0x12]);
    assert_eq!(one(|a| a.movi8(AH, 0x0e)), [0xb4, 0x0e]);
    assert_eq!(one(|a| a.mov(BX, AX)), [0x8b, 0xd8]);
    // 89 /r with mod=00 r/m=110, which SDM Table 2-1 reads as a bare disp16
    // rather than as [BP].
    assert_eq!(
        one(|a| a.movto(Mem::abs(0x0410), AX)),
        [0x89, 0x06, 0x10, 0x04]
    );
    assert_eq!(one(|a| a.alui(Alu::CMP, AX, 3)), [0x81, 0xf8, 0x03, 0x00]);
    assert_eq!(one(|a| a.int(0x13)), [0xcd, 0x13]);
    assert_eq!(
        one(|a| a.jmpf(0xf000, 0xe05b)),
        [0xea, 0x5b, 0xe0, 0x00, 0xf0]
    );
    assert_eq!(
        one(|a| a.movi32(CX, 20)),
        [0x66, 0xb9, 0x14, 0x00, 0x00, 0x00]
    );
    // The three system instructions. `MOV r32, CR0` takes no `66` prefix:
    // its operand is 32 bits in every code size, so emitting one would be
    // a different instruction rather than a longer encoding of this one.
    assert_eq!(
        one(|a| a.lgdt(Mem::abs(0x0078))),
        [0x0f, 0x01, 0x16, 0x78, 0x00]
    );
    assert_eq!(one(|a| a.read_cr0(AX)), [0x0f, 0x20, 0xc0]);
    assert_eq!(one(|a| a.write_cr0(AX)), [0x0f, 0x22, 0xc0]);
    // The 32-bit port pair, which is the same opcode as the 16-bit one
    // under the operand-size prefix rather than an opcode of its own.
    assert_eq!(one(|a| a.in_ax_dx()), [0xed]);
    assert_eq!(one(|a| a.in_eax_dx()), [0x66, 0xed]);
    assert_eq!(one(|a| a.out_dx_ax()), [0xef]);
    assert_eq!(one(|a| a.out_dx_eax()), [0x66, 0xef]);
}

#[test]
fn a_memory_operand_picks_the_narrowest_displacement() {
    // SDM Table 2-1: mod=00 has no displacement, except that r/m=110 means
    // a bare disp16 — so [BP] has to be encoded as [BP+0].
    assert_eq!(one(|a| a.mov(AX, Mem::bx(0))), [0x8b, 0x07]);
    assert_eq!(one(|a| a.mov(AX, Mem::bx(4))), [0x8b, 0x47, 0x04]);
    assert_eq!(one(|a| a.mov(AX, Mem::bx(0x200))), [0x8b, 0x87, 0x00, 0x02]);
    assert_eq!(one(|a| a.mov(AX, Mem::bp(0))), [0x8b, 0x46, 0x00]);
    assert_eq!(
        one(|a| a.mov(AX, Mem::abs(0x413))),
        [0x8b, 0x06, 0x13, 0x04]
    );
    // A segment override is a prefix, so it lands before the opcode.
    assert_eq!(one(|a| a.mov(AX, Mem::bx(0).seg(ES))), [0x26, 0x8b, 0x07]);
}

#[test]
fn a_backward_branch_and_a_forward_one_both_resolve() {
    let mut a = Asm::new(64, 0x90);
    let top = a.here_label();
    let out = a.label();
    a.jcc(Cc::E, out); // 4 bytes at 0
    a.jmp(top); // 3 bytes at 4
    a.bind(out); // offset 7
    a.hlt();
    let bytes = a.finish();
    assert_eq!(
        &bytes[..8],
        &[0x0f, 0x84, 0x03, 0x00, 0xe9, 0xf9, 0xff, 0xf4]
    );
}

#[test]
#[should_panic(expected = "referenced but never bound")]
fn an_unbound_label_is_a_build_failure_rather_than_a_broken_rom() {
    let mut a = Asm::new(64, 0);
    let l = a.label();
    a.jmp(l);
    let _ = a.finish();
}
