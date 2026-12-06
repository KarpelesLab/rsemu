use super::*;

#[test]
fn the_label_indices_match_the_program() {
    // Each label must land on the instruction the listing in the module
    // docs says it does. Checked by decoding the opcode at each, which is
    // enough to catch an off-by-one without duplicating the encoder.
    assert_eq!(PROGRAM[SEND as usize] & 0x7f, OP_LUI, "send starts with li");
    assert_eq!(
        PROGRAM[WAIT as usize] & 0x7f,
        OP_LOAD,
        "wait starts with lw"
    );
    assert_eq!(PROGRAM[MAIN as usize] & 0x7f, OP_LUI, "main starts with li");
    assert_eq!(PROGRAM[ROW as usize] & 0x7f, OP_LUI, "row starts with li");
    assert_eq!(PROGRAM[COL as usize] & 0x7f, OP_STORE, "col starts with sb");
    assert_eq!(PROGRAM[DONE as usize], jal(ZERO, 0), "done spins on itself");
    assert_eq!(PANEL_DEMO.len(), PROGRAM.len() * 4);
}

#[test]
fn li_puts_the_value_a_two_instruction_sequence_would() {
    // The correction that is off by exactly 4096 when it is wrong.
    for value in [
        0u32,
        1,
        3,
        0x7ff,
        0x800,
        0xfff,
        0x1009,
        0x0f01,
        0xf000_0000,
        0x1000_0000,
    ] {
        let hi = li_hi(A0, value) >> 12;
        let lo = (li_lo(A0, value) as i32) >> 20;
        let built = (hi << 12).wrapping_add(lo as u32);
        assert_eq!(built, value, "li a0, {value:#x}");
    }
}

/// The assembly listing in the module docs, decoded from the bytes.
///
/// rsemu's own disassembler, so the comment and the build cannot drift.
#[cfg(feature = "cpu-riscv")]
#[test]
fn the_program_disassembles_to_the_listing() {
    use crate::cpu::riscv::disasm::disassemble_one;
    use crate::cpu::riscv::isa::Xlen;

    let text = |index: usize| -> alloc::string::String {
        let addr = (index * 4) as u64;
        disassemble_one(addr, Xlen::Rv32, &mut |at: u64| {
            let word = PROGRAM.get((at / 4) as usize).copied()?;
            Some(if at.is_multiple_of(4) {
                word as u16
            } else {
                (word >> 16) as u16
            })
        })
        .expect("the program disassembles")
        .text
    };

    for (index, want) in [
        (0, "jal zero, 0x2c"),
        (SEND as usize + 2, "sw a0, 8(t0)"),
        (SEND as usize + 3, "sw a1, 0x10(t0)"),
        (WAIT as usize, "lw a0, 0xc(t0)"),
        (WAIT as usize + 1, "andi a0, a0, 1"),
        (WAIT as usize + 2, "bne a0, zero, 0x14"),
        (SEND as usize + 9, "jalr zero, 0(ra)"),
        (MAIN as usize, "lui t0, 0xfffffffff0000000"),
        (COL as usize, "sb a3, 0(a4)"),
        (COL as usize + 2, "xor a5, a3, a2"),
        (DONE as usize, "jal zero, 0x10c"),
    ] {
        assert_eq!(text(index), want, "instruction {index}");
    }
}
