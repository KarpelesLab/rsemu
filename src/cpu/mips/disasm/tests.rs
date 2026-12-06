use super::*;

#[test]
fn the_zero_word_is_a_nop() {
    assert_eq!(format_word(0, 0x1000), "nop");
}

#[test]
fn the_common_forms_read_the_way_an_assembler_writes_them() {
    // addu $v0, $a0, $a1
    assert_eq!(
        format_word(0x0085_1021, 0),
        "addu v0, a0, a1",
        "{:08x}",
        0x0085_1021u32
    );
    // addiu $sp, $sp, -32
    assert_eq!(format_word(0x27bd_ffe0, 0), "addiu sp, sp, -0x20");
    // lw $ra, 28($sp)
    assert_eq!(format_word(0x8fbf_001c, 0), "lw ra, 0x1c(sp)");
    // sw $s0, 16($sp)
    assert_eq!(format_word(0xafb0_0010, 0), "sw s0, 0x10(sp)");
    // lui $at, 0x8000
    assert_eq!(format_word(0x3c01_8000, 0), "lui at, 0x8000");
    // ori $a0, $zero, 0x1234
    assert_eq!(format_word(0x3404_1234, 0), "ori a0, zero, 0x1234");
    // sll $t0, $t1, 3
    assert_eq!(format_word(0x0009_40c0, 0), "sll t0, t1, 3");
}

#[test]
fn a_branch_target_is_relative_to_the_delay_slot() {
    // `beq $zero, $zero, -1` at 0x1000. The displacement counts from the
    // delay slot at 0x1004, so the target is the branch itself.
    assert_eq!(
        format_word(0x1000_ffff, 0x1000),
        "beq zero, zero, 0x00001000"
    );
    // Forward by two words from 0x2000: 0x2004 + 8 = 0x200c.
    assert_eq!(
        format_word(0x1000_0002, 0x2000),
        "beq zero, zero, 0x0000200c"
    );
}

#[test]
fn a_jump_target_takes_its_high_bits_from_the_delay_slot() {
    // `j 0x0400` from 0x0fff_fffc: the delay slot is in the next 256 MB
    // region, so the target is 0x1000_0400 rather than 0x0000_0400.
    assert_eq!(
        format_word(0x0800_0100, 0x0fff_fffc),
        "j 0x10000400",
        "the region comes from the delay slot"
    );
}

#[test]
fn a_branch_marks_the_line_after_it_as_a_delay_slot() {
    let program = [0x1000_ffffu32, 0x0000_0000, 0x2402_0001];
    let out = disassemble_run(0x1000, 3, |addr| {
        let i = ((addr - 0x1000) / 4) as usize;
        program.get(i).copied()
    });
    assert_eq!(out.len(), 3);
    assert!(out[0].delay_slot, "beq has a delay slot");
    assert!(!out[1].delay_slot, "nop does not");
    assert!(!out[2].delay_slot);
    assert_eq!(out[1].addr, 0x1004);
}

#[test]
fn cop0_registers_print_by_name() {
    // mfc0 $k0, $sr  — 0x4000_0000 | (26 << 16) | (12 << 11)
    let word = 0x4000_0000 | (26 << 16) | (12 << 11);
    assert_eq!(format_word(word, 0), "mfc0 k0, $sr");
    // mtc0 $k0, $c0_20 — a register an R3000 does not have.
    let word = 0x4080_0000 | (26 << 16) | (20 << 11);
    assert_eq!(format_word(word, 0), "mtc0 k0, $c0_20");
}

#[test]
fn the_processor_control_instructions_print_bare() {
    assert_eq!(format_word(0x4200_0010, 0), "rfe");
    assert_eq!(format_word(0x4200_0002, 0), "tlbwi");
    assert_eq!(format_word(0x0000_000c, 0), "syscall");
    assert_eq!(format_word(0x0004_100d, 0), "break 0x1040");
}

#[test]
fn an_unknown_encoding_prints_as_a_word_rather_than_a_guess() {
    // Primary opcode 0x1f is not assigned on MIPS I.
    assert_eq!(format_word(0x7c00_0000, 0), ".word 0x7c000000");
}

#[test]
fn every_table_entry_disassembles_to_something_starting_with_its_mnemonic() {
    // The strongest thing the generated disassembler can assert about
    // itself: no row prints as `.word`, and none prints another row's
    // name.
    for insn in isa::TABLE {
        let text = format_word(insn.bits, 0x1000);
        if insn.bits == 0 {
            // `sll $zero, $zero, 0` really is `nop`.
            assert_eq!(text, "nop");
            continue;
        }
        assert!(
            text.starts_with(insn.op.mnemonic()),
            "{} printed as `{text}`",
            insn.op.mnemonic()
        );
    }
}
