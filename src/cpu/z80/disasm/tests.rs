use super::super::isa::Op;
use super::*;
use alloc::format;
use alloc::vec::Vec;

fn text(bytes: &[u8]) -> String {
    format!("{}", disassemble(0x8000, bytes))
}

#[test]
fn the_base_page_prints_assembler_syntax() {
    assert_eq!(text(&[0x00]), "NOP");
    assert_eq!(text(&[0x3e, 0x42]), "LD A,$42");
    assert_eq!(text(&[0x21, 0x34, 0x12]), "LD HL,$1234");
    assert_eq!(text(&[0x32, 0x34, 0x12]), "LD ($1234),A");
    assert_eq!(text(&[0x77]), "LD (HL),A");
    assert_eq!(text(&[0x86]), "ADD A,(HL)");
    assert_eq!(text(&[0xd6, 0x10]), "SUB $10");
    assert_eq!(text(&[0xe9]), "JP (HL)");
    assert_eq!(text(&[0xeb]), "EX DE,HL");
    assert_eq!(text(&[0x08]), "EX AF,AF'");
    assert_eq!(text(&[0xc7]), "RST $00");
    assert_eq!(text(&[0xff]), "RST $38");
    assert_eq!(text(&[0xdb, 0xfe]), "IN A,($fe)");
    assert_eq!(text(&[0xd3, 0xfe]), "OUT ($fe),A");
}

#[test]
fn conditions_print_before_the_operands() {
    assert_eq!(text(&[0xc0]), "RET NZ");
    assert_eq!(text(&[0xc2, 0x00, 0x40]), "JP NZ,$4000");
    assert_eq!(text(&[0xdc, 0x00, 0x40]), "CALL C,$4000");
}

#[test]
fn relative_branches_print_their_target() {
    // JR $+2 with e = 0 lands right after the instruction.
    assert_eq!(text(&[0x18, 0x00]), "JR $8002");
    assert_eq!(text(&[0x18, 0xfe]), "JR $8000");
    assert_eq!(text(&[0x20, 0x05]), "JR NZ,$8007");
    assert_eq!(text(&[0x10, 0xfb]), "DJNZ $7ffd");
}

#[test]
fn the_prefix_pages_print_the_registers_they_really_use() {
    assert_eq!(text(&[0xcb, 0x00]), "RLC B");
    assert_eq!(text(&[0xcb, 0x46]), "BIT 0,(HL)");
    assert_eq!(text(&[0xcb, 0x30]), "SLL B");
    assert_eq!(text(&[0xed, 0xb0]), "LDIR");
    assert_eq!(text(&[0xed, 0x40]), "IN B,(C)");
    assert_eq!(text(&[0xed, 0x71]), "OUT (C),0");
    assert_eq!(text(&[0xed, 0x5e]), "IM 2");
    assert_eq!(text(&[0xed, 0x57]), "LD A,I");
    assert_eq!(text(&[0xdd, 0x21, 0x34, 0x12]), "LD IX,$1234");
    assert_eq!(text(&[0xdd, 0x7e, 0x05]), "LD A,(IX+$05)");
    assert_eq!(text(&[0xfd, 0x7e, 0xfb]), "LD A,(IY-$05)");
    // The half registers only exist through a prefix, and only when no
    // displacement is in play.
    assert_eq!(text(&[0xdd, 0x65]), "LD IXH,IXL");
    assert_eq!(text(&[0xdd, 0x66, 0x02]), "LD H,(IX+$02)");
    assert_eq!(text(&[0xdd, 0xcb, 0x02, 0x46]), "BIT 0,(IX+$02)");
    assert_eq!(text(&[0xdd, 0xcb, 0x02, 0x06]), "RLC (IX+$02)");
    assert_eq!(text(&[0xfd, 0xcb, 0x02, 0xc1]), "SET 0,(IY+$02),C");
}

#[test]
fn lengths_match_the_encodings() {
    for (bytes, len) in [
        (&[0x00u8][..], 1u8),
        (&[0x3e, 0x42], 2),
        (&[0x21, 0x34, 0x12], 3),
        (&[0xcb, 0x00], 2),
        (&[0xed, 0xb0], 2),
        (&[0xdd, 0x7e, 0x05], 3),
        (&[0xdd, 0x36, 0x05, 0x42], 4),
        (&[0xdd, 0xcb, 0x02, 0x06], 4),
    ] {
        let d = disassemble(0x8000, bytes);
        assert_eq!(d.len, len, "{bytes:02x?}");
        assert!(!d.truncated, "{bytes:02x?}");
    }
}

#[test]
fn a_short_buffer_is_reported_rather_than_panicking() {
    let d = disassemble(0x8000, &[0x21]);
    assert!(d.truncated);
    assert_eq!(d.insn.op, Op::LD);

    let d = disassemble(0x8000, &[0xdd, 0xcb]);
    assert!(d.truncated);
}

#[test]
fn a_run_of_index_prefixes_decodes_the_way_it_executes() {
    // Sean Young, *The Undocumented Z80 Documented* v0.91 §3.7:
    //     FD DD 00 21 00 10         NOP NOP NOP LD HL,1000h
    // Each prefix that is followed by another is a unit of its own, and
    // the last one binds to the opcode after it.
    let code = [0xfdu8, 0xdd, 0xdd, 0x21, 0x00, 0x10];
    let run = disassemble_run(0x8000, 3, |addr| {
        code.get(addr.wrapping_sub(0x8000) as usize).copied()
    });
    let shape: Vec<(u16, u8, bool)> = run.iter().map(|d| (d.pc, d.len, d.truncated)).collect();
    assert_eq!(
        shape,
        [(0x8000, 1, false), (0x8001, 1, false), (0x8002, 4, false)]
    );
    assert!(run[0].insn.is_prefix() && run[1].insn.is_prefix());
    assert_eq!(format!("{}", run[2]), "LD IX,$1000");

    // Any length: this was a `PREFIX` of length six with `truncated`
    // clear, standing for a run the executor treated as one instruction.
    let long = [0xddu8; 64];
    let run = disassemble_run(0x8000, 64, |addr| {
        long.get(addr.wrapping_sub(0x8000) as usize).copied()
    });
    assert_eq!(run.len(), 64);
    assert!(run[..63].iter().all(|d| d.len == 1 && !d.truncated));
    // The last one has nothing after it, and says so.
    assert!(run[63].truncated);
}

#[test]
fn a_carried_prefix_indexes_the_first_instruction_only() {
    // The core stopped with `DD` fetched and PC at `21 34 12`.
    let d = disassemble_from(0x8000, &[0x21, 0x34, 0x12], Some(Index::Ix));
    assert_eq!(format!("{d}"), "LD IX,$1234");
    assert_eq!(d.len, 3, "the prefix is behind PC and not counted");
    // One more prefix replaces the carried one.
    let d = disassemble_from(0x8000, &[0xfd, 0x21, 0x34, 0x12], Some(Index::Ix));
    assert_eq!(format!("{d}"), "LD IY,$1234");
    assert_eq!(d.len, 4);
    let code = [0x21u8, 0x34, 0x12, 0x21, 0x78, 0x56];
    let run = disassemble_run_from(0x8000, Some(Index::Ix), 2, |addr| {
        code.get(addr.wrapping_sub(0x8000) as usize).copied()
    });
    assert_eq!(format!("{}", run[0]), "LD IX,$1234");
    assert_eq!(format!("{}", run[1]), "LD HL,$5678");
}

#[test]
fn a_run_walks_forward_by_each_instructions_length() {
    let code = [0x00u8, 0x3e, 0x42, 0xcb, 0x00, 0xdd, 0x36, 0x01, 0x02];
    let run = disassemble_run(0x8000, 4, |addr| {
        code.get(addr.wrapping_sub(0x8000) as usize).copied()
    });
    let text: Vec<String> = run.iter().map(|d| format!("{d}")).collect();
    assert_eq!(text, ["NOP", "LD A,$42", "RLC B", "LD (IX+$01),$02"]);
    assert_eq!(run[3].pc, 0x8005);
}

#[test]
fn every_base_encoding_disassembles_to_something_nonempty() {
    // The prefix bytes are the only rows with no instruction of their own,
    // and even those must not print an empty line.
    for opcode in 0..=255u8 {
        let d = disassemble(0x8000, &[opcode, 0, 0, 0, 0, 0]);
        assert!(!format!("{d}").is_empty(), "opcode {opcode:02x}");
    }
}

#[test]
fn the_symbolic_form_names_operand_shapes() {
    assert_eq!(mnemonic_and_operands(decode(0x3e)), "LD A,n");
    assert_eq!(mnemonic_and_operands(decode(0x21)), "LD HL,nn");
    assert_eq!(mnemonic_and_operands(decode(0x18)), "JR e");
    assert_eq!(
        mnemonic_and_operands(index_substitute(decode(0x36), Index::Ix)),
        "LD (IX+d),n"
    );
}
