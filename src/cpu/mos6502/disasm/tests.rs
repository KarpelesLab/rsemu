use super::super::isa::decode;
use super::*;
use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

/// Re-encode a disassembly line back into an opcode and operand bytes.
///
/// The point of a round-trip test is that it goes *back* through the text,
/// so this parses the syntax rather than consulting the table by opcode.
/// It returns the first encoding with that mnemonic and mode, which is the
/// canonical one an assembler would pick.
fn reassemble(text: &str) -> Option<(u8, Vec<u8>)> {
    let (mnemonic, operand) = match text.split_once(' ') {
        Some((m, o)) => (m, o.trim()),
        None => (text, ""),
    };
    let hex = |s: &str| u16::from_str_radix(s, 16).ok();
    let (mode, value): (Mode, u16) = if operand.is_empty() {
        (Mode::Implied, 0)
    } else if operand == "A" {
        (Mode::Accumulator, 0)
    } else if let Some(v) = operand.strip_prefix("#$") {
        (Mode::Immediate, hex(v)?)
    } else if let Some(v) = operand
        .strip_prefix("($")
        .and_then(|v| v.strip_suffix(",X)"))
    {
        (Mode::IndirectX, hex(v)?)
    } else if let Some(v) = operand
        .strip_prefix("($")
        .and_then(|v| v.strip_suffix("),Y"))
    {
        (Mode::IndirectY, hex(v)?)
    } else if let Some(v) = operand.strip_prefix("($").and_then(|v| v.strip_suffix(')')) {
        (Mode::Indirect, hex(v)?)
    } else if let Some(v) = operand.strip_prefix('$').and_then(|v| v.strip_suffix(",X")) {
        let m = if v.len() == 2 {
            Mode::ZeroPageX
        } else {
            Mode::AbsoluteX
        };
        (m, hex(v)?)
    } else if let Some(v) = operand.strip_prefix('$').and_then(|v| v.strip_suffix(",Y")) {
        let m = if v.len() == 2 {
            Mode::ZeroPageY
        } else {
            Mode::AbsoluteY
        };
        (m, hex(v)?)
    } else {
        let v = operand.strip_prefix('$')?;
        let m = if v.len() == 2 {
            Mode::ZeroPage
        } else {
            Mode::Absolute
        };
        (m, hex(v)?)
    };

    for opcode in 0..=255u8 {
        let insn = decode(opcode);
        // `Break` and `Relative` print in a shape the grammar above reads
        // as something else; the caller handles them.
        if insn.op.mnemonic() == mnemonic && insn.mode == mode {
            let mut bytes = Vec::new();
            match insn.bytes() {
                2 => bytes.push(value as u8),
                3 => {
                    bytes.push(value as u8);
                    bytes.push((value >> 8) as u8);
                }
                _ => {}
            }
            return Some((opcode, bytes));
        }
    }
    None
}

#[test]
fn operand_syntax_matches_the_assembler_convention() {
    let cases: &[(&[u8], &str)] = &[
        (&[0xea], "NOP"),
        (&[0x0a], "ASL A"),
        (&[0xa9, 0x42], "LDA #$42"),
        (&[0xa5, 0x42], "LDA $42"),
        (&[0xb5, 0x42], "LDA $42,X"),
        (&[0xb6, 0x42], "LDX $42,Y"),
        (&[0xad, 0x34, 0x12], "LDA $1234"),
        (&[0xbd, 0x34, 0x12], "LDA $1234,X"),
        (&[0xb9, 0x34, 0x12], "LDA $1234,Y"),
        (&[0x6c, 0x34, 0x12], "JMP ($1234)"),
        (&[0xa1, 0x42], "LDA ($42,X)"),
        (&[0xb1, 0x42], "LDA ($42),Y"),
        (&[0x00, 0x00], "BRK"),
        (&[0x03, 0x42], "SLO ($42,X)"),
        (&[0xeb, 0x42], "USBC #$42"),
    ];
    for (bytes, want) in cases {
        assert_eq!(format!("{}", disassemble(0xc000, bytes)), *want);
    }
}

#[test]
fn a_branch_prints_its_target_not_its_displacement() {
    // Forwards, backwards, and across a page boundary.
    assert_eq!(
        format!("{}", disassemble(0xc000, &[0xd0, 0x05])),
        "BNE $c007"
    );
    assert_eq!(
        format!("{}", disassemble(0xc000, &[0xd0, 0xfe])),
        "BNE $c000"
    );
    assert_eq!(
        format!("{}", disassemble(0xc0f0, &[0x10, 0x40])),
        "BPL $c132"
    );
    // And it wraps, because the guest's PC does.
    assert_eq!(
        format!("{}", disassemble(0xfffe, &[0xd0, 0x10])),
        "BNE $0010"
    );
}

#[test]
fn every_opcode_round_trips_through_its_text() {
    // Text -> (mnemonic, mode) -> opcode. Several opcodes share a
    // mnemonic and mode (there are three `NOP zpg` encodings), so the
    // check is that re-assembling lands on an encoding that decodes back
    // to the same row, not necessarily the same byte.
    for opcode in 0..=255u8 {
        let insn = decode(opcode);
        let bytes = [opcode, 0x34, 0x12];
        let d = disassemble(0xc000, &bytes[..insn.bytes() as usize]);
        let text: String = format!("{d}");
        if insn.mode == Mode::Relative || insn.mode == Mode::Break {
            // A relative operand prints as a target and a BRK signature
            // byte does not print at all; both are checked separately.
            continue;
        }
        let (back, operand) =
            reassemble(&text).unwrap_or_else(|| panic!("{opcode:02x}: cannot parse {text:?}"));
        let round = decode(back);
        assert_eq!(round.op, insn.op, "{opcode:02x} {text}");
        assert_eq!(round.mode, insn.mode, "{opcode:02x} {text}");
        assert_eq!(operand, bytes[1..insn.bytes() as usize], "{opcode:02x}");
    }
}

#[test]
fn a_short_buffer_decodes_as_truncated_rather_than_panicking() {
    let d = disassemble(0xc000, &[0xad, 0x34]);
    assert!(d.truncated);
    assert_eq!(d.len, 3);
    assert_eq!(d.word(), 0x0034);
    let empty = disassemble(0xc000, &[]);
    assert!(empty.truncated);
    assert_eq!(empty.opcode, 0x00);
}

#[test]
fn a_run_walks_instruction_by_instruction() {
    // LDA #$01 / STA $0200 / BNE back / NOP
    let program: [u8; 8] = [0xa9, 0x01, 0x8d, 0x00, 0x02, 0xd0, 0xf9, 0xea];
    let run = disassemble_run(0xc000, 4, |a| {
        program.get(a.wrapping_sub(0xc000) as usize).copied()
    });
    let text: Vec<String> = run.iter().map(|d| format!("{d}")).collect();
    assert_eq!(text, ["LDA #$01", "STA $0200", "BNE $c000", "NOP"]);
    assert_eq!(run[2].branch_target(), Some(0xc000));
    assert_eq!(run[1].static_target(), Some(0x0200));
}

#[test]
fn undocumented_encodings_are_flagged() {
    assert!(disassemble(0, &[0x03, 0]).is_undocumented());
    assert!(!disassemble(0, &[0xa9, 0]).is_undocumented());
}
