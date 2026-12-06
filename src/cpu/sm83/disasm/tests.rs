use super::*;
use alloc::format;
use alloc::vec::Vec;

fn text(bytes: &[u8]) -> alloc::string::String {
    format!("{}", disassemble(0x0100, bytes))
}

#[test]
fn the_loads_read_the_way_an_assembler_writes_them() {
    assert_eq!(text(&[0x00]), "NOP");
    assert_eq!(text(&[0x41]), "LD B,C");
    assert_eq!(text(&[0x46]), "LD B,(HL)");
    assert_eq!(text(&[0x70]), "LD (HL),B");
    assert_eq!(text(&[0x36, 0x42]), "LD (HL),$42");
    assert_eq!(text(&[0x01, 0x34, 0x12]), "LD BC,$1234");
    assert_eq!(text(&[0x2a]), "LD A,(HL+)");
    assert_eq!(text(&[0x32]), "LD (HL-),A");
    assert_eq!(text(&[0x08, 0x00, 0xc0]), "LD ($c000),SP");
    assert_eq!(text(&[0xea, 0x00, 0xc0]), "LD ($c000),A");
}

#[test]
fn the_ff00_page_gets_its_own_mnemonic() {
    assert_eq!(text(&[0xe0, 0x40]), "LDH ($ff40),A");
    assert_eq!(text(&[0xf0, 0x44]), "LDH A,($ff44)");
    assert_eq!(text(&[0xe2]), "LDH (C),A");
    assert_eq!(text(&[0xf2]), "LDH A,(C)");
}

#[test]
fn the_accumulator_is_implicit_exactly_where_convention_says() {
    assert_eq!(text(&[0x80]), "ADD A,B");
    assert_eq!(text(&[0x88]), "ADC A,B");
    assert_eq!(text(&[0x98]), "SBC A,B");
    assert_eq!(text(&[0x90]), "SUB B");
    assert_eq!(text(&[0xa0]), "AND B");
    assert_eq!(text(&[0xb0]), "OR B");
    assert_eq!(text(&[0xa8]), "XOR B");
    assert_eq!(text(&[0xb8]), "CP B");
    assert_eq!(text(&[0xfe, 0x90]), "CP $90");
}

#[test]
fn a_relative_branch_prints_its_target() {
    // $fe is -2, so this is the classic self-loop.
    assert_eq!(text(&[0x18, 0xfe]), "JR $0100");
    assert_eq!(text(&[0x20, 0x05]), "JR NZ,$0107");
    assert_eq!(
        disassemble(0x0100, &[0x18, 0x05]).branch_target(),
        Some(0x0107)
    );
}

#[test]
fn the_stack_pointer_forms_show_their_sign() {
    assert_eq!(text(&[0xf8, 0x05]), "LD HL,SP+$05");
    assert_eq!(text(&[0xf8, 0xfb]), "LD HL,SP-$05");
    assert_eq!(text(&[0xe8, 0xfb]), "ADD SP,$fb");
}

#[test]
fn the_cb_page_decodes_through_the_prefix() {
    assert_eq!(text(&[0xcb, 0x00]), "RLC B");
    assert_eq!(text(&[0xcb, 0x36]), "SWAP (HL)");
    assert_eq!(text(&[0xcb, 0x7e]), "BIT 7,(HL)");
    assert_eq!(text(&[0xcb, 0x87]), "RES 0,A");
    assert_eq!(text(&[0xcb, 0xff]), "SET 7,A");
    assert_eq!(disassemble(0x0100, &[0xcb, 0x7e]).len, 2);
    assert_eq!(
        disassemble(0x0100, &[0xcb, 0x7e]).prefixed_opcode,
        Some(0x7e)
    );
}

#[test]
fn control_flow_reads_correctly() {
    assert_eq!(text(&[0xc3, 0x50, 0x01]), "JP $0150");
    assert_eq!(text(&[0xca, 0x50, 0x01]), "JP Z,$0150");
    assert_eq!(text(&[0xe9]), "JP HL");
    assert_eq!(text(&[0xcd, 0x50, 0x01]), "CALL $0150");
    assert_eq!(text(&[0xc9]), "RET");
    assert_eq!(text(&[0xd8]), "RET C");
    assert_eq!(text(&[0xd9]), "RETI");
    assert_eq!(text(&[0xff]), "RST $38");
    assert_eq!(text(&[0xc5]), "PUSH BC");
    assert_eq!(text(&[0xf1]), "POP AF");
}

#[test]
fn the_eleven_holes_say_what_they_are() {
    for opcode in [
        0xd3u8, 0xdb, 0xdd, 0xe3, 0xe4, 0xeb, 0xec, 0xed, 0xf4, 0xfc, 0xfd,
    ] {
        let d = disassemble(0x0100, &[opcode]);
        assert!(d.is_unimplemented(), "{opcode:#04x}");
        assert_eq!(format!("{d}"), "LOCK");
    }
}

#[test]
fn a_truncated_stream_is_flagged_rather_than_fatal() {
    let d = disassemble(0x0100, &[0x01]);
    assert!(d.truncated);
    assert_eq!(d.len, 3);
    let d = disassemble(0x0100, &[0xcb]);
    assert!(d.truncated);
    let d = disassemble(0x0100, &[]);
    assert!(d.truncated);
}

#[test]
fn a_run_walks_the_right_number_of_bytes() {
    let code = [0x21u8, 0x34, 0x12, 0xcb, 0x7e, 0x00];
    let out = disassemble_run(0, 3, |a| code.get(a as usize).copied());
    let text: Vec<alloc::string::String> = out.iter().map(|d| format!("{d}")).collect();
    assert_eq!(text, ["LD HL,$1234", "BIT 7,(HL)", "NOP"]);
    assert_eq!(out[1].pc, 3);
    assert_eq!(out[2].pc, 5);
}

#[test]
fn every_encoding_formats_without_panicking() {
    // Total by construction, but the formatter has a lot of arms and a
    // missing one would be a panic in a monitor rather than a compile error.
    for opcode in 0..=255u8 {
        let _ = text(&[opcode, 0x34, 0x12]);
        let _ = text(&[0xcb, opcode]);
    }
}

#[test]
fn the_isa_dump_covers_both_pages() {
    let dump = describe_isa();
    assert_eq!(dump.lines().count(), 512);
    assert!(dump.contains("cb7e BIT 7,(HL)"), "{dump}");
}
