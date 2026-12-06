use super::*;
use alloc::format;
use alloc::string::String;

fn text(bytes: &[u8]) -> String {
    format!("{}", disassemble(0x0200, bytes))
}

#[test]
fn operands_print_in_assembler_order() {
    assert_eq!(text(&[0x00]), "NOP");
    assert_eq!(text(&[0xe4, 0x12]), "MOV A,$12");
    assert_eq!(text(&[0xf4, 0x12]), "MOV A,$12+X");
    assert_eq!(text(&[0xe5, 0x34, 0x12]), "MOV A,!$1234");
    assert_eq!(text(&[0xd5, 0x34, 0x12]), "MOV !$1234+X,A");
    assert_eq!(text(&[0xe7, 0x12]), "MOV A,[$12+X]");
    assert_eq!(text(&[0xbf]), "MOV A,(X)+");
    assert_eq!(text(&[0xfa, 0x11, 0x22]), "MOV $22,$11");
    assert_eq!(text(&[0x89, 0x11, 0x22]), "ADC $22,$11");
    assert_eq!(text(&[0x8f, 0xaa, 0xf4]), "MOV $f4,#$aa");
    assert_eq!(text(&[0x99]), "ADC (X),(Y)");
    assert_eq!(text(&[0xba, 0xf4]), "MOVW YA,$f4");
    assert_eq!(text(&[0xda, 0x00]), "MOVW $00,YA");
    assert_eq!(text(&[0x9e]), "DIV YA,X");
}

#[test]
fn bits_and_branches() {
    assert_eq!(text(&[0xe2, 0x10]), "SET1 $10.7");
    assert_eq!(text(&[0x13, 0x10, 0x00]), "BBC $10.0,$0203");
    assert_eq!(text(&[0x2e, 0xf4, 0xfd]), "CBNE $f4,$0200");
    assert_eq!(text(&[0xfe, 0xfe]), "DBNZ Y,$0200");
    assert_eq!(text(&[0xd0, 0xfc]), "BNE $01fe");
    assert_eq!(text(&[0x2a, 0x34, 0xb2]), "OR1 C,/$1234.5");
    assert_eq!(text(&[0xca, 0x34, 0x12]), "MOV1 $1234.0,C");
    assert_eq!(text(&[0x1f, 0x00, 0x00]), "JMP [!$0000+X]");
    assert_eq!(text(&[0xc1]), "TCALL 12");
    assert_eq!(text(&[0x4f, 0x80]), "PCALL $80");
}

#[test]
fn every_encoding_formats_and_the_dump_has_256_lines() {
    for op in 0..=255u8 {
        let _ = text(&[op, 0x34, 0x12]);
    }
    assert_eq!(describe_isa().lines().count(), 256);
}

#[test]
fn a_truncated_stream_is_flagged() {
    assert!(disassemble(0, &[0xe5, 0x00]).truncated);
    assert!(disassemble(0, &[]).truncated);
}
