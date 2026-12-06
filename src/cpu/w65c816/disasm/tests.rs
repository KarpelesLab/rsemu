use super::*;
use alloc::format;
use alloc::string::ToString;

fn one(bytes: &[u8], w: Widths) -> alloc::string::String {
    disassemble(0x12_8000, bytes, w).to_string()
}

#[test]
fn every_mode_prints_in_wdc_syntax() {
    let e = Widths::EMULATION;
    assert_eq!(one(&[0xea], e), "NOP");
    assert_eq!(one(&[0x0a], e), "ASL A");
    assert_eq!(one(&[0xc2, 0x30], e), "REP #$30");
    assert_eq!(one(&[0xad, 0x34, 0x12], e), "LDA $1234");
    assert_eq!(one(&[0xbf, 0x56, 0x34, 0x12], e), "LDA $123456,X");
    assert_eq!(one(&[0xdc, 0x34, 0x12], e), "JML [$1234]");
    assert_eq!(one(&[0xfc, 0x34, 0x12], e), "JSR ($1234,X)");
    assert_eq!(one(&[0xb7, 0x12], e), "LDA [$12],Y");
    assert_eq!(one(&[0xb3, 0x05], e), "LDA ($05,S),Y");
    assert_eq!(one(&[0x54, 0x7e, 0x7f], e), "MVN $7f,$7e");
    // A branch prints its target, which stays in the program bank.
    assert_eq!(one(&[0x80, 0xfe], e), "BRA $128000");
    assert_eq!(one(&[0x82, 0x00, 0x80], e), "BRL $120003");
}

#[test]
fn a_run_follows_rep_and_sep() {
    // REP #$30; LDA #$1234; LDX #$5678; SEP #$20; LDA #$9a
    let code = [
        0xc2, 0x30, 0xa9, 0x34, 0x12, 0xa2, 0x78, 0x56, 0xe2, 0x20, 0xa9, 0x9a,
    ];
    let listing = disassemble_run(0x00_8000, 5, Widths::from_p(0x30, false), |a| {
        code.get((a - 0x8000) as usize).copied()
    });
    let text: alloc::vec::Vec<_> = listing.iter().map(|d| format!("{d}")).collect();
    assert_eq!(
        text,
        [
            "REP #$30",
            "LDA #$1234",
            "LDX #$5678",
            "SEP #$20",
            "LDA #$9a"
        ]
    );
    assert!(listing.iter().all(|d| !d.truncated));
}

#[test]
fn rep_cannot_widen_anything_in_emulation_mode() {
    let d = disassemble(0, &[0xc2, 0x30], Widths::EMULATION);
    assert_eq!(Widths::EMULATION.after(&d), Widths::EMULATION);
}

#[test]
fn a_short_buffer_is_reported_not_a_panic() {
    let d = disassemble(0, &[0xaf, 0x00], Widths::EMULATION);
    assert!(d.truncated);
    assert_eq!(d.len, 4);
}
