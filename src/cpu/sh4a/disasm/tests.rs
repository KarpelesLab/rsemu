use super::*;
use alloc::string::ToString;

fn d(w: u16) -> String {
    format_word(w, 0x8c00_1000, Mode::default())
}

#[test]
fn common_forms_read_as_an_assembler_writes_them() {
    assert_eq!(d(0x0009), "nop");
    assert_eq!(d(0xe1ff), "mov #-1, r1");
    assert_eq!(d(0x6123), "mov r2, r1");
    assert_eq!(d(0x2126), "mov.l r2, @-r1");
    assert_eq!(d(0x6126), "mov.l @r2+, r1");
    assert_eq!(d(0x5123), "mov.l @(12, r2), r1");
    assert_eq!(d(0x8523), "mov.w @(6, r2), r0");
    assert_eq!(d(0xc002), "mov.b r0, @(2, gbr)");
    assert_eq!(d(0x412e), "ldc r1, vbr");
    assert_eq!(d(0x0182), "stc r0_bank, r1");
    assert_eq!(d(0x41f6), "ldc.l @r1+, dbr");
    assert_eq!(d(0x4f22), "sts.l pr, @-r15");
    assert_eq!(d(0xc3ff), "trapa #0xff");
    assert_eq!(d(0x0fff), "mac.l @r15+, @r15+");
    assert_eq!(d(0xfffd), ".word 0xfffd");
}

#[test]
fn pc_relative_operands_resolve() {
    assert_eq!(d(0xaffe), "bra 0x8c001000");
    assert_eq!(d(0x8901), "bt 0x8c001006");
    assert_eq!(d(0xd001), "mov.l @(0x8c001008), r0");
    assert_eq!(d(0x9001), "mov.w @(0x8c001006), r0");
}

#[test]
fn fpu_encodings_follow_the_mode() {
    let single = Mode::default();
    let double = Mode { pr: true, sz: true };
    assert_eq!(format_word(0xf120, 0, single), "fadd fr2, fr1");
    assert_eq!(format_word(0xf020, 0, double), "fadd dr2, dr0");
    assert_eq!(format_word(0xf13c, 0, double), "fmov xd2, xd0");
    assert_eq!(format_word(0xf128, 0, single), "fmov.s @r2, fr1");
    assert_eq!(format_word(0xf128, 0, double), "fmov @r2, xd0");
    assert_eq!(format_word(0xf1fd, 0, single), "ftrv xmtrx, fv0");
    assert_eq!(format_word(0xf6ed, 0, single), "fipr fv8, fv4");
}

#[test]
fn delayed_branches_are_marked() {
    let run = disassemble_run(0, 2, Mode::default(), |a| {
        Some(if a == 0 { 0x000b } else { 0x0009 })
    });
    assert!(run[0].delay_slot);
    assert!(!run[1].delay_slot);
    assert_eq!(run[0].to_string(), "00000000: 000b  rts");
}
