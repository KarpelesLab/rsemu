use super::*;

#[test]
fn fmodes_four_widths_are_the_specifications_table() {
    // "by 2 bytes (as before)", "by 4 bytes" twice, "by 8 bytes".
    assert_eq!(bitplane_words(0), 1);
    assert_eq!(bitplane_words(BPL32), 2);
    assert_eq!(bitplane_words(BPAGEM), 2);
    assert_eq!(bitplane_words(BPAGEM | BPL32), 4);
    // The sprite bits are the same table two bits up, and the bitplane
    // bits do not reach it.
    assert_eq!(sprite_words(0), 1);
    assert_eq!(sprite_words(SPR32), 2);
    assert_eq!(sprite_words(SPAGEM), 2);
    assert_eq!(sprite_words(SPAGEM | SPR32), 4);
    assert_eq!(sprite_words(BPAGEM | BPL32), 1, "bitplane bits, not these");
    assert_eq!(bitplane_words(SPAGEM | SPR32), 1, "and the other way");
}

#[test]
fn bscan2_picks_the_modulus_by_the_lines_parity() {
    // DIWSTRT $2C81: V0 of $2C is 0, so even lines are primary.
    assert_eq!(scan_double_modulo(0x2c, 0x2c81), 0);
    assert_eq!(scan_double_modulo(0x2d, 0x2c81), 1);
    // A window starting on an odd line inverts it.
    assert_eq!(scan_double_modulo(0x2d, 0x2d81), 0);
    assert_eq!(scan_double_modulo(0x2c, 0x2d81), 1);
}

#[test]
fn sscan2_needs_both_the_global_bit_and_the_sprites_own() {
    assert!(!sprite_scan_doubled(0, SH10));
    assert!(!sprite_scan_doubled(SSCAN2, 0));
    assert!(sprite_scan_doubled(SSCAN2, SH10));
    // SV0 = SPRxPOS bit 8. A doubled sprite whose start is on an even line
    // fetches on even lines only.
    let pos = 0x2c00 | SH10;
    assert!(sprite_fetches_on(SSCAN2, pos, 0x2c));
    assert!(!sprite_fetches_on(SSCAN2, pos, 0x2d));
    assert!(sprite_fetches_on(SSCAN2, pos, 0x2e));
    // Without SSCAN2 the same sprite fetches every line.
    assert!(sprite_fetches_on(0, pos, 0x2d));
}

#[test]
fn a_sprite_transfer_is_left_justified_msb_first() {
    assert_eq!(sprite_bits(&[0x8001]), 0x8001_0000_0000_0000);
    assert_eq!(sprite_bits(&[0x1234, 0x5678]), 0x1234_5678_0000_0000);
    assert_eq!(
        sprite_bits(&[0x0123, 0x4567, 0x89ab, 0xcdef]),
        0x0123_4567_89ab_cdef
    );
}

#[test]
fn bpu3_is_bplcon0_bit_4_and_only_alice_has_it() {
    let aga = Revision::Aga;
    let ecs = Revision::Ecs { reach: 2 << 20 };
    for bpu in 0..=8u16 {
        let bplcon0 = (bpu & 7) << 12 | (bpu & 8) << 1;
        assert_eq!(planes(aga, bplcon0), usize::from(bpu), "BPU = {bpu}");
    }
    // Nine through fifteen have only eight planes to fetch.
    for bpu in 9..16u16 {
        let bplcon0 = (bpu & 7) << 12 | (bpu & 8) << 1;
        assert_eq!(planes(aga, bplcon0), 8, "BPU = {bpu}");
    }
    // An ECS part ignores bit 4 and stops at six.
    assert_eq!(planes(ecs, 8 << 12 | 1 << 4), 0);
    assert_eq!(planes(ecs, 7 << 12 | 1 << 4), 6);
    assert_eq!(planes(ecs, 5 << 12), 5);
}
