use super::*;

#[test]
fn the_translation_control_consistency_check_is_the_manuals() {
    // §9.7.2: "The values in the Tlx fields are added until the first
    // zero is encountered. The values in the PS and IS fields are added
    // to the sum of the Tlx fields. If the sum is not equal to 32, the
    // PMOVE instruction causes an MMU configuration exception."
    // IS=0, TIA=7, TIB=7, TIC=6, TID=0, PS=12 (4K): 12+0+7+7+6 = 32.
    assert!(Mmu::tc_is_consistent(
        tc::E | (12 << 20) | (7 << 12) | (7 << 8) | (6 << 4)
    ));
    // The canonical 4K, two-level tree: IS 0, TIA 10, TIB 10, PS 12.
    assert!(Mmu::tc_is_consistent(
        tc::E | (12 << 20) | (10 << 12) | (10 << 8)
    ));
    // One bit too many.
    assert!(!Mmu::tc_is_consistent(
        tc::E | (12 << 20) | (11 << 12) | (10 << 8)
    ));
    // A page size the manual reserves.
    assert!(!Mmu::tc_is_consistent(
        tc::E | (7 << 20) | (10 << 12) | (10 << 8)
    ));
    // Fields after the first zero take no part.
    assert!(Mmu::tc_is_consistent(
        tc::E | (13 << 20) | (10 << 12) | (9 << 8) | 0xf
    ));
}

#[test]
fn a_transparent_register_matches_the_manuals_worked_example() {
    // §9.3: "to transparently translate supervisor data read accesses of
    // addresses $00000000-$0FFFFFFF, the LOGICAL BASE ADDRESS field is
    // set to $0X, the LOGICAL ADDRESS MASK is set to $0F, the R/W bit is
    // set to 1, the RWM bit is set to 0, the FC BASE is set to $5, and
    // the FC MASK field is set to $0."
    // Base $00 in bits 31-24, mask $0f in 23-16.
    let reg = (0x0f << 16) | tt::E | tt::RW | (5 << 4);
    assert!(transparent_match(reg, 0x0000_0000, 5, false));
    assert!(transparent_match(reg, 0x0fff_ffff, 5, false));
    assert!(!transparent_match(reg, 0x1000_0000, 5, false), "outside");
    assert!(!transparent_match(reg, 0x0000_0000, 5, true), "a write");
    assert!(!transparent_match(reg, 0x0000_0000, 1, false), "user data");
    // "to transparently translate user program space ... the RWM bit of
    // the register is set to 1, the FC BASE is set to $2, and the FC MASK
    // is set to $0." The example says nothing about the address fields,
    // so an all-ones address mask covers the whole space — which is what
    // "transparently translate user program space" must mean.
    let program = tt::E | tt::RWM | (2 << 4) | (0xff << 16);
    assert!(transparent_match(program, 0xdead_beef, 2, false));
    assert!(transparent_match(program, 0xdead_beef, 2, true));
    assert!(!transparent_match(program, 0xdead_beef, 6, false));
    // A disabled register is ignored entirely.
    assert!(!transparent_match(program & !tt::E, 0, 2, false));
}

#[test]
fn a_limit_is_upper_or_lower_by_its_flag() {
    // §9.5.1.1: "When the LlU bit is set, the LIMIT field contains the
    // unsigned lower limit; the index value ... must be greater than or
    // equal to the value in the LIMIT field. When the bit is cleared, the
    // limit is an unsigned upper limit, and the index value must be less
    // than or equal to the LIMIT."
    let upper = 0x0010_0000; // L/U clear, LIMIT = $10
    assert!(!limit_violated(upper, 0x10));
    assert!(limit_violated(upper, 0x11));
    let lower = 0x8010_0000; // L/U set, LIMIT = $10
    assert!(!limit_violated(lower, 0x10));
    assert!(limit_violated(lower, 0x0f));
    // "To suppress the limit function, the LlU bit is cleared and the
    // limit field is set to ones ($7FFF ...), or the LlU bit is set and
    // the limit field is cleared ($8000 ...)."
    assert!(!limit_violated(0x7fff_0000, 0x7fff));
    assert!(!limit_violated(0x8000_0000, 0));
}

#[test]
fn the_cache_matches_on_the_bits_the_page_size_leaves() {
    let mut mmu = Mmu::RESET;
    // 4K pages: the low twelve logical bits are the offset.
    mmu.tc = tc::E | (12 << 20) | (10 << 12) | (10 << 8);
    mmu.install(Entry {
        tag: 0x1234_5000 | Entry::VALID | 5,
        data: 0x00ab_c000,
    });
    assert!(mmu.lookup(0x1234_5000, 5).is_some());
    assert!(mmu.lookup(0x1234_5fff, 5).is_some(), "same page");
    assert!(mmu.lookup(0x1234_6000, 5).is_none(), "the next page");
    assert!(mmu.lookup(0x1234_5000, 1).is_none(), "another space");
    let entry = mmu.lookup(0x1234_5abc, 5).expect("a hit");
    assert_eq!(mmu.physical(entry, 0x1234_5abc), 0x00ab_cabc);
    mmu.flush_all();
    assert!(mmu.lookup(0x1234_5000, 5).is_none());
}

#[test]
fn a_flush_selects_by_function_code_under_its_mask() {
    let mut mmu = Mmu::RESET;
    mmu.tc = tc::E | (12 << 20) | (10 << 12) | (10 << 8);
    for fc in 0..8u8 {
        mmu.install(Entry {
            tag: 0x1000_0000 | Entry::VALID | u32::from(fc),
            data: 0,
        });
    }
    // "a mask operand of 100 causes the instruction to consider only the
    // most significant bit of the FC operand. If the FC operand is 001,
    // function codes 000, 001, 010, and 011 are selected."
    mmu.flush_fc(0b001, 0b100);
    for fc in 0..4u8 {
        assert!(mmu.lookup(0x1000_0000, fc).is_none(), "fc {fc} flushed");
    }
    for fc in 4..8u8 {
        assert!(mmu.lookup(0x1000_0000, fc).is_some(), "fc {fc} kept");
    }
}
