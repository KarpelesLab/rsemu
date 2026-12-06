use super::*;
use alloc::string::ToString;

#[test]
fn the_table_is_in_address_order_with_no_repeats() {
    let mut last: Option<u16> = None;
    for reg in declared() {
        assert_eq!(reg.offset & 1, 0, "{} is at an odd offset", reg.name);
        assert!(u64::from(reg.offset) < SPAN, "{} is off the end", reg.name);
        if let Some(prev) = last {
            assert!(prev < reg.offset, "{} is out of order", reg.name);
        }
        last = Some(reg.offset);
    }
}

#[test]
fn every_row_is_reachable_through_the_index() {
    for reg in declared() {
        assert_eq!(lookup(reg.offset).expect("declared, so indexed"), reg);
    }
    assert!(lookup(0x001).is_none(), "an odd offset is not a register");
    assert!(lookup(0x200).is_none(), "past the end of the file");
    // A gap the appendix really leaves: $068-$06E sits between BLTDMOD and
    // BLTCDAT with nothing in it.
    assert!(lookup(0x068).is_none());
}

#[test]
fn the_copper_privilege_split_falls_where_the_appendix_puts_it() {
    // The `*` and `~` columns are a rule written as a table, and this is
    // the rule: nothing below $040, the blitter block only with CDANG,
    // everything from $080 up unconditionally. A row that breaks it is a
    // transcription error, which is why it is worth asserting.
    for reg in declared() {
        let free = copper_may_write(reg.access, false);
        let danger = copper_may_write(reg.access, true);
        if reg.offset < 0x040 {
            assert!(!free && !danger, "{} is below $040", reg.name);
        } else if reg.offset < 0x080 {
            assert!(!free && danger, "{} is in the blitter block", reg.name);
        } else {
            assert!(free && danger, "{} is at $080 or above", reg.name);
        }
    }
}

#[test]
fn a_register_is_readable_or_writable_but_the_two_are_separate_questions() {
    // The appendix's access column is one letter per row, so no row is
    // both — which is exactly why a decoder must ask twice rather than
    // assuming a register answers a read with what was last written to it.
    for reg in declared() {
        assert!(
            !(reg.readable() && reg.writable()),
            "{} claims to be both readable and writable",
            reg.name
        );
    }
    assert!(lookup(0x002).expect("DMACONR").readable());
    assert!(!lookup(0x002).expect("DMACONR").writable());
    assert!(lookup(0x096).expect("DMACON").writable());
    assert!(!lookup(0x096).expect("DMACON").readable());
}

#[test]
fn the_display_window_reaches_denise_as_appendix_c_prints_it() {
    // Appendix B says `A`; Appendix C, "Display Window Specification",
    // says `W A D`. See the module documentation for why C is followed.
    for offset in [0x08e, 0x090] {
        let reg = lookup(offset).expect("DIWSTRT and DIWSTOP");
        assert!(reg.chip.contains(ChipId::AGNUS), "{}", reg.name);
        assert!(reg.chip.contains(ChipId::DENISE), "{}", reg.name);
    }
    // Appendix B's own rows: the AA specification's are counted apart.
    let shared = declared()
        .iter()
        .filter(|r| r.chip.0.count_ones() > 1 && !r.access.contains(Access::AGA))
        .count();
    assert_eq!(shared, 23, "the count the ChipId documentation quotes");
    // And the one AA row two chips answer: "FMODE p 1FC W A D".
    let fmode = lookup(0x1fc).expect("FMODE");
    assert!(fmode.access.contains(Access::AGA));
    assert!(fmode.chip.contains(ChipId::AGNUS) && fmode.chip.contains(ChipId::DENISE));
}

#[test]
fn a_register_can_belong_to_more_than_one_chip() {
    let dmacon = lookup(0x096).expect("DMACON");
    assert!(dmacon.chip.contains(ChipId::AGNUS));
    assert!(dmacon.chip.contains(ChipId::DENISE));
    assert!(dmacon.chip.contains(ChipId::PAULA));
    let dmaconr = lookup(0x002).expect("DMACONR");
    assert!(dmaconr.chip.contains(ChipId::AGNUS));
    assert!(dmaconr.chip.contains(ChipId::PAULA));
    assert!(!dmaconr.chip.contains(ChipId::DENISE));
    assert!(dmaconr.chip.intersects(ChipId::PAULA));
    assert_eq!(dmacon.chip.to_string(), "Agnus+Denise+Paula");
    assert_eq!(ChipId::NONE.to_string(), "nothing");
}

#[test]
fn the_strobes_are_where_the_appendix_puts_them() {
    for offset in [0x038, 0x03a, 0x03c, 0x03e, 0x088, 0x08a] {
        let reg = lookup(offset).expect("a strobe");
        assert!(reg.strobe(), "{} is not marked a strobe", reg.name);
        assert!(!reg.readable(), "{} is a strobe, not a read", reg.name);
        assert!(reg.writable(), "{} is reached by writing it", reg.name);
    }
}

#[test]
fn the_pointer_pairs_are_adjacent_and_both_halves_are_marked() {
    for reg in declared() {
        if !reg.access.contains(Access::PAIR) {
            continue;
        }
        let other = if reg.name.ends_with('H') {
            reg.offset + 2
        } else {
            reg.offset - 2
        };
        let other = lookup(other).expect("a pointer pair has two halves");
        assert!(
            other.access.contains(Access::PAIR),
            "{} is paired with {}, which is not marked",
            reg.name,
            other.name
        );
    }
}
