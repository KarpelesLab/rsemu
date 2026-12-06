use super::*;

#[test]
fn the_lru_victim_follows_the_touches() {
    // From reset (LRUI = 0) the manual's table names entry 3; touch it and
    // the victim moves on, until every entry has been used once and the
    // first is the least recent again.
    let mut lrui = 0;
    assert_eq!(lrui_victim(lrui), 3);
    lrui = lrui_touch(lrui, 3);
    assert_eq!(lrui_victim(lrui), 2);
    lrui = lrui_touch(lrui, 2);
    assert_eq!(lrui_victim(lrui), 1);
    lrui = lrui_touch(lrui, 1);
    assert_eq!(lrui_victim(lrui), 0);
    lrui = lrui_touch(lrui, 0);
    assert_eq!(lrui_victim(lrui), 3);
}

#[test]
fn urc_wraps_at_the_boundary() {
    let mut c = Ctl {
        mmucr: (4 << mmucr::URB_SHIFT) | (3 << mmucr::URC_SHIFT),
        ..Ctl::default()
    };
    c.tick_urc();
    assert_eq!(c.urc(), 0);
    c.mmucr = 63 << mmucr::URC_SHIFT;
    c.tick_urc();
    assert_eq!(c.urc(), 0);
}

#[test]
fn a_shared_page_matches_any_asid_and_a_private_one_does_not() {
    let mut mmu = Mmu::default();
    mmu.utlb[5] = UtlbEntry {
        vpn: 0x0040_0000,
        asid: 7,
        ppn: 0x0c00_0000,
        sz: 1,
        v: true,
        ..UtlbEntry::default()
    };
    assert_eq!(mmu.search_utlb(0x0040_0123, 7, false, true), Hit::One(5));
    assert_eq!(mmu.search_utlb(0x0040_0123, 8, false, true), Hit::Miss);
    // Single virtual memory mode in privileged mode ignores the ASID.
    assert_eq!(mmu.search_utlb(0x0040_0123, 8, true, true), Hit::One(5));
    mmu.utlb[5].sh = true;
    assert_eq!(mmu.search_utlb(0x0040_0123, 8, false, false), Hit::One(5));
    mmu.utlb[9] = mmu.utlb[5];
    assert_eq!(mmu.search_utlb(0x0040_0123, 7, false, true), Hit::Multiple);
}
