use super::*;

/// `pin_xip_ram` in the boot ROM: op 7 at `0x03ffc007 + 8k`, k from
/// 2047 down to 0, which pins every line at `0x13ffc000`.
fn pin_xip_ram(cache: &mut Cache) {
    for k in (0..LINES as u64).rev() {
        cache.maintain(0x03ff_c000 + 8 * k + OP_PIN);
    }
}

#[test]
fn the_boot_roms_pin_makes_the_last_sixteen_kilobytes_ram() {
    let mut cache = Cache::new();
    pin_xip_ram(&mut cache);
    assert_eq!(cache.pinned, LINES);
    for addr in [0x03ff_c000u64, 0x03ff_dff8, 0x03ff_e000, 0x03ff_fff8] {
        let line = cache.pinned_line(addr, Ways::Both).expect("pinned");
        cache.write_line(line, addr + 3, &[0xa5]);
        let mut byte = [0];
        cache.read_line(line, addr + 3, &mut byte);
        assert_eq!(byte[0], 0xa5);
    }
    // Every line is distinct.
    let mut seen: Vec<usize> = (0..LINES as u64)
        .map(|k| cache.pinned_line(0x03ff_c000 + 8 * k, Ways::Both).unwrap())
        .collect();
    seen.sort_unstable();
    seen.dedup();
    assert_eq!(seen.len(), LINES);
    assert_eq!(cache.pinned_panes(), 0, "all of it above the chip selects");
    // A full cache pinned: every other access is demoted.
    assert_eq!(cache.access(0x100, Ways::Both, false), Outcome::Demoted);
    // flash_flush_cache: op 0 over the same addresses unpins all.
    for k in 0..LINES as u64 {
        cache.maintain(0x03ff_c000 + 8 * k);
    }
    assert!(!cache.any_pinned());
    assert_eq!(cache.pinned_line(0x03ff_c000, Ways::Both), None);
}

#[test]
fn a_second_access_to_a_line_hits_until_it_is_invalidated() {
    let mut cache = Cache::new();
    assert_eq!(cache.access(0x1234, Ways::Both, false), Outcome::Allocated);
    assert_eq!(cache.access(0x1230, Ways::Both, false), Outcome::Hit(None));
    assert_eq!(
        cache.access(0x1238, Ways::Both, false),
        Outcome::Allocated,
        "the next line"
    );
    cache.maintain(0x1230 + OP_INVALIDATE_ADDRESS);
    assert_eq!(cache.access(0x1234, Ways::Both, false), Outcome::Allocated);
    // Three addresses in one set: two ways, so one of the first two
    // has gone.
    let set_stride = (SETS as u64) * LINE;
    let a = 0x40;
    for k in 0..3 {
        cache.access(a + k * set_stride, Ways::Both, false);
    }
    let hits = (0..3)
        .filter(|k| cache.lookup(a + k * set_stride, Ways::Both).is_some())
        .count();
    assert_eq!(hits, 2);
}

#[test]
fn split_ways_keeps_secure_and_non_secure_apart() {
    let mut cache = Cache::new();
    assert_eq!(
        cache.access(0x800, Ways::Only(0), false),
        Outcome::Allocated
    );
    assert_eq!(
        cache.access(0x800, Ways::Only(1), false),
        Outcome::Allocated
    );
    assert_eq!(
        cache.access(0x800, Ways::Only(0), false),
        Outcome::Hit(None)
    );
}

#[test]
fn pinning_one_way_halves_the_cache_and_pinning_twice_overwrites() {
    let mut cache = Cache::new();
    // Way 1, set 5, at two addresses equal modulo the cache size.
    let at = |base: u64| base | 1 << 13 | 5 << 3 | OP_PIN;
    cache.maintain(at(0x0200_0000));
    assert_eq!(cache.pinned_panes(), 0);
    cache.maintain(at(0x0040_0000));
    assert_eq!(cache.pinned_panes(), 0b10, "over the flash's second pane");
    assert!(cache.pinned_line(0x0040_2028, Ways::Both).is_some());
    cache.maintain(at(0x0200_0000));
    assert_eq!(cache.pinned_panes(), 0);
    assert!(cache.pinned_line(0x0200_2028, Ways::Both).is_some());
    cache.maintain(at(0x0300_0000));
    assert_eq!(cache.pinned, 1, "the second pin overwrote the first");
    assert!(cache.pinned_line(0x0200_2028, Ways::Both).is_none());
    assert!(cache.pinned_line(0x0300_2028, Ways::Both).is_some());
    // Clean leaves a pinned line pinned; invalidate releases it.
    cache.maintain(0x0300_2028 + OP_CLEAN_ADDRESS);
    assert!(cache.any_pinned());
    cache.maintain(0x0300_2028 + OP_INVALIDATE_ADDRESS);
    assert!(!cache.any_pinned());
}
