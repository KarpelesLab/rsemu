use super::super::csr::{Extensions, PMP_ENTRIES, num};
use super::*;
use alloc::vec;
use alloc::vec::Vec;

/// A flat physical memory for the walker to read tables out of.
struct Ram(Vec<u8>);

impl ReadPte for Ram {
    fn read_pte(&mut self, addr: u64, bytes: u32) -> Option<u64> {
        let at = addr as usize;
        let end = at + bytes as usize;
        let slice = self.0.get(at..end)?;
        let mut v = 0u64;
        for (i, b) in slice.iter().enumerate() {
            v |= u64::from(*b) << (8 * i);
        }
        Some(v)
    }
}

impl PhysMem for Ram {
    fn write_pte(&mut self, addr: u64, bytes: u32, value: u64) -> Option<()> {
        let at = addr as usize;
        for i in 0..bytes as usize {
            *self.0.get_mut(at + i)? = (value >> (8 * i)) as u8;
        }
        Some(())
    }
}

/// An Sv39 hierarchy mapping one 4 KiB page, with the root at 0x1000.
fn sv39_machine(perms: u64) -> (Csrs, Ram) {
    let mut ram = Ram(vec![0; 0x8000]);
    // Level 2 entry at 0x1000 points at 0x2000; level 1 at 0x2000 points
    // at 0x3000; level 0 at 0x3000 is the leaf for physical 0x4000.
    ram.write_pte(0x1000, 8, ((0x2000 >> 12) << 10) | pte::V)
        .unwrap();
    ram.write_pte(0x2000, 8, ((0x3000 >> 12) << 10) | pte::V)
        .unwrap();
    ram.write_pte(0x3000, 8, ((0x4000 >> 12) << 10) | pte::V | perms)
        .unwrap();
    // PMP is left unimplemented in these fixtures so a walk exercises the
    // page tables and nothing else; the PMP tests below build their own.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, 0);
    csrs.satp = (8 << 60) | (0x1000 >> 12);
    csrs.priv_mode = Priv::Supervisor;
    (csrs, ram)
}

#[test]
fn machine_mode_is_never_translated() {
    let (csrs, mut ram) = sv39_machine(pte::R | pte::W | pte::A | pte::D);
    assert_eq!(
        translate(&csrs, &mut ram, 0x1234, Access::Load, Priv::Machine),
        Ok(0x1234)
    );
}

#[test]
fn a_three_level_walk_finds_the_leaf() {
    let (csrs, mut ram) = sv39_machine(pte::R | pte::W | pte::A | pte::D);
    assert_eq!(
        translate(&csrs, &mut ram, 0x0123, Access::Load, Priv::Supervisor),
        Ok(0x4123)
    );
}

#[test]
fn permissions_are_enforced_per_access_type() {
    let (csrs, mut ram) = sv39_machine(pte::R | pte::A);
    assert!(translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor).is_ok());
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Store, Priv::Supervisor),
        Err(Fault::Page)
    );
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Fetch, Priv::Supervisor),
        Err(Fault::Page)
    );
}

#[test]
fn the_user_bit_and_sum_decide_supervisor_access() {
    let (mut csrs, mut ram) = sv39_machine(pte::R | pte::U | pte::A);
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor),
        Err(Fault::Page),
        "a supervisor needs SUM to read a user page"
    );
    csrs.mstatus |= status::SUM;
    assert!(translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor).is_ok());
    // SUM never permits execution from a user page.
    let (mut csrs, mut ram) = sv39_machine(pte::X | pte::U | pte::A);
    csrs.mstatus |= status::SUM;
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Fetch, Priv::Supervisor),
        Err(Fault::Page)
    );
    // And a user may not touch a supervisor page.
    let (csrs, mut ram) = sv39_machine(pte::R | pte::A);
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Load, Priv::User),
        Err(Fault::Page)
    );
}

#[test]
fn mxr_makes_an_execute_only_page_readable() {
    let (mut csrs, mut ram) = sv39_machine(pte::X | pte::A);
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor),
        Err(Fault::Page)
    );
    csrs.mstatus |= status::MXR;
    assert!(translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor).is_ok());
}

#[test]
fn the_accessed_and_dirty_bits_are_set_by_the_walk() {
    let (csrs, mut ram) = sv39_machine(pte::R | pte::W);
    translate(&csrs, &mut ram, 0, Access::Store, Priv::Supervisor).unwrap();
    let leaf = ram.read_pte(0x3000, 8).unwrap();
    assert_ne!(leaf & pte::A, 0);
    assert_ne!(leaf & pte::D, 0);
    // A load sets A but not D.
    let (csrs, mut ram) = sv39_machine(pte::R | pte::W);
    translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor).unwrap();
    let leaf = ram.read_pte(0x3000, 8).unwrap();
    assert_ne!(leaf & pte::A, 0);
    assert_eq!(leaf & pte::D, 0);
}

#[test]
fn a_debug_walk_sets_no_accessed_or_dirty_bit() {
    // The direct statement of the no-side-effects rule: the same tables,
    // the same leaf, and afterwards the PTE is byte-for-byte what it was.
    // `translate` on the line below would set A — that is the assertion
    // above this one — so a regression here is a debugger changing the
    // guest's page-reclaim decisions by looking at memory.
    let (csrs, mut ram) = sv39_machine(pte::R | pte::W);
    let before = ram.read_pte(0x3000, 8).unwrap();
    assert_eq!(before & (pte::A | pte::D), 0, "the fixture starts clean");
    assert_eq!(
        translate_debug(&csrs, &mut ram, 0, Priv::Supervisor),
        Ok(0x4000)
    );
    assert_eq!(
        ram.read_pte(0x3000, 8).unwrap(),
        before,
        "a debug walk wrote to the page table"
    );
}

#[test]
fn a_debug_walk_resolves_a_page_the_permissions_would_hide() {
    // A user page with `SUM` clear: a supervisor load faults, and a
    // debugger still gets to see where the page is. A debugger has no
    // privilege level of its own — it asked "where", not "may I".
    let (csrs, mut ram) = sv39_machine(pte::R | pte::W | pte::U | pte::A | pte::D);
    assert_eq!(
        translate(&csrs, &mut ram, 0x40, Access::Load, Priv::Supervisor),
        Err(Fault::Page)
    );
    assert_eq!(
        translate_debug(&csrs, &mut ram, 0x40, Priv::Supervisor),
        Ok(0x4040)
    );
}

#[test]
fn a_debug_walk_of_an_unmapped_address_still_faults() {
    // Permission-free is not fault-free: nothing is mapped in the second
    // gigabyte of the fixture, and a listing that runs into it has to be
    // told so rather than handed a plausible number.
    let (csrs, mut ram) = sv39_machine(pte::R | pte::W | pte::A | pte::D);
    assert_eq!(
        translate_debug(&csrs, &mut ram, 0x4000_0000, Priv::Supervisor),
        Err(Fault::Page)
    );
}

#[test]
fn a_non_canonical_sv39_address_faults_without_a_walk() {
    let (csrs, mut ram) = sv39_machine(pte::R | pte::A);
    assert_eq!(
        translate(
            &csrs,
            &mut ram,
            0x0000_8000_0000_0000,
            Access::Load,
            Priv::Supervisor
        ),
        Err(Fault::Page)
    );
    // The top of the address space is canonical and merely unmapped.
    assert_eq!(
        translate(&csrs, &mut ram, !0xfffu64, Access::Load, Priv::Supervisor),
        Err(Fault::Page)
    );
}

#[test]
fn a_misaligned_superpage_faults() {
    let mut ram = Ram(vec![0; 0x8000]);
    // A level-1 leaf (2 MiB superpage) whose PPN[0] is not zero.
    ram.write_pte(0x1000, 8, ((0x2000 >> 12) << 10) | pte::V)
        .unwrap();
    ram.write_pte(0x2000, 8, ((0x4001) << 10) | pte::V | pte::R | pte::A)
        .unwrap();
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, 0);
    csrs.satp = (8 << 60) | (0x1000 >> 12);
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor),
        Err(Fault::Page)
    );
}

#[test]
fn a_superpage_carries_the_low_virtual_bits_through() {
    let mut ram = Ram(vec![0; 0x8000]);
    ram.write_pte(0x1000, 8, ((0x2000 >> 12) << 10) | pte::V)
        .unwrap();
    // A 2 MiB superpage at physical 0x40_0000.
    ram.write_pte(
        0x2000,
        8,
        ((0x40_0000u64 >> 12) << 10) | pte::V | pte::R | pte::A,
    )
    .unwrap();
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, 0);
    csrs.satp = (8 << 60) | (0x1000 >> 12);
    assert_eq!(
        translate(&csrs, &mut ram, 0x1_2345, Access::Load, Priv::Supervisor),
        Ok(0x41_2345)
    );
}

#[test]
fn the_reserved_write_without_read_encoding_faults() {
    let (_, mut ram) = sv39_machine(0);
    ram.write_pte(0x3000, 8, ((0x4000 >> 12) << 10) | pte::V | pte::W)
        .unwrap();
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, 0);
    csrs.satp = (8 << 60) | (0x1000 >> 12);
    assert_eq!(
        translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor),
        Err(Fault::Page)
    );
}

#[test]
fn pmp_lets_machine_mode_through_when_nothing_is_configured() {
    let csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    assert!(pmp_allows(
        &csrs,
        0x8000_0000,
        4,
        Access::Load,
        Priv::Machine
    ));
    assert!(
        !pmp_allows(&csrs, 0x8000_0000, 4, Access::Load, Priv::Supervisor),
        "an unmatched supervisor access is refused"
    );
}

#[test]
fn a_napot_entry_covers_its_declared_range() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    // A 16-byte NAPOT region at physical 0x1000: address = 0x1000>>2 with
    // one trailing one.
    csrs.pmpaddr[0] = (0x1000 >> 2) | 1;
    csrs.pmpcfg[0] = 0b0001_1001; // A = NAPOT, R
    assert!(pmp_allows(&csrs, 0x1000, 4, Access::Load, Priv::Supervisor));
    assert!(pmp_allows(&csrs, 0x100c, 4, Access::Load, Priv::Supervisor));
    assert!(!pmp_allows(
        &csrs,
        0x1010,
        4,
        Access::Load,
        Priv::Supervisor
    ));
    assert!(!pmp_allows(
        &csrs,
        0x1000,
        4,
        Access::Store,
        Priv::Supervisor
    ));
    // An access that straddles the top edge is refused whole.
    assert!(!pmp_allows(
        &csrs,
        0x100e,
        4,
        Access::Load,
        Priv::Supervisor
    ));
}

#[test]
fn the_all_ones_napot_entry_covers_everything() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.pmpaddr[0] = u64::MAX >> 10;
    csrs.pmpcfg[0] = 0b0001_1111;
    for mode in [Priv::User, Priv::Supervisor, Priv::Machine] {
        assert!(pmp_allows(&csrs, 0x8000_0000, 8, Access::Store, mode));
    }
}

#[test]
fn a_tor_entry_uses_the_previous_address_as_its_base() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.pmpaddr[0] = 0x1000 >> 2;
    csrs.pmpaddr[1] = 0x2000 >> 2;
    csrs.pmpcfg[1] = 0b0000_1001; // A = TOR, R
    assert!(!pmp_allows(&csrs, 0x0fff, 1, Access::Load, Priv::User));
    assert!(pmp_allows(&csrs, 0x1000, 1, Access::Load, Priv::User));
    assert!(!pmp_allows(&csrs, 0x2000, 1, Access::Load, Priv::User));
}

#[test]
fn a_locked_entry_constrains_machine_mode_too() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.pmpaddr[0] = u64::MAX >> 10;
    csrs.pmpcfg[0] = 0x80 | 0b0001_1001; // locked, NAPOT, read-only
    assert!(pmp_allows(&csrs, 0x1000, 4, Access::Load, Priv::Machine));
    assert!(!pmp_allows(&csrs, 0x1000, 4, Access::Store, Priv::Machine));
}

#[test]
fn a_page_with_an_entry_inside_it_is_not_uniform_even_when_the_page_is_allowed() {
    // The exact hazard `pmp_page_uniform` exists for, and the reason
    // asking `pmp_allows` about the whole page is not the same question.
    // An entry lying *wholly inside* the page contains neither its first
    // byte nor its last, so `pmp_allows`'s loop skips it for the page and
    // matches it for an access in the middle — a page-wide grant sitting
    // in front of a byte-wide refusal.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    // Entry 0: sixteen bytes at 0x8000_1010 — strictly inside the page,
    // touching neither its first byte nor its last — with no permissions.
    csrs.pmpaddr[0] = (0x8000_1010u64 >> 2) | 1;
    csrs.pmpcfg[0] = 0b0001_1000; // NAPOT, no R/W/X
    // Entry 1: everything, readable.
    csrs.pmpaddr[1] = u64::MAX >> 10;
    csrs.pmpcfg[1] = 0b0001_1001; // NAPOT, R
    let page = 0x8000_1000;
    assert!(
        pmp_allows(&csrs, page, PAGE_SIZE, Access::Load, Priv::Supervisor),
        "the page-wide question falls through to the entry that grants"
    );
    assert!(
        !pmp_allows(&csrs, page + 0x10, 4, Access::Load, Priv::Supervisor),
        "but an access inside it reaches the entry that refuses"
    );
    assert!(
        !pmp_page_uniform(&csrs, page, Access::Load, Priv::Supervisor),
        "so the page must never be cached as fast"
    );
}

#[test]
fn a_page_an_entry_only_half_covers_is_not_uniform_either() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    // A TOR entry ending in the middle of the page: readable below, and
    // nothing matches above.
    csrs.pmpaddr[0] = (0x8000_1800u64) >> 2;
    csrs.pmpcfg[0] = 0b0000_1001; // TOR, R
    assert!(!pmp_page_uniform(
        &csrs,
        0x8000_1000,
        Access::Load,
        Priv::Supervisor
    ));
    // The page below it is wholly inside, so that one is uniform.
    assert!(pmp_page_uniform(
        &csrs,
        0x8000_0000,
        Access::Load,
        Priv::Supervisor
    ));
}

#[test]
fn a_uniform_page_answers_the_same_way_everywhere_in_it() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.pmpaddr[0] = u64::MAX >> 10;
    csrs.pmpcfg[0] = 0b0001_1001; // NAPOT over everything, read-only
    let page = 0x8000_2000;
    assert!(pmp_page_uniform(
        &csrs,
        page,
        Access::Load,
        Priv::Supervisor
    ));
    for off in [0, 8, PAGE_SIZE - 8] {
        assert!(pmp_allows(
            &csrs,
            page + off,
            8,
            Access::Load,
            Priv::Supervisor
        ));
    }
    // Uniform is not the same as allowed: a store is refused everywhere in
    // the same page, and the shadow must not cache that as fast either.
    assert!(!pmp_page_uniform(
        &csrs,
        page,
        Access::Store,
        Priv::Supervisor
    ));
}

#[test]
fn an_entry_that_only_touches_a_page_does_not_make_it_non_uniform() {
    // The other edge of the same test, and the one a *conservative*
    // mistake hides in: an entry that stops exactly where the page starts,
    // or starts exactly where it ends, overlaps nothing. Refusing those
    // costs no correctness and is therefore invisible to every agreement
    // test — it just quietly turns the fast path off for the page next to
    // every PMP region a firmware configures, which on this board is the
    // page next to everything OpenSBI locks down.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    let page = 0x8000_1000;
    // Entry 0: TOR ending exactly at the page's first byte.
    csrs.pmpaddr[0] = page >> 2;
    csrs.pmpcfg[0] = 0b0000_1001; // TOR, R
    // Entry 1: NA4 at exactly the page's end, so it starts where the page
    // stops.
    csrs.pmpaddr[1] = (page + PAGE_SIZE) >> 2;
    csrs.pmpcfg[1] = 0b0001_0001; // NA4, R
    // Entry 2: everything, so the page itself has a granting match.
    csrs.pmpaddr[2] = u64::MAX >> 10;
    csrs.pmpcfg[2] = 0b0001_1001; // NAPOT, R
    assert!(
        pmp_page_uniform(&csrs, page, Access::Load, Priv::Supervisor),
        "an adjacent entry is not an overlapping one"
    );
}

#[test]
fn an_empty_pmp_range_is_no_range_at_all() {
    // A TOR entry whose top is not above its bottom matches nothing —
    // `pmp_allows` has always skipped it. `pmp_page_uniform` has to skip
    // it too, or an empty range that happens to sit inside a page turns
    // the fast path off for it forever, silently and for no reason.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    let page = 0x8000_1000;
    // A TOR entry at the same address as the one below it: an empty range,
    // strictly inside the page.
    csrs.pmpaddr[0] = (page + 0x100) >> 2;
    csrs.pmpcfg[0] = 0; // A = OFF, so entry 1's bottom is entry 0's address
    csrs.pmpaddr[1] = (page + 0x100) >> 2;
    csrs.pmpcfg[1] = 0b0000_1001; // TOR, R -- range is [x, x), empty
    csrs.pmpaddr[2] = u64::MAX >> 10;
    csrs.pmpcfg[2] = 0b0001_1001; // NAPOT over everything, R
    assert_eq!(pmp_range(&csrs, 1), None, "an empty range matches nothing");
    assert!(
        pmp_page_uniform(&csrs, page, Access::Load, Priv::Supervisor),
        "and so cannot be the thing that makes a page non-uniform"
    );
}

#[test]
fn a_hart_with_no_pmp_entries_calls_every_page_uniform() {
    let csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, 0);
    assert!(pmp_page_uniform(&csrs, 0, Access::Load, Priv::Supervisor));
    // And a hart with entries but none configured refuses S-mode
    // everywhere — uniformly, but as a refusal.
    let csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    assert!(!pmp_page_uniform(&csrs, 0, Access::Load, Priv::Supervisor));
    assert!(pmp_page_uniform(&csrs, 0, Access::Load, Priv::Machine));
}

#[cfg(feature = "jit")]
#[test]
fn the_shadow_indexes_exactly_as_this_table_does() {
    // The lockstep the compiled fast path's single tick rests on: a page
    // must land in the same slot in both, or an eviction here leaves a
    // shadow entry alive that promises a hit this table no longer has.
    use crate::core::space::AddressSpace;
    use alloc::sync::Arc;
    let space = Arc::new(AddressSpace::new("mem", 64));
    let mut tlb = Tlb::new();
    assert!(!tlb.has_shadow());
    tlb.attach_shadow(space);
    let shadow = tlb.shadow_mut().expect("just attached");
    assert_eq!(shadow.entries(), TLB_ENTRIES as u64);
    // And the index is the same function of the page in both.
    assert_eq!(crate::jit::PAGE_SIZE, PAGE_SIZE);
}

#[cfg(feature = "jit")]
#[test]
fn a_flush_of_this_table_empties_the_shadow_with_it() {
    // A flush is not a generation bump: `Tlb::flush` is what a reset, a
    // debugger's CSR write and a snapshot restore do, and none of them has
    // to move `translation_gen`. So a shadow entry that outlived one would
    // still *match* its tag while the entry it stands for is gone — a
    // compiled load charging one tick where the interpreter walks, and, if
    // the restored `satp` maps the page somewhere else, reading the wrong
    // physical page outright.
    use crate::core::space::{AddressSpace, RamStore, Region};
    use crate::ir::AccessKind;
    use alloc::sync::Arc;
    let ram = Arc::new(RamStore::new(0x4000));
    let space = AddressSpace::new("mem", 64);
    space
        .topology()
        .map(Region::ram("ram", ram), 0)
        .expect("nothing else is mapped");
    let mut tlb = Tlb::new();
    tlb.attach_shadow(Arc::new(space));
    let ctx = crate::jit::Context {
        level: Priv::Supervisor.bits() as u8,
        translating: true,
    };
    let shadow = tlb.shadow_mut().expect("just attached");
    shadow.fill(AccessKind::Load, 0, 0, ctx);
    assert!(
        shadow.caches(AccessKind::Load, 0, ctx),
        "the fixture never cached the page it is about to flush"
    );
    tlb.flush();
    let shadow = tlb.shadow_mut().expect("the shadow survives a flush");
    assert!(
        !shadow.caches(AccessKind::Load, 0, ctx),
        "its contents did not"
    );
}

/// A hit is a hit on the page, the address space, the privilege and the
/// generation — all four, compared, not hashed together.
///
/// The tag used to be `(generation << 40) ^ vpn * K ^ (asid << 2) ^
/// mode`. A product fills all sixty-four bits, so the generation was not
/// "in the high bits" of anything: two pages whose numbers agree in their
/// low forty bits have products that differ only above bit 40, and a
/// generation that differs by exactly that amount cancels it. The pair
/// below is a user page and the page at the top of the address space
/// with the same low bits, which share a slot — and the old tag answered
/// the second with the first's frame.
#[test]
fn a_lookup_compares_every_field_of_the_tag() {
    let mut tlb = Tlb::new();
    let user = 0x1234u64;
    let kernel = user | (0xfff << 40);
    // `(0xfff << 40) * K`, shifted back down: the generation distance at
    // which the old hash made the two indistinguishable.
    let distance = (0xfffu64.wrapping_mul(0x9e37_79b9_7f4a_7c15)) & 0xff_ffff;
    let s = Priv::Supervisor;
    tlb.insert(Access::Load, user, 0, s, 0, 0x4000);
    assert_eq!(tlb.lookup(Access::Load, user, 0, s, 0), Some(0x4000));
    assert_eq!(
        tlb.lookup(Access::Load, kernel, 0, s, distance),
        None,
        "another page, in another generation"
    );
    // Generations 2^24 apart were the same generation, too.
    assert_eq!(tlb.lookup(Access::Load, user, 0, s, 1 << 24), None);
    assert_eq!(tlb.lookup(Access::Load, user | (1 << 8), 0, s, 0), None);
}

#[test]
fn the_tlb_hits_only_on_an_exact_tag() {
    let mut tlb = Tlb::new();
    tlb.insert(Access::Load, 0x1234, 7, Priv::Supervisor, 3, 0x4000);
    assert_eq!(
        tlb.lookup(Access::Load, 0x1234, 7, Priv::Supervisor, 3),
        Some(0x4000)
    );
    // A different access type, ASID, privilege or generation all miss.
    assert_eq!(
        tlb.lookup(Access::Store, 0x1234, 7, Priv::Supervisor, 3),
        None
    );
    assert_eq!(
        tlb.lookup(Access::Load, 0x1234, 8, Priv::Supervisor, 3),
        None
    );
    assert_eq!(tlb.lookup(Access::Load, 0x1234, 7, Priv::User, 3), None);
    assert_eq!(
        tlb.lookup(Access::Load, 0x1234, 7, Priv::Supervisor, 4),
        None
    );
    tlb.flush();
    assert_eq!(
        tlb.lookup(Access::Load, 0x1234, 7, Priv::Supervisor, 3),
        None
    );
}

#[test]
fn a_non_zero_asid_does_not_move_the_root_page_table() {
    // How Linux discovers ASIDLEN, and the shape that found this bug:
    // write all ones to `satp.ASID`, read back which bits stuck. Volume
    // II makes `ASID` a separate field from `PPN`, so a walk under an
    // all-ones ASID must reach exactly the same leaf.
    let (mut csrs, mut ram) = sv39_machine(pte::R | pte::A);
    let bare = translate(&csrs, &mut ram, 0x0123, Access::Load, Priv::Supervisor);
    assert_eq!(bare, Ok(0x4123));
    csrs.satp |= 0xffff << 44;
    assert_eq!(root(&csrs), 0x1000, "ASID is not part of the root address");
    assert_eq!(
        translate(&csrs, &mut ram, 0x0123, Access::Load, Priv::Supervisor),
        bare,
        "an all-ones ASID must not move the page tables"
    );
}

#[test]
fn every_asid_bit_sticks_and_none_of_them_reaches_the_ppn() {
    // `satp.ASID` is WARL and this core implements all of it: 16 bits
    // under Sv39, 9 under Sv32. Software probes the width by writing ones
    // and reading back, so what sticks here is what a guest believes.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.write(num::SATP, (8 << 60) | (0xffff << 44) | 0x81fcb)
        .unwrap();
    assert_eq!(asid(&csrs), 0xffff);
    assert_eq!(root(&csrs), 0x81fcb << 12);

    let mut csrs = Csrs::new(Xlen::Rv32, Extensions::GC, 0, PMP_ENTRIES);
    csrs.write(num::SATP, (1 << 31) | (0x1ff << 22) | 0x123)
        .unwrap();
    assert_eq!(asid(&csrs), 0x1ff);
    assert_eq!(root(&csrs), 0x123 << 12);
}

#[test]
fn a_reserved_pte_bit_faults_rather_than_moving_the_page() {
    // Bits 63:54 of an Sv39 PTE are `N` and `PBMT` and the reserved space
    // between them. This core implements neither Svnapot nor Svpbmt, and
    // Volume II says a guest that sets one of those bits takes a page
    // fault — never a translation with the bit folded into the address.
    for bit in [54, 61, 62, 63] {
        let (csrs, mut ram) = sv39_machine(pte::R | pte::A);
        let leaf = ram.read_pte(0x3000, 8).unwrap();
        ram.write_pte(0x3000, 8, leaf | (1 << bit)).unwrap();
        assert_eq!(
            translate(&csrs, &mut ram, 0, Access::Load, Priv::Supervisor),
            Err(Fault::Page),
            "bit {bit} is reserved"
        );
    }
}

#[test]
fn a_satp_write_invalidates_the_whole_tlb_by_generation() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    let before = csrs.translation_gen;
    csrs.write(num::SATP, 8 << 60).unwrap();
    assert_ne!(csrs.translation_gen, before);
}

// -----------------------------------------------------------------
// The PMP span memo
// -----------------------------------------------------------------

/// A deterministic 64-bit stream, so a failure is reproducible from the
/// seed printed with it. `xorshift64*`, which is enough randomness to hit
/// entry-boundary cases and needs no dependency.
fn stream(seed: u64) -> impl FnMut() -> u64 {
    let mut s = seed | 1;
    move || {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        s.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
}

/// Every mode a span slot is indexed by.
const MODES: [Priv; 3] = [Priv::User, Priv::Supervisor, Priv::Machine];

#[test]
fn the_span_memo_answers_what_the_scan_answers() {
    // The memo is a memo of `pmp_allows` and of nothing else, so the test
    // is the equivalence itself over configurations shaped like the ones
    // firmware produces: a few small NAPOT and TOR entries near each other,
    // where the interesting cases — an access straddling an edge, an entry
    // hidden behind an earlier one, a locked entry constraining M-mode —
    // all live. A fixed seed, so a failure is one command to reproduce.
    let mut next = stream(0x5eed_1234_9abc_def0);
    let mut checked = 0u64;
    for _ in 0..200 {
        let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
        for i in 0..PMP_ENTRIES {
            // A = OFF | TOR | NA4 | NAPOT, uniformly, and random R/W/X and
            // lock bits: the same distribution the scan itself is written
            // against.
            let cfg = (next() & 0x9f) as u8;
            csrs.pmpcfg[i] = cfg;
            // Addresses clustered in a 4 KiB window around 0x1000 so that
            // entries actually overlap each other and the probes.
            csrs.pmpaddr[i] = ((0x1000 + (next() & 0xfff)) >> 2) | (next() & 0x7);
        }
        let mut tlb = Tlb::new();
        for _ in 0..64 {
            let addr = 0x1000u64.wrapping_add(next() & 0x1fff);
            let len = 1 << (next() & 3);
            let kind = match next() % 3 {
                0 => Access::Fetch,
                1 => Access::Load,
                _ => Access::Store,
            };
            let mode = MODES[(next() % 3) as usize];
            let want = pmp_allows(&csrs, addr, len, kind, mode);
            let got = tlb.pmp_allows(&csrs, addr, len, kind, mode);
            assert_eq!(
                got, want,
                "memo disagrees at {addr:#x} len {len} {kind:?} {mode:?}"
            );
            // Twice, because the second answer is the one that comes out of
            // the span rather than out of the scan that built it.
            assert_eq!(tlb.pmp_allows(&csrs, addr, len, kind, mode), want);
            checked += 1;
        }
    }
    assert_eq!(checked, 200 * 64);
}

#[test]
fn a_pmp_write_throws_the_memo_away() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    // Everything, readable and writable, for everyone.
    csrs.pmpaddr[0] = u64::MAX >> 10;
    csrs.pmpcfg[0] = 0b0001_1111;
    csrs.bump_pmp();
    let mut tlb = Tlb::new();
    assert!(tlb.pmp_allows(&csrs, 0x8000_0000, 8, Access::Store, Priv::Supervisor));
    // Take the write bit away. Without the generation the memo would keep
    // answering yes, which is the whole hazard of caching a permission.
    csrs.write(num::PMPCFG0, 0b0001_1001).unwrap();
    assert!(!tlb.pmp_allows(&csrs, 0x8000_0000, 8, Access::Store, Priv::Supervisor));
    assert!(tlb.pmp_allows(&csrs, 0x8000_0000, 8, Access::Load, Priv::Supervisor));
}

#[test]
fn a_pmpaddr_write_throws_the_memo_away() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    // A 4 KiB NAPOT window at 0x1000, readable.
    csrs.write(num::PMPADDR0, (0x1000 >> 2) | 0x1ff).unwrap();
    csrs.write(num::PMPCFG0, 0b0001_1001).unwrap();
    let mut tlb = Tlb::new();
    assert!(tlb.pmp_allows(&csrs, 0x1000, 4, Access::Load, Priv::Supervisor));
    // Slide the window off the address the memo remembers.
    csrs.write(num::PMPADDR0, (0x8000 >> 2) | 0x1ff).unwrap();
    assert!(!tlb.pmp_allows(&csrs, 0x1000, 4, Access::Load, Priv::Supervisor));
}

#[test]
fn one_mode_does_not_answer_for_another() {
    // A slot per mode exists because a trap into M-mode and the return are
    // the one alternation that happens at any rate; a single slot would
    // answer the wrong mode's question on every one of them.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.pmpaddr[0] = u64::MAX >> 10;
    // A = NAPOT, no permissions, unlocked: M-mode passes, S-mode does not.
    csrs.pmpcfg[0] = 0b0001_1000;
    csrs.bump_pmp();
    let mut tlb = Tlb::new();
    for _ in 0..4 {
        assert!(tlb.pmp_allows(&csrs, 0x8000_0000, 8, Access::Load, Priv::Machine));
        assert!(!tlb.pmp_allows(&csrs, 0x8000_0000, 8, Access::Load, Priv::Supervisor));
    }
}

#[test]
fn an_access_that_straddles_the_span_is_answered_by_the_scan() {
    // The span ends where the next entry begins, and an access across that
    // edge is the case `pmp_allows` refuses outright. The memo must not
    // widen its own span to cover it.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    // 16 bytes at 0x1000, readable.
    csrs.pmpaddr[0] = (0x1000 >> 2) | 1;
    csrs.pmpcfg[0] = 0b0001_1001;
    csrs.bump_pmp();
    let mut tlb = Tlb::new();
    assert!(tlb.pmp_allows(&csrs, 0x1008, 8, Access::Load, Priv::Supervisor));
    assert!(!tlb.pmp_allows(&csrs, 0x100e, 4, Access::Load, Priv::Supervisor));
    // And having asked the straddling question, the memo still answers the
    // contained one.
    assert!(tlb.pmp_allows(&csrs, 0x1008, 8, Access::Load, Priv::Supervisor));
}

#[test]
fn an_access_that_wraps_the_address_space_is_answered_by_the_scan() {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.pmpaddr[0] = u64::MAX >> 10;
    csrs.pmpcfg[0] = 0b0001_1111;
    csrs.bump_pmp();
    let mut tlb = Tlb::new();
    let want = pmp_allows(&csrs, u64::MAX, 8, Access::Load, Priv::Supervisor);
    assert_eq!(
        tlb.pmp_allows(&csrs, u64::MAX, 8, Access::Load, Priv::Supervisor),
        want
    );
}

#[test]
fn a_flush_throws_the_memo_away_with_the_translations() {
    // A snapshot restore replaces the whole `Csrs` and calls `flush`, and
    // the restored generation is not the saved hart's, so a span kept
    // across it would be tagged with a number that now means something
    // else.
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES);
    csrs.pmpaddr[0] = u64::MAX >> 10;
    csrs.pmpcfg[0] = 0b0001_1111;
    csrs.bump_pmp();
    let mut tlb = Tlb::new();
    assert!(tlb.pmp_allows(&csrs, 0x8000_0000, 8, Access::Store, Priv::Supervisor));
    tlb.flush();
    // Same question, same answer — but through a rebuilt span, which is
    // what a restore needs and what an assertion on the generation alone
    // would not show.
    csrs.pmpcfg[0] = 0b0001_1001;
    assert!(!tlb.pmp_allows(&csrs, 0x8000_0000, 8, Access::Store, Priv::Supervisor));
}
