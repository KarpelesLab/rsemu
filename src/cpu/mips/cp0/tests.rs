use super::*;

#[test]
fn the_mode_stack_is_three_deep_and_rfe_pops_it() {
    let mut cp0 = Cp0::new(0);
    // User mode, interrupts on: KUc = IEc = 1, the rest clear.
    cp0.status = status::KUC | status::IEC;
    cp0.push_mode();
    assert_eq!(
        cp0.status & status::STACK,
        status::KUP | status::IEP,
        "the current pair moved to previous and the new current is kernel \
             mode with interrupts off"
    );
    assert!(cp0.kernel_mode());
    assert!(!cp0.interrupts_enabled());

    cp0.pop_mode();
    assert_eq!(cp0.status & status::STACK, status::KUC | status::IEC);
    assert!(!cp0.kernel_mode());
    assert!(cp0.interrupts_enabled());
}

#[test]
fn a_third_nested_exception_loses_the_outermost_level() {
    // The R3000 has no EXL: the stack is three deep and the third push
    // shifts the oldest pair off the end. A model that quietly kept it
    // would let a guest return from a nesting depth real hardware cannot.
    let mut cp0 = Cp0::new(0);
    cp0.status = status::KUC | status::IEC;
    cp0.push_mode();
    cp0.push_mode();
    assert_eq!(cp0.status & status::STACK, status::KUO | status::IEO);
    cp0.push_mode();
    assert_eq!(cp0.status & status::STACK, 0, "the outermost pair is gone");
}

#[test]
fn rfe_leaves_the_old_pair_in_place() {
    // The shift duplicates the old pair rather than clearing it, so two
    // RFEs in a row give the same answer twice. That is the hardware's
    // behaviour and software depends on it not being a rotate.
    let mut cp0 = Cp0::new(0);
    cp0.status = status::KUO | status::IEO;
    cp0.pop_mode();
    assert_eq!(
        cp0.status & status::STACK,
        status::KUO | status::IEO | status::KUP | status::IEP
    );
    cp0.pop_mode();
    assert_eq!(
        cp0.status & status::STACK,
        status::KUO | status::IEO | status::KUP | status::IEP | status::KUC | status::IEC
    );
}

#[test]
fn the_segments_are_where_the_manual_puts_them() {
    assert_eq!(Segment::of(0x0000_0000), Segment::Kuseg);
    assert_eq!(Segment::of(0x7fff_ffff), Segment::Kuseg);
    assert_eq!(Segment::of(0x8000_0000), Segment::Kseg0);
    assert_eq!(Segment::of(0x9fff_ffff), Segment::Kseg0);
    assert_eq!(Segment::of(0xa000_0000), Segment::Kseg1);
    assert_eq!(Segment::of(0xbfff_ffff), Segment::Kseg1);
    assert_eq!(Segment::of(0xc000_0000), Segment::Kseg2);
    assert_eq!(Segment::of(0xffff_ffff), Segment::Kseg2);

    // The two direct-mapped segments are the same physical memory.
    assert_eq!(Segment::unmapped_phys(0x8000_1234), 0x0000_1234);
    assert_eq!(Segment::unmapped_phys(0xa000_1234), 0x0000_1234);
    assert_eq!(Segment::unmapped_phys(0xbfc0_0000), 0x1fc0_0000);
}

#[test]
fn only_kuseg_takes_the_refill_vector() {
    assert!(Segment::Kuseg.uses_refill_vector());
    assert!(!Segment::Kseg2.uses_refill_vector());
    assert!(Segment::Kseg2.mapped());
    assert!(!Segment::Kseg0.mapped());
}

#[test]
fn context_holds_the_faulting_page_where_the_r3000_puts_it() {
    let mut cp0 = Cp0::new(0);
    cp0.context = 0x1234_5678;
    cp0.set_context_vpn(0x0abc_d123);
    // PTEBase, bits 31..21, is untouched.
    assert_eq!(cp0.context & 0xffe0_0000, 0x1234_5678 & 0xffe0_0000);
    // BadVPN, bits 20..2, is VA[30:12].
    assert_eq!((cp0.context >> 2) & 0x7ffff, 0x0abcd);
    assert_eq!(cp0.context & 3, 0);
}

#[test]
fn random_counts_down_and_never_reaches_the_wired_entries() {
    let mut cp0 = Cp0::new(0);
    assert_eq!(cp0.random, 63);
    let mut seen_low = u32::MAX;
    for _ in 0..200 {
        cp0.tick_random();
        seen_low = seen_low.min(cp0.random);
    }
    assert_eq!(seen_low, TLB_WIRED, "TLBWR must never pick entries 0..7");
    assert!(cp0.random <= 63);
}

#[test]
fn a_tlb_entry_matches_on_asid_unless_it_is_global() {
    let mut tlb = Tlb::new();
    // Virtual page 0x1000_0 for ASID 5, valid and writable.
    tlb.set_entry(
        0,
        TlbEntry {
            hi: 0x1000_0000 | (5 << 6),
            lo: 0x0020_0000 | (1 << 9) | (1 << 10),
        },
    );
    assert!(matches!(tlb.lookup(0x1000_0abc, 5), Lookup::Hit { .. }));
    assert_eq!(tlb.lookup(0x1000_0abc, 6), Lookup::Miss);

    // The same entry marked global matches every address space.
    tlb.set_entry(
        0,
        TlbEntry {
            hi: 0x1000_0000 | (5 << 6),
            lo: 0x0020_0000 | (1 << 8) | (1 << 9) | (1 << 10),
        },
    );
    assert!(matches!(tlb.lookup(0x1000_0abc, 6), Lookup::Hit { .. }));
}

#[test]
fn an_entry_with_v_clear_is_invalid_rather_than_a_miss() {
    // The distinction decides which vector the exception takes, so it is
    // not a nicety: a refill goes to 0x8000_0000 and an invalid entry to
    // 0x8000_0080.
    let mut tlb = Tlb::new();
    tlb.set_entry(
        3,
        TlbEntry {
            hi: 0x2000_0000,
            lo: 0x0030_0000 | (1 << 8),
        },
    );
    assert_eq!(tlb.lookup(0x2000_0000, 0), Lookup::Invalid);
}

#[test]
fn two_matching_entries_are_a_conflict() {
    let mut tlb = Tlb::new();
    let e = TlbEntry {
        hi: 0x3000_0000,
        lo: 0x0040_0000 | (1 << 8) | (1 << 9),
    };
    tlb.set_entry(1, e);
    tlb.set_entry(2, e);
    assert_eq!(tlb.lookup(0x3000_0000, 0), Lookup::Conflict);
}

#[test]
fn probe_finds_the_index_tlbp_should_report() {
    let mut tlb = Tlb::new();
    tlb.set_entry(
        17,
        TlbEntry {
            hi: 0x4000_0000 | (9 << 6),
            lo: (1 << 9),
        },
    );
    assert_eq!(tlb.probe(0x4000_0000 | (9 << 6)), Some(17));
    assert_eq!(tlb.probe(0x4000_0000 | (8 << 6)), None);
}

#[test]
fn cop0_is_usable_from_kernel_mode_without_cu0() {
    let mut cp0 = Cp0::new(0);
    cp0.status = 0; // kernel mode, no CU bits at all
    assert!(cp0.coprocessor_usable(0));
    assert!(!cp0.coprocessor_usable(2));
    // In user mode it needs CU0 like any other coprocessor.
    cp0.status = status::KUC;
    assert!(!cp0.coprocessor_usable(0));
    cp0.status = status::KUC | status::CU0;
    assert!(cp0.coprocessor_usable(0));
}

#[test]
fn the_hardware_interrupt_bits_come_from_the_pins() {
    let mut cp0 = Cp0::new(0);
    // Software interrupt 0 requested, hardware pin 2 (Cause.IP4) high.
    cp0.cause = 1 << 8;
    let merged = cp0.cause_with(0b000_100);
    assert_eq!(merged & cause_bits::IP, (1 << 8) | (1 << 12));
    // Nothing is ready until the mask lets it through.
    assert_eq!(cp0.ready_interrupts(0b000_100), 0);
    cp0.status = status::IM;
    assert_eq!(cp0.ready_interrupts(0b000_100), 0b0001_0001);
}

#[test]
fn reverse_endianness_applies_only_to_user_mode() {
    let mut cp0 = Cp0::new(0);
    cp0.status = status::RE; // set, but kernel mode
    assert_eq!(cp0.data_endian(Endian::Big), Endian::Big);
    cp0.status = status::RE | status::KUC;
    assert_eq!(cp0.data_endian(Endian::Big), Endian::Little);
    cp0.status = status::KUC;
    assert_eq!(cp0.data_endian(Endian::Big), Endian::Big);
}

#[test]
fn the_lines_hold_six_pins_and_a_reset_request() {
    let lines = Lines::default();
    assert_eq!(lines.hw(), 0);
    lines.set_hw(0, true);
    lines.set_hw(5, true);
    assert_eq!(lines.hw(), 0b10_0001);
    lines.set_hw(0, false);
    assert_eq!(lines.hw(), 0b10_0000);
    // A seventh pin does not exist and is ignored rather than aliasing.
    lines.set_hw(6, true);
    assert_eq!(lines.hw(), 0b10_0000);

    assert!(!lines.take_reset_request());
    lines.request_reset();
    assert!(lines.take_reset_request());
    assert!(!lines.take_reset_request());
}
