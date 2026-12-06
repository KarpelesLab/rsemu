    use super::*;
    use crate::core::device::Device;

    fn freqm(msr: u64, rf: u64) -> Block<Freqm> {
        let f = build(&Props::new()).unwrap();
        f.peripheral()
            .fix_rates(Rational::integer(msr), Rational::integer(rf));
        f
    }

    #[test]
    fn a_measurement_counts_the_ratio_over_refnum_periods() {
        // 48 MHz against 32.768 kHz for 100 periods.
        let f = freqm(48_000_000, 32_768);
        f.poke_n(0x02, 2, 100);
        f.poke_n(0x09, 1, DONE);
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x01, 1, START);
        assert_eq!(f.peek_n(0x0b, 1) & BUSY, BUSY);
        periph::run_for(&f, 99);
        assert_eq!(f.peek_n(0x0b, 1) & BUSY, BUSY, "not before 100 periods");
        assert_eq!(f.peripheral().irq(), 0);
        periph::run_for(&f, 1);
        assert_eq!(f.peek_n(0x0b, 1), 0);
        assert_eq!(f.peek_n(0x0a, 1), DONE);
        assert_eq!(f.peripheral().irq(), 1);
        // 100 × 48e6 / 32768 = 146484.375.
        assert_eq!(f.peek(0x10), 146_484);
        f.poke_n(0x0a, 1, DONE);
        assert_eq!(f.peripheral().irq(), 0);
    }

    #[test]
    fn a_count_past_24_bits_sets_ovf() {
        let f = freqm(120_000_000, 1_000);
        f.poke_n(0x02, 2, 255);
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x01, 1, START);
        periph::run_for(&f, 255);
        // 255 × 120000 = 30.6e6, past 2^24.
        assert_eq!(f.peek_n(0x0b, 1), OVF);
        assert_eq!(f.peek(0x10), 30_600_000 & 0xff_ffff);
        f.poke_n(0x0b, 1, OVF);
        assert_eq!(f.peek_n(0x0b, 1), 0);
    }

    #[test]
    fn a_stopped_reference_never_ends_and_a_disable_abandons() {
        let f = freqm(48_000_000, 0);
        f.poke_n(0x02, 2, 4);
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x01, 1, START);
        periph::run_for(&f, 1_000);
        assert_eq!(f.peek_n(0x0b, 1), BUSY);
        f.poke_n(0x00, 1, 0);
        assert_eq!(f.peek_n(0x0b, 1), 0);
        assert_eq!(f.peek_n(0x0a, 1), 0);
    }

    #[test]
    fn cfga_is_enable_protected_and_start_needs_enable() {
        let f = freqm(1_000, 10);
        f.poke_n(0x02, 2, 7);
        f.poke_n(0x01, 1, START);
        assert_eq!(f.peek_n(0x0b, 1), 0, "a start while disabled does nothing");
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x02, 2, 9);
        assert_eq!(f.peek_n(0x02, 2), 7);
    }

    #[test]
    fn reads_have_no_side_effects_and_a_snapshot_round_trips() {
        let a = freqm(48_000_000, 1_000_000);
        a.poke_n(0x02, 2, 10);
        a.poke_n(0x00, 1, ENABLE);
        a.poke_n(0x01, 1, START);
        for off in (0..0x14).step_by(4) {
            let _ = a.peek(off);
        }
        assert_eq!(a.peek_n(0x0b, 1), BUSY);
        let b = freqm(48_000_000, 1_000_000);
        periph::round_trip(&a, &b);
        periph::run_for(&b, 10);
        assert_eq!(b.peek(0x10), 480);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x10), 0);
    }
