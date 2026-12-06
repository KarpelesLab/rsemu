    use super::*;
    use crate::core::device::Device;

    fn rtc() -> Block<Rtc> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn mode0_compare_with_matchclr_is_a_periodic_interrupt() {
        let r = rtc();
        // DIV1 (PRESCALER 1), MATCHCLR, COMP0 = 9: a count of ten.
        r.poke(0x20, 9);
        r.poke(0x24, 0x1000);
        r.poke_n(0x0a, 2, CMP0);
        r.poke_n(0x00, 2, 1 << 8 | MATCHCLR | ENABLE);
        assert_eq!(r.next_event_tick(), Some(10));
        periph::run_for(&r, 9);
        assert_eq!(r.irq(), 0);
        periph::run_for(&r, 1);
        assert_eq!(r.irq(), 1);
        assert_eq!(r.peek_n(0x0c, 2), CMP0 | OVF | 0x01, "and PER0, at eight cycles");
        assert_eq!(r.peek(0x18), 0);
    }

    #[test]
    fn prescaler_off_counts_every_cycle_with_no_periodic_flags() {
        let r = rtc();
        // PRESCALER 0 (OFF) is GCLK_RTC/1 as DIV1 is (§21.8.1); only the
        // periodic flags go.
        r.poke(0x20, 31);
        r.poke_n(0x0a, 2, CMP0 | 0xff);
        r.poke_n(0x00, 2, MATCHCLR | ENABLE);
        periph::run_for(&r, 32);
        let flags = r.peek_n(0x0c, 2);
        assert_eq!(flags & (CMP0 | OVF), CMP0 | OVF, "the match came at 32 cycles");
        assert_eq!(flags & 0xff, 0, "and no PERn");
    }

    #[test]
    fn a_1k_source_slows_the_count_by_32() {
        let r = rtc();
        r.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        // DIV1024 of 1.024 kHz: one count a second.
        r.poke_n(0x00, 2, 11 << 8 | ENABLE);
        periph::run_for(&r, 32_768 * 3);
        assert_eq!(r.peek(0x18), 3);
    }

    #[test]
    fn mode1_wraps_at_per() {
        let r = rtc();
        r.poke_n(0x00, 2, MODE1 << 2);
        r.poke_n(0x1c, 2, 4);
        r.poke_n(0x0a, 2, OVF);
        r.poke_n(0x00, 2, MODE1 << 2 | 1 << 8 | ENABLE);
        periph::run_for(&r, 5);
        assert_eq!(r.irq(), 1);
        assert_eq!(r.peek_n(0x18, 2), 0);
    }

    #[test]
    fn mode2_runs_a_calendar_with_an_alarm() {
        let r = rtc();
        r.poke_n(0x00, 2, MODE2 << 2);
        // 28 Feb year 4 (a leap year), 23:59:58.
        let clock = 58 | 59 << 6 | 23 << 12 | 28 << 17 | 2 << 22 | 4 << 26;
        r.poke(0x18, clock);
        // Alarm on 00:00:00 of the day (MASK SEL = HHMMSS).
        r.poke(0x20, 0);
        r.poke_n(0x24, 1, 3);
        r.poke_n(0x0a, 2, CMP0);
        r.poke_n(0x00, 2, MODE2 << 2 | 1 << 8 | ENABLE);
        periph::run_for(&r, 2);
        let now = r.peek(0x18);
        assert_eq!(now >> 17 & 0x1f, 29, "the 29th of February");
        assert_eq!(now & 0x1_ffff, 0, "midnight");
        assert_eq!(r.irq(), 1, "the alarm");
    }

    #[test]
    fn a_wired_period_event_is_scheduled_at_its_cycle() {
        let r = rtc();
        // PER2 every 32 cycles, PEREO2 on, nothing enabled to interrupt.
        r.poke_n(0x04, 4, 1 << 2);
        r.poke_n(0x00, 2, 1 << 8 | ENABLE);
        assert_eq!(r.next_event_tick(), None, "not wired");
        r.peripheral().listen.store(1 << 2, Ordering::Relaxed);
        r.shared().reschedule();
        assert_eq!(r.next_event_tick(), Some(32));
        r.advance_to(32);
        assert_eq!(r.next_event_tick(), Some(64), "every period, flag set or not");
    }

    #[test]
    fn the_backup_registers_survive_a_warm_reset() {
        let r = rtc();
        r.poke(0x80, 0x1234);
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek(0x80), 0x1234);
        r.reset(ResetKind::Cold);
        assert_eq!(r.peek(0x80), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = rtc();
        a.poke(0x84, 7);
        a.poke_n(0x00, 2, 3 << 8 | ENABLE);
        periph::run_for(&a, 1000);
        let b = rtc();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().count(), a.peripheral().count());
    }
