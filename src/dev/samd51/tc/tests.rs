    use super::*;
    use crate::core::device::Device;

    fn tc() -> Block<Tc> {
        build(&Props::new()).unwrap()
    }

    /// As if every output were wired.
    fn listen_all(t: &Block<Tc>) {
        t.peripheral().listen.store(0x1f, Ordering::Relaxed);
        t.shared().reschedule();
    }

    #[test]
    fn match_frequency_mode_overflows_every_cc0_plus_one_counts() {
        let t = tc();
        // COUNT16, MFRQ, CC0 = 99, prescaler /4, OVF interrupt.
        t.poke_n(0x0c, 1, 1);
        t.poke_n(0x1c, 2, 99);
        t.poke_n(0x09, 1, OVF);
        t.poke(0x00, 2 << 8 | ENABLE);
        assert_eq!(t.next_event_tick(), Some(400));
        periph::run_for(&t, 399);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.peek_n(0x14, 2), 99);
        periph::run_for(&t, 1);
        assert_eq!(t.irq(), 1);
        assert_eq!(t.peek_n(0x14, 2), 0);
        t.poke_n(0x0a, 1, OVF);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.next_event_tick(), Some(800));
    }

    #[test]
    fn a_compare_match_sets_its_flag_and_a_long_run_sets_both() {
        const MC1: u32 = 1 << 5;
        let t = tc();
        t.poke_n(0x1e, 2, 10); // CC1
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        assert_eq!(t.peek_n(0x0a, 1), MC1);
        periph::run_for(&t, 0x2_0000);
        assert_eq!(t.peek_n(0x0a, 1), MC1 | OVF | MC0);
    }

    #[test]
    fn one_shot_stops_at_the_overflow_and_retrigger_restarts() {
        let t = tc();
        // COUNT8, PER = 9, one-shot.
        t.poke(0x00, 1 << 2);
        t.poke_n(0x1b, 1, 9);
        t.poke_n(0x05, 1, ONESHOT);
        t.poke(0x00, 1 << 2 | ENABLE);
        periph::run_for(&t, 100);
        assert_eq!(t.peek_n(0x0b, 1) & STOP, STOP);
        assert_eq!(t.peek_n(0x14, 1), 0);
        assert_eq!(t.peek_n(0x0a, 1) & OVF, OVF);
        t.poke_n(0x05, 1, CMD_RETRIGGER << 5);
        periph::run_for(&t, 5);
        assert_eq!(t.peek_n(0x14, 1), 5);
    }

    #[test]
    fn counting_down_reloads_top_and_buffers_apply_at_the_overflow() {
        let t = tc();
        t.poke_n(0x0c, 1, 1); // MFRQ
        t.poke_n(0x1c, 2, 4);
        t.poke_n(0x05, 1, DIR);
        t.poke(0x14, 4);
        t.poke(0x00, ENABLE);
        t.poke_n(0x30, 2, 7); // CCBUF0
        periph::run_for(&t, 4);
        assert_eq!(t.peek_n(0x14, 2), 0);
        assert_eq!(t.peek_n(0x1c, 2), 4, "not yet");
        periph::run_for(&t, 1);
        assert_eq!(t.peek_n(0x0a, 1) & OVF, OVF);
        assert_eq!(t.peek_n(0x1c, 2), 7, "CCBUF0 applied at the underflow");
        assert_eq!(t.peek_n(0x14, 2), 7, "reloaded with the new TOP");
    }

    #[test]
    fn mode_and_prescaler_are_enable_protected() {
        let t = tc();
        t.poke(0x00, ENABLE);
        t.poke(0x00, ENABLE | 1 << 2 | 7 << 8);
        assert_eq!(t.peek(0x00), ENABLE);
        t.poke(0x00, SWRST);
        assert_eq!(t.peek(0x00), 0);
        assert_eq!(t.peek_n(0x0b, 1), STOP);
    }

    #[test]
    fn npwm_waveform_edges_are_events_while_listened() {
        let t = tc();
        // COUNT8, PER = 9, NPWM, CC1 = 3: WO[1] high for 3 counts of 10.
        t.poke(0x00, 1 << 2);
        t.poke_n(0x1b, 1, 9);
        t.poke_n(0x0c, 1, WAVE_NPWM);
        t.poke_n(0x1d, 1, 3);
        t.poke(0x00, 1 << 2 | ENABLE);
        assert_eq!(t.next_event_tick(), None, "nothing listens");
        listen_all(&t);
        let mut highs = 0;
        for _ in 0..100 {
            let next = t.next_event_tick().unwrap();
            assert!(next > t.current_tick());
            let before = t.peripheral().state.lock().wo(1);
            let from = t.current_tick();
            t.advance_to(next);
            if before {
                highs += t.current_tick() - from;
            }
        }
        let elapsed = t.current_tick();
        assert_eq!(highs * 10 / elapsed, 3, "a 30% duty cycle");
    }

    #[test]
    fn nfrq_toggles_at_each_match() {
        let t = tc();
        t.poke_n(0x1c, 2, 5); // CC0
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 5);
        assert!(t.peripheral().state.lock().wo(0));
        periph::run_for(&t, 0x1_0000);
        assert!(!t.peripheral().state.lock().wo(0), "toggled again a period later");
        t.poke_n(0x0d, 1, 1); // INVEN0
        assert!(t.peripheral().state.lock().wo(0));
    }

    #[test]
    fn count_events_count_instead_of_the_clock() {
        let t = tc();
        t.poke_n(0x06, 2, TCEI | EVACT_COUNT);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 1000);
        assert_eq!(t.peek_n(0x14, 2), 0);
        for _ in 0..3 {
            t.shared().input(|p, ctx| {
                p.set_input(ctx, 0, Level::High);
                p.set_input(ctx, 0, Level::Low);
            });
        }
        assert_eq!(t.peek_n(0x14, 2), 3);
    }

    #[test]
    fn ppw_captures_period_and_width() {
        let t = tc();
        // CAPTEN0 | CAPTEN1, PPW.
        t.poke_n(0x06, 2, TCEI | EVACT_PPW);
        t.poke(0x00, 3 << 16 | ENABLE);
        let edge = |high| t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::from_bool(high)));
        edge(true);
        t.poke_n(0x0a, 1, INT_MASK); // the first capture is no period
        periph::run_for(&t, 30);
        edge(false);
        periph::run_for(&t, 70);
        edge(true);
        assert_eq!(t.peek_n(0x1c, 2), 100, "the period in CC0");
        assert_eq!(t.peek_n(0x1e, 2), 30, "the pulse width in CC1");
        assert_eq!(t.peek_n(0x0a, 1) & (MC0 | MC0 << 1), MC0 | MC0 << 1);
        edge(false);
        assert_eq!(t.peek_n(0x0a, 1) & ERR, ERR, "MC1 still set: an overrun");
    }

    #[test]
    fn a_retrigger_raises_the_overflow_dma_request() {
        let t = tc();
        t.peripheral().listen.store(1 << L_DMA_OVF, Ordering::Relaxed);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        t.peripheral().pulses.lock().clear();
        t.poke_n(0x05, 1, 1 << 5); // CMD = RETRIGGER
        assert_eq!(*t.peripheral().pulses.lock(), [L_DMA_OVF]);
    }

    /// Drive `pinx` (input `1 + x`) to `level`.
    fn pin(t: &Block<Tc>, x: u32, level: bool) {
        t.shared().input(|p, ctx| p.set_input(ctx, 1 + x, Level::from_bool(level)));
    }

    #[test]
    fn a_channel_captures_from_its_pin() {
        let t = tc();
        // Channel 0 captures from its pin on the rising edge, channel 1 on
        // the falling one (INVEN1).
        t.poke_n(0x0d, 1, 2);
        t.poke(0x00, COPEN0 | COPEN0 << 1 | 3 << 16 | ENABLE);
        periph::run_for(&t, 25);
        pin(&t, 0, true);
        assert_eq!(t.peek_n(0x1c, 2), 25);
        assert_eq!(t.peek_n(0x0a, 1) & MC0, MC0);
        pin(&t, 1, true);
        assert_eq!(t.peek_n(0x0a, 1) & MC0 << 1, 0, "a rising edge, inverted");
        periph::run_for(&t, 5);
        pin(&t, 1, false);
        assert_eq!(t.peek_n(0x1e, 2), 30);
        // An event no longer captures into a pin channel.
        t.poke_n(0x0a, 1, 0x33);
        t.poke_n(0x06, 2, TCEI | EVACT_STAMP);
        t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(t.peek_n(0x0a, 1) & (MC0 | MC0 << 1), 0);
    }

    #[test]
    fn retrigger_action_waits_for_its_event() {
        let t = tc();
        t.poke_n(0x06, 2, TCEI | EVACT_RETRIGGER);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 50);
        assert_eq!(t.peek_n(0x14, 2), 0);
        t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::High));
        periph::run_for(&t, 50);
        assert_eq!(t.peek_n(0x14, 2), 50);
    }

    #[test]
    fn a_debug_read_has_no_side_effect() {
        let t = tc();
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 7);
        assert_eq!(t.debug_peek_n(0x14, 2), 7);
        assert_eq!(t.current_tick(), 7);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = tc();
        a.poke_n(0x0c, 1, WAVE_NFRQ);
        a.poke(0x00, 3 << 8 | ENABLE);
        periph::run_for(&a, 1234);
        let b = tc();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().count(), a.peripheral().count());
    }
