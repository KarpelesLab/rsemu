    use super::*;
    use crate::core::device::Device;

    fn ccl() -> Block<Ccl> {
        build(&Props::new()).unwrap()
    }

    fn set(c: &Block<Ccl>, line: u32, high: bool) {
        c.shared()
            .run(|p, ctx| p.set_input(ctx, line, Level::from_bool(high)));
    }

    #[test]
    fn a_lut_is_its_truth_table_over_the_pins() {
        let c = ccl();
        // LUT0: IN0 and IN1 from pins, IN2 masked, an AND: TRUTH = 0b1000.
        c.poke(0x08, 0x08 << 24 | IN_IO << 12 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        assert_eq!(c.peripheral().outputs_now(), 0);
        set(&c, L_IO, true);
        assert_eq!(c.peripheral().outputs_now(), 0);
        set(&c, L_IO + 1, true);
        assert_eq!(c.peripheral().outputs_now(), 1);
        // CTRL.ENABLE off: the LUT reads zero.
        c.poke_n(0x00, 1, 0);
        assert_eq!(c.peripheral().outputs_now(), 0);
    }

    #[test]
    fn lutctrl_is_enable_protected() {
        let c = ccl();
        c.poke(0x0c, 0x55 << 24 | LUT_ENABLE);
        c.poke(0x0c, 0xaa << 24 | LUT_ENABLE);
        assert_eq!(c.peek(0x0c) >> 24, 0x55, "TRUTH held while enabled");
        c.poke(0x0c, 0);
        c.poke(0x0c, 0xaa << 24);
        assert_eq!(c.peek(0x0c) >> 24, 0xaa);
    }

    #[test]
    fn linked_luts_and_an_rs_latch() {
        let c = ccl();
        // LUT1 = IN3 (pin 3), passed through: TRUTH 0b10 on IN0 of LUT1.
        c.poke(0x0c, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        // LUT0 = LINK (LUT1's output) on IN0: S follows LUT1.
        // LUT0's sequencer is an RS latch with R = LUT1 too: set both, the
        // latch holds; so drive R from pin 4 instead: LUT1 = IN4 (IN1).
        c.poke(0x0c, 0);
        c.poke(0x0c, 0x0c << 24 | IN_IO << 12 | LUT_ENABLE); // LUT1 = IN4
        c.poke(0x08, 0x02 << 24 | IN_IO << 8); // LUT0 = IN0, disabled
        c.poke_n(0x04, 1, SEQ_RS);
        c.poke(0x08, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        set(&c, L_IO, true); // S
        set(&c, L_IO, false);
        assert_eq!(c.peripheral().outputs_now() & 1, 1, "set, and held");
        set(&c, L_IO + 4, true); // R
        assert_eq!(c.peripheral().outputs_now() & 1, 0, "reset");
        // LINK: LUT2 copies LUT3, LUT3 is pin 9.
        c.poke(0x14, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke(0x10, 0x02 << 24 | IN_LINK << 8 | LUT_ENABLE);
        set(&c, L_IO + 9, true);
        assert_eq!(c.peripheral().outputs_now() >> 2 & 3, 3);
    }

    #[test]
    fn an_event_input_is_a_strobe() {
        let c = ccl();
        // LUT0 = the event on IN0, LUTEI, with the LUT's output on its event
        // output; the strobe ends with the delivery, so OUT reads low after.
        c.poke(0x08, LUTEO | LUTEI | 0x02 << 24 | IN_EVENT << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        set(&c, L_EV, true);
        assert_eq!(c.peripheral().outputs_now(), 0, "a strobe, not a level");
        assert!(c.peripheral().state.lock().input(L_EV));
    }

    #[test]
    fn a_d_flip_flop_takes_d_only_at_the_clock_edge() {
        let c = ccl();
        // D = pin IN0 through LUT0, G = pin IN3 through LUT1.
        c.poke(0x0c, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x04, 1, SEQ_DFF);
        c.poke(0x08, 0x02 << 24 | IN_IO << 8 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        set(&c, L_IO, true);
        set(&c, L_IO + 3, true);
        assert_eq!(c.peripheral().outputs_now() & 1, 0, "no edge yet");
        periph::run_for(&c, 1);
        assert_eq!(c.peripheral().outputs_now() & 1, 1, "captured at the edge");
        // G low: D falling is not taken, at any edge.
        set(&c, L_IO + 3, false);
        set(&c, L_IO, false);
        periph::run_for(&c, 3);
        assert_eq!(c.peripheral().outputs_now() & 1, 1, "held");
        // G high again: the next edge takes D.
        set(&c, L_IO + 3, true);
        assert_eq!(c.peripheral().outputs_now() & 1, 1);
        periph::run_for(&c, 1);
        assert_eq!(c.peripheral().outputs_now() & 1, 0);
    }

    #[test]
    fn a_jk_flip_flop_toggles_on_the_clock() {
        let c = ccl();
        // J = K = 1: LUT0 and LUT1 tables of all ones.
        c.poke(0x0c, 0xff << 24 | LUT_ENABLE);
        c.poke_n(0x04, 1, SEQ_JK);
        c.poke(0x08, 0xff << 24 | LUT_ENABLE);
        c.poke_n(0x00, 1, ENABLE);
        let before = c.peripheral().outputs_now() & 1;
        c.peripheral().listen.store(1, Ordering::Relaxed);
        c.shared().reschedule();
        periph::run_for(&c, 3);
        assert_ne!(c.peripheral().outputs_now() & 1, before, "three edges, toggled");
        periph::run_for(&c, 2);
        assert_ne!(c.peripheral().outputs_now() & 1, before, "two more, the same");
    }

    #[test]
    fn a_snapshot_round_trips_and_debug_reads_change_nothing() {
        let a = ccl();
        a.poke(0x08, 0x08 << 24 | IN_IO << 12 | IN_IO << 8 | LUT_ENABLE);
        a.poke_n(0x00, 1, ENABLE);
        set(&a, L_IO, true);
        set(&a, L_IO + 1, true);
        let before = a.peek(0x08);
        assert_eq!(a.debug_peek_n(0x08, 4), before);
        let b = ccl();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().outputs_now(), 1);
        assert_eq!(b.peek(0x08), before);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x08), 0);
    }
