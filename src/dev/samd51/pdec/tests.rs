    use super::*;
    use crate::core::device::Device;

    fn pdec() -> Block<Pdec> {
        build(&Props::new()).unwrap()
    }

    fn set(p: &Block<Pdec>, line: u32, high: bool) {
        p.shared()
            .run(|d, ctx| d.set_input(ctx, line, Level::from_bool(high)));
    }

    /// Drive phases A and B through `steps` of the Gray sequence (up when
    /// `up`), starting from both low.
    fn quadrature(p: &Block<Pdec>, steps: usize, up: bool) {
        let seq: [(bool, bool); 4] = [(true, false), (true, true), (false, true), (false, false)];
        let inputs = p.peripheral().state.lock().inputs;
        let (mut a, mut b) = (inputs & 1 != 0, inputs & 2 != 0);
        for _ in 0..steps {
            let i = seq.iter().position(|&s| s == (a, b)).unwrap();
            let next = if up { seq[(i + 1) % 4] } else { seq[(i + 3) % 4] };
            if next.0 != a {
                set(p, L_QDI, next.0);
            }
            if next.1 != b {
                set(p, L_QDI + 1, next.1);
            }
            (a, b) = next;
        }
    }

    /// QDEC X4 on pins 0 and 1, pin 2 the index held high, 9-bit angular.
    fn qdec(p: &Block<Pdec>) {
        set(p, L_QDI + 2, true);
        p.poke(0x00, 7 << 16 | ENABLE);
        p.poke_n(0x05, 1, CMD_START << 5);
    }

    #[test]
    fn x4_counts_four_per_cycle_and_reports_direction() {
        let p = pdec();
        qdec(&p);
        p.poke_n(0x09, 1, INT_MASK);
        quadrature(&p, 8, true);
        assert_eq!(p.peripheral().count(), 8);
        assert_eq!(p.peek_n(0x0a, 1) & VLC, VLC);
        p.poke_n(0x0a, 1, 0xff);
        quadrature(&p, 1, false);
        assert_eq!(p.peripheral().count(), 7);
        assert_eq!(p.peek_n(0x0a, 1) & DIR, 0, "one step back is not yet a change");
        quadrature(&p, 1, false);
        assert_eq!(p.peripheral().count(), 6);
        assert_eq!(p.peek_n(0x0a, 1) & DIR, DIR, "the second confirms it");
        assert_eq!(p.peek_n(0x0c, 2) & S_DIR, S_DIR);
        // Both phases at once is a quadrature error.
        set(&p, L_QDI, true);
        p.shared().run(|d, ctx| {
            let mut s = d.state.lock();
            s.inputs ^= 3;
            let mut ev = 0;
            s.signals_changed(&mut ev);
            d.emit(&s, ctx, ev);
        });
        assert_eq!(p.peek_n(0x0c, 2) & QERR, QERR);
    }

    #[test]
    fn the_angular_counter_wraps_into_the_revolution_counter() {
        let p = pdec();
        // PEREN with CC0 = 7: an 8-count wheel.
        p.poke(0x20, 7);
        set(&p, L_QDI + 2, true);
        p.poke(0x00, PEREN | 7 << 16 | ENABLE);
        p.poke_n(0x05, 1, CMD_START << 5);
        quadrature(&p, 8, true);
        assert_eq!(p.peripheral().count(), 1 << 9, "one revolution, angle zero");
        quadrature(&p, 9, false);
        assert_eq!(p.peripheral().count() & 0x1ff, 7, "back across the wrap");
    }

    #[test]
    fn counter_mode_counts_the_prescaled_clock_and_overflows_at_cc0() {
        let p = pdec();
        p.poke(0x20, 9);
        p.poke_n(0x14, 1, 1); // DIV2
        p.poke_n(0x09, 1, OVF);
        p.poke(0x00, PEREN | MODE_COUNTER << 2 | ENABLE);
        periph::run_for(&p, 10);
        assert_eq!(p.peripheral().count(), 5);
        assert_eq!(p.peek_n(0x0a, 1) & OVF, 0);
        periph::run_for(&p, 10);
        assert_eq!(p.peek_n(0x0a, 1) & OVF, OVF, "ten counts: 0..=9 and round");
        assert_eq!(p.peripheral().count(), 0);
    }

    #[test]
    fn counter_mode_can_count_events() {
        let p = pdec();
        p.poke_n(0x06, 2, 1 << 5 | EVACT_COUNT);
        p.poke(0x00, MODE_COUNTER << 2 | ENABLE);
        for _ in 0..3 {
            set(&p, L_EV, true);
            set(&p, L_EV, false);
        }
        periph::run_for(&p, 100);
        assert_eq!(p.peripheral().count(), 3);
    }

    #[test]
    fn hall_codes_check_and_match() {
        let p = pdec();
        p.poke(0x20, 0xff00 | 3); // window from 0xff (never met), MC0 on 3
        p.poke(0x24, 0xff00);
        p.poke(0x00, 7 << 16 | MODE_HALL << 2 | ENABLE);
        set(&p, L_QDI, true); // code 1
        p.poke_n(0x05, 1, CMD_START << 5);
        set(&p, L_QDI + 1, true); // code 3
        assert_eq!(p.peek_n(0x0a, 1) & MC0, MC0);
        assert_eq!(p.peek_n(0x0c, 2) & WINERR, WINERR, "too soon for the window");
        set(&p, L_QDI + 2, true); // code 7: invalid
        assert_eq!(p.peek_n(0x0c, 2) & HERR, HERR);
    }

    #[test]
    fn buffers_wait_for_update_and_lupd() {
        let p = pdec();
        p.poke(0x30, 0x1234);
        assert_eq!(p.peek_n(0x0c, 2) & CCBUFV0, CCBUFV0);
        p.poke_n(0x05, 1, LUPD | CMD_UPDATE << 5);
        assert_eq!(p.peek(0x20), 0x1234, "a forced update ignores LUPD");
        assert_eq!(p.peek_n(0x0c, 2) & CCBUFV0, 0);
    }

    #[test]
    fn a_snapshot_round_trips_and_debug_reads_change_nothing() {
        let a = pdec();
        qdec(&a);
        quadrature(&a, 5, true);
        let flags = a.peek_n(0x0a, 1);
        assert_eq!(a.debug_peek_n(0x0a, 1), flags);
        let b = pdec();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().count(), 5);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek_n(0x0c, 2), STATUS_RESET);
    }
