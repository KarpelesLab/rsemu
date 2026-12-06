    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn timer() -> Block<Timer> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn compare_with_the_clear_shortcut_has_a_period_of_cc() {
        let t = timer();
        t.poke(PRESCALER, 0);
        t.poke(BITMODE, 3);
        t.poke(CC, 100);
        t.poke(0x200, 1); // COMPARE0_CLEAR
        t.poke(START, 1);
        assert_eq!(t.next_event_tick(), Some(100));
        run_for(&t, 99);
        assert_eq!(t.peek(COMPARE), 0);
        run_for(&t, 1);
        assert_eq!(t.peek(COMPARE), 1);
        assert_eq!(t.peripheral().counter(), 0, "cleared by the shortcut");
        t.poke(COMPARE, 0);
        run_for(&t, 100);
        assert_eq!(t.peek(COMPARE), 1, "the next period is CC counts too");
    }

    #[test]
    fn the_prescaler_divides_and_capture_reads_the_counter() {
        let t = timer();
        // Reset prescaler 4: 1 MHz.
        t.poke(START, 1);
        run_for(&t, 16 * 10 + 7);
        t.poke(CAPTURE + 4, 1);
        assert_eq!(t.peek(CC + 4), 10);
        t.poke(CC + 8, 12);
        assert_eq!(t.next_event_tick(), Some(16 * 12));
        t.poke(STOP, 1);
        assert_eq!(t.next_event_tick(), None);
        run_for(&t, 1000);
        t.poke(CAPTURE, 1);
        assert_eq!(t.peek(CC), 10);
    }

    #[test]
    fn counter_mode_counts_tasks_and_the_stop_shortcut_stops() {
        let t = timer();
        t.poke(MODE, 1);
        t.poke(CC + 12, 3);
        t.poke(0x200, 1 << 11); // COMPARE3_STOP
        t.poke(0x304, 1 << 19);
        t.poke(START, 1);
        for _ in 0..3 {
            t.poke(COUNT, 1);
        }
        assert_eq!(t.peek(COMPARE + 12), 1);
        assert!(t.shared().common().irq());
        t.poke(COUNT, 1);
        assert_eq!(t.peripheral().counter(), 3, "stopped by the shortcut");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = timer();
        a.poke(PRESCALER, 2);
        a.poke(CC + 4, 77);
        a.poke(0x304, 1 << 17);
        a.poke(START, 1);
        run_for(&a, 123);
        let b = timer();
        periph::round_trip(&a, &b);
        assert_eq!(a.next_event_tick(), b.next_event_tick());
    }
