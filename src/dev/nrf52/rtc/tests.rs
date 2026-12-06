    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn rtc() -> Block<Rtc> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn compare_fires_on_the_prescaled_count() {
        let r = rtc();
        r.poke(PRESCALER, 327);
        r.poke(CC + 4, 10);
        r.poke(0x304, 1 << 17);
        r.poke(START, 1);
        assert_eq!(r.next_event_tick(), Some(3280));
        run_for(&r, 3279);
        assert_eq!(r.peek(COUNTER), 9);
        assert_eq!(r.peek(COMPARE + 4), 0);
        run_for(&r, 1);
        assert_eq!(r.peek(COMPARE + 4), 1);
        assert!(r.shared().common().irq());
        assert_eq!(r.peek(TICK), 0, "TICK is not generated unless enabled");
    }

    #[test]
    fn tick_and_overflow() {
        let r = rtc();
        r.poke(EVTENSET, 1);
        r.poke(START, 1);
        r.poke(TRIGOVRFLW, 1);
        run_for(&r, 15);
        assert_eq!(r.peek(TICK), 1);
        assert_eq!(r.peek(OVRFLW), 0);
        run_for(&r, 1);
        assert_eq!(r.peek(OVRFLW), 1);
        assert_eq!(r.peek(COUNTER), 0);
        r.poke(STOP, 1);
        run_for(&r, 100);
        assert_eq!(r.peek(COUNTER), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = rtc();
        a.poke(PRESCALER, 3);
        a.poke(CC + 8, 99);
        a.poke(EVTENSET, 1 << 18);
        a.poke(START, 1);
        run_for(&a, 17);
        let b = rtc();
        periph::round_trip(&a, &b);
        assert_eq!(a.next_event_tick(), b.next_event_tick());
    }
