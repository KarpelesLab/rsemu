    use alloc::sync::Arc;

    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn wdt() -> Block<Wdt> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn reloads_need_every_enabled_request() {
        let w = wdt();
        w.poke(CRV, 99);
        w.poke(RREN, 0b101);
        w.poke(START, 1);
        w.poke(CRV, 5);
        assert_eq!(w.peek(CRV), 99, "locked once running");
        run_for(&w, 90);
        w.poke(RR, RELOAD);
        assert_eq!(w.peek(REQSTATUS), 0b100);
        w.poke(RR + 8, 0x1234);
        assert_eq!(w.peek(REQSTATUS), 0b100, "only the magic reloads");
        w.poke(RR + 8, RELOAD);
        assert_eq!(w.peek(REQSTATUS), 0b101, "reloaded, and owed again");
        assert_eq!(w.next_event_tick(), Some(90 + 100));
        run_for(&w, 100);
        assert_eq!(w.peek(TIMEOUT), 1);
        assert_eq!(w.next_event_tick(), Some(192));
        run_for(&w, 2);
        assert!(w.peripheral().state.lock().resetting);
    }

    #[test]
    fn the_reset_line_rises_at_the_timeout_and_falls_with_the_reset() {
        use crate::core::device::ResetKind;
        use crate::core::wire::{Wire, WireIdAllocator, WireSource};

        let w = wdt();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let wire = Wire::builder().source(id).build_shared();
        w.connect("reset", WireSource::new(Arc::clone(&wire), id)).unwrap();
        w.poke(CRV, 15);
        w.poke(START, 1);
        run_for(&w, 16 + RESET_DELAY);
        assert!(wire.resolve_net().is_high());
        w.reset(ResetKind::Warm);
        assert!(!wire.resolve_net().is_high());
        assert_eq!(w.peek(RUNSTATUS), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = wdt();
        a.poke(CRV, 1000);
        a.poke(START, 1);
        run_for(&a, 10);
        let b = wdt();
        periph::round_trip(&a, &b);
        assert_eq!(b.next_event_tick(), Some(1001));
    }
