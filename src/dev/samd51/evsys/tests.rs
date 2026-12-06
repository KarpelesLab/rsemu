    use super::*;

    fn generator(e: &Block<Evsys>, g: u32, high: bool) {
        e.shared().input(|p, ctx| p.set_input(ctx, g, Level::from_bool(high)));
    }

    #[test]
    fn a_software_event_sets_evd() {
        let e = build(&Props::new()).unwrap();
        assert_eq!(e.peek(0x20), 0x8000);
        assert_eq!(e.peek(0x20 + 8 * 12), 0, "channel 12 is asynchronous only");
        e.poke(0x20 + 8 * 5, 0x8000 | 1 << 8 | 0x12); // channel 5: resync path
        e.poke_n(0x20 + 8 * 5 + 5, 1, EVD);
        e.poke(0x04, 1 << 5);
        assert_eq!(e.peek_n(0x20 + 8 * 5 + 6, 1), EVD);
        assert_eq!(e.irq(), 1 << 4, "channel 5 is on `other`");
        e.poke(0x04, 1 << 5);
        assert_eq!(e.peek_n(0x20 + 8 * 5 + 6, 1), EVD, "users are always ready: no overrun");
        assert_eq!(e.peek_n(0x10, 2) & 0x3f, 5, "INTPEND names it");
        e.poke_n(0x10, 2, 5 | 3 << 8);
        assert_eq!(e.irq(), 0);
    }

    #[test]
    fn the_asynchronous_path_has_no_flag() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x20, 0x8000 | PATH_ASYNC << 8);
        e.poke(0x04, 1);
        assert_eq!(e.peek_n(0x26, 1), 0);
        assert_eq!(e.peek_n(0x27, 1), 0, "RDYUSR reads zero asynchronously");
    }

    #[test]
    fn edges_are_detected_as_edgsel_says() {
        let e = build(&Props::new()).unwrap();
        // Channel 0 on generator 0x49 (TC0_OVF), falling edges only.
        e.poke(0x20, 0x8000 | 2 << 10 | 0x49);
        generator(&e, 0x49, true);
        assert_eq!(e.peek_n(0x26, 1), 0);
        generator(&e, 0x49, false);
        assert_eq!(e.peek_n(0x26, 1), EVD);
        // A re-announced level that has not moved detects nothing.
        e.poke_n(0x26, 1, EVD);
        generator(&e, 0x49, false);
        assert_eq!(e.peek_n(0x26, 1), 0);
    }

    #[test]
    fn an_asynchronous_user_follows_the_level() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x120 + 4 * 44, 14); // TC0 EVU on channel 13
        e.poke(0x20 + 8 * 13, 0x12); // EIC_EXTINT0
        generator(&e, 0x12, true);
        assert!(e.peripheral().state.lock().user_level(44));
        generator(&e, 0x12, false);
        assert!(!e.peripheral().state.lock().user_level(44));
    }

    #[test]
    fn a_debug_read_has_no_side_effect() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x04, 1);
        assert_eq!(e.debug_peek_n(0x10, 2), e.peek_n(0x10, 2));
        assert_eq!(e.peek_n(0x26, 1), EVD);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x120 + 4 * 66, 7);
        a.poke(0x28, 0x8000 | 0x20);
        generator(&a, 0x20, true);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x120 + 4 * 66), 7);
        assert_eq!(b.peripheral().state.lock().gens, 1 << 0x20);
    }
