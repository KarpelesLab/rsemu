    use super::*;

    fn port() -> Block<Port> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn an_output_pin_follows_out_and_in_reads_it_once_enabled() {
        let p = port();
        p.poke(0x08, 1 << 5); // DIRSET
        p.poke(0x18, 1 << 5); // OUTSET
        assert!(p.peripheral().pad(0, 5));
        assert_eq!(p.peek(0x20) & 1 << 5, 0, "INEN is off");
        p.poke_n(0x45, 1, u32::from(INEN));
        assert_eq!(p.peek(0x20) & 1 << 5, 1 << 5);
        p.poke(0x1c, 1 << 5); // OUTTGL
        assert!(!p.peripheral().pad(0, 5));
        // Group B is 0x80 on.
        p.poke(0x88, 1);
        p.poke(0x98, 1);
        assert!(p.peripheral().pad(1, 0));
    }

    #[test]
    fn a_pull_holds_a_floating_input_and_an_outside_driver_wins() {
        let p = port();
        p.poke_n(0x43, 1, u32::from(INEN | PULLEN));
        p.poke(0x18, 1 << 3);
        assert_eq!(p.peek(0x20) & 1 << 3, 1 << 3, "pulled up");
        p.poke(0x14, 1 << 3);
        assert_eq!(p.peek(0x20) & 1 << 3, 0, "pulled down");
        p.shared().run(|port, ctx| port.set_input(ctx, 3, Level::High));
        assert_eq!(p.peek(0x20) & 1 << 3, 1 << 3);
    }

    #[test]
    fn wrconfig_sets_the_pins_it_masks() {
        let p = port();
        // Pins 16 and 17 (HWSEL): PMUXEN | INEN, function D.
        p.poke(0x28, 1 << 31 | 1 << 30 | 1 << 28 | 3 << 24 | u32::from(PMUXEN | INEN) << 16 | 3);
        assert_eq!(p.peek_n(0x50, 2), u32::from(PMUXEN | INEN) * 0x101);
        assert_eq!(p.peek_n(0x38, 1), 0x33);
        assert_eq!(p.peek(0x28), 0, "write-only");
    }

    #[test]
    fn a_pin_on_function_a_feeds_its_extint_line() {
        let p = port();
        // PA20 as EXTINT4, input, driven high from outside.
        p.poke_n(0x54, 1, u32::from(PMUXEN | INEN));
        p.shared().run(|port, ctx| port.set_input(ctx, 20, Level::High));
        let (_, extint, nmi, _) = p.peripheral().state.lock().lines(2);
        assert_eq!(extint, 1 << 4);
        assert!(!nmi);
        // PA08 is the NMI.
        p.poke_n(0x48, 1, u32::from(PMUXEN | INEN));
        p.shared().run(|port, ctx| port.set_input(ctx, 8, Level::High));
        assert!(p.peripheral().state.lock().lines(2).2);
    }

    #[test]
    fn a_peripheral_function_drives_its_pin() {
        let p = port();
        let line = p.peripheral().input("fnf_pa8").unwrap();
        assert_eq!(p.peripheral().input("fnf_pa08"), None);
        p.shared().run(|port, ctx| port.set_input(ctx, line, Level::High));
        assert!(!p.peripheral().pad(0, 8), "not multiplexed yet");
        p.poke_n(0x34, 1, 5); // PMUX4: PA08 on function F
        p.poke_n(0x48, 1, u32::from(PMUXEN));
        assert!(p.peripheral().pad(0, 8));
        p.poke_n(0x34, 1, 6); // function G instead
        assert!(!p.peripheral().pad(0, 8));
    }

    #[test]
    fn events_act_on_the_pins_evctrl_names() {
        let p = port();
        p.poke(0x08, 1 << 7 | 1 << 9);
        // EV0 toggles PA07; EV1 copies its level to PA09.
        p.poke(0x2c, (0x80 | 3 << 5 | 7) | (0x80 | 9) << 8);
        let ev = |k: u32, high| p.shared().run(|port, ctx| port.set_input(ctx, EV_INPUT + k, Level::from_bool(high)));
        ev(0, true);
        ev(0, false);
        assert!(p.peripheral().pad(0, 7));
        ev(0, true);
        assert!(!p.peripheral().pad(0, 7));
        ev(1, true);
        assert!(p.peripheral().pad(0, 9));
        ev(1, false);
        assert!(!p.peripheral().pad(0, 9));
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = port();
        a.poke(0x08, 0xff);
        a.poke(0x10, 0x5a);
        a.poke_n(0x31, 1, 0x21);
        let b = port();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x10), 0x5a);
        assert_eq!(b.peek_n(0x31, 1), 0x21);
    }
