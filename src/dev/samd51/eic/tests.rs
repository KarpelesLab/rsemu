    use super::*;

    fn eic() -> Block<Eic> {
        build(&Props::new()).unwrap()
    }

    fn pin(e: &Block<Eic>, line: u32, high: bool) {
        e.shared().run(|p, ctx| p.set_input(ctx, line, Level::from_bool(high)));
    }

    #[test]
    fn event_outputs_pulse_on_edges_and_follow_levels() {
        let e = eic();
        // EXTINT2 rising, EXTINT3 high level; both event outputs on.
        e.poke(0x1c, SENSE_RISE << 8 | SENSE_HIGH << 12);
        e.poke(0x08, 1 << 2 | 1 << 3);
        e.poke_n(0x00, 1, ENABLE);
        let drives = e.shared().run(|p, ctx| {
            p.set_input(ctx, 2, Level::High);
            p.set_input(ctx, 3, Level::High);
            alloc::format!("{ctx:?}")
        });
        assert!(drives.contains("(3, High), (3, Low)"), "a pulse on ev-extint2: {drives}");
        assert_eq!(e.peripheral().state.lock().event_levels(), 1 << 3);
    }

    #[test]
    fn a_rising_edge_sets_the_flag_and_raises_the_lines_interrupt() {
        let e = eic();
        // EXTINT4 rising (CONFIG0 bits 18:16), enabled.
        e.poke(0x1c, SENSE_RISE << 16);
        e.poke(0x10, 1 << 4);
        e.poke_n(0x00, 1, ENABLE);
        e.poke(0x1c, 0);
        assert_eq!(e.peek(0x1c), SENSE_RISE << 16, "CONFIG is enable-protected");
        pin(&e, 4, true);
        assert_eq!(e.peek(0x14), 1 << 4);
        assert_eq!(e.irq(), 1 << 4);
        e.poke(0x14, 1 << 4);
        assert_eq!(e.irq(), 0, "cleared, and the level alone does not set it");
        pin(&e, 4, false);
        assert_eq!(e.peek(0x14), 0);
    }

    #[test]
    fn a_level_sense_sets_the_flag_again_while_the_level_holds() {
        let e = eic();
        // EXTINT9 low (CONFIG1 bits 6:4).
        e.poke(0x20, SENSE_LOW << 4);
        e.poke_n(0x00, 1, ENABLE);
        assert_eq!(e.peek(0x14), 1 << 9, "the pin is low already");
        e.poke(0x14, 1 << 9);
        assert_eq!(e.peek(0x14), 1 << 9, "and still is");
        pin(&e, 9, true);
        e.poke(0x14, 1 << 9);
        assert_eq!(e.peek(0x14), 0);
    }

    #[test]
    fn the_nmi_needs_only_its_sense() {
        let e = eic();
        e.poke_n(0x01, 1, SENSE_FALL);
        pin(&e, NMI_INPUT, true);
        pin(&e, NMI_INPUT, false);
        assert_eq!(e.peek_n(0x02, 2), 1);
        e.poke_n(0x02, 2, 1);
        assert_eq!(e.peek_n(0x02, 2), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = eic();
        a.poke(0x1c, 0x0001_2345);
        a.poke_n(0x00, 1, ENABLE);
        pin(&a, 3, true);
        let b = eic();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x38), 1 << 3);
    }
