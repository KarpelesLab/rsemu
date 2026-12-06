    use super::*;
    use crate::core::device::Device;

    fn wdt() -> Block<Wdt> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn normal_mode_warns_then_resets_unless_cleared() {
        let w = wdt();
        // PER = 1 (16 cycles), EWOFFSET = 0 (8 cycles).
        w.poke_n(0x01, 1, 0x01);
        w.poke_n(0x02, 1, 0x00);
        w.poke_n(0x05, 1, EW);
        w.poke_n(0x00, 1, ENABLE);
        periph::run_for(&w, 8 * TICKS_PER_CYCLE);
        assert_eq!(w.irq(), 1, "the early warning");
        w.poke_n(0x0c, 1, KEY);
        periph::run_for(&w, 16 * TICKS_PER_CYCLE - 1);
        assert!(!w.peripheral().fired(), "cleared in time");
        periph::run_for(&w, 1);
        assert!(w.peripheral().fired());
    }

    #[test]
    fn a_wrong_key_resets_at_once() {
        let w = wdt();
        w.poke_n(0x00, 1, ENABLE);
        w.poke_n(0x0c, 1, 0x5a);
        assert!(w.peripheral().fired());
        w.reset(ResetKind::Warm);
        assert!(!w.peripheral().fired());
        assert_eq!(w.peek_n(0, 1), 0, "disabled after the reset");
    }

    #[test]
    fn a_clear_in_the_closed_window_resets() {
        let w = wdt();
        // WINDOW = 0 (8 cycles closed), PER = 0 (8 open).
        w.poke_n(0x01, 1, 0x00);
        w.poke_n(0x00, 1, ENABLE | WEN);
        periph::run_for(&w, 4 * TICKS_PER_CYCLE);
        w.poke_n(0x0c, 1, KEY);
        assert!(w.peripheral().fired());
    }

    #[test]
    fn configuration_is_enable_protected_and_alwayson_sticks() {
        let w = wdt();
        w.poke_n(0x00, 1, ENABLE | ALWAYSON);
        w.poke_n(0x01, 1, 0x00);
        assert_eq!(w.peek_n(0x01, 1), 0xbb);
        w.poke_n(0x00, 1, 0);
        assert_eq!(w.peek_n(0x00, 1), ENABLE | ALWAYSON);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = wdt();
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, 100);
        let b = wdt();
        periph::round_trip(&a, &b);
        assert_eq!(b.current_tick(), a.current_tick());
    }
