    use super::*;
    use crate::core::device::Device;

    fn ac() -> Block<Ac> {
        build(&Props::new()).unwrap()
    }

    /// COMPCTRL for AIN`pos` against `neg`'s mux code, with `extra`.
    fn compctrl(pos: u32, neg: u32, extra: u32) -> u32 {
        3 << 16 | pos << 12 | neg << 8 | extra
    }

    #[test]
    fn continuous_mode_follows_its_inputs_after_start_up() {
        let a = ac();
        a.peripheral().set_millivolts(0, 1500);
        a.poke_n(0x05, 1, COMP[0]);
        // AIN0 against the bandgap (1.1 V), interrupt on a toggle.
        a.poke(0x10, compctrl(0, 6, C_ENABLE));
        a.poke_n(0x00, 1, ENABLE);
        assert_eq!(a.peek_n(0x08, 1), 0, "not ready during start-up");
        periph::run_for(&a, u64::from(STARTUP));
        assert_eq!(a.peek_n(0x08, 1), 0);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x08, 1), 1, "READY0 with the first sample");
        assert_eq!(a.peek_n(0x07, 1), 1, "1.5 V above 1.1 V");
        assert_eq!(a.peek_n(0x06, 1), COMP[0], "a toggle from zero");
        a.poke_n(0x06, 1, COMP[0]);
        a.peripheral().set_millivolts(0, 900);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 0);
        assert_eq!(a.peek_n(0x06, 1), COMP[0]);
        assert_eq!(a.peripheral().irq(), 1);
    }

    #[test]
    fn a_five_sample_filter_waits_for_a_majority() {
        let a = ac();
        a.peripheral().set_millivolts(0, 2000);
        a.poke(0x10, compctrl(0, 4, C_ENABLE | 2 << 24));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, u64::from(STARTUP) + 4);
        assert_eq!(a.peek_n(0x08, 1), 0, "the fifth sample is the first output");
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 1);
        a.peripheral().set_millivolts(0, 0);
        periph::run_for(&a, 2);
        assert_eq!(a.peek_n(0x07, 1), 1, "two of five");
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "three of five");
    }

    #[test]
    fn single_shot_compares_once_per_start_and_flags_eoc() {
        let a = ac();
        a.peripheral().set_millivolts(2, 500);
        a.poke_n(0x0c, 1, 31);
        a.poke_n(0x05, 1, COMP[0]);
        // AIN2 against VSCALE = 3300 × 32/64 = 1650 mV, EOC.
        a.poke(0x10, compctrl(2, 5, C_ENABLE | C_SINGLE | INTSEL_EOC << 3));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, 10);
        assert_eq!(a.peek_n(0x08, 1), 0, "idle until started");
        a.poke_n(0x01, 1, 1);
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x08, 1), 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "0.5 V under 1.65 V");
        assert_eq!(a.peek_n(0x06, 1), COMP[0], "end of comparison");
        a.peripheral().set_millivolts(2, 3000);
        periph::run_for(&a, 10);
        assert_eq!(a.peek_n(0x07, 1), 0, "no new comparison without a start");
        a.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "COMPEI0 is clear: the event is ignored");
    }

    #[test]
    fn the_window_reports_inside_and_drives_its_event() {
        let a = ac();
        a.peripheral().set_millivolts(0, 1000);
        a.poke_n(0x0c, 1, 31); // 1650 mV upper
        a.poke_n(0x0d, 1, 15); // 825 mV lower
        a.poke(0x10, compctrl(0, 5, C_ENABLE));
        a.poke(0x14, compctrl(0, 5, C_ENABLE));
        a.poke_n(0x02, 2, WINEO0);
        a.poke_n(0x05, 1, WIN0);
        a.poke_n(0x0a, 1, WEN0 | 3 << 1);
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x07, 1) >> 4, WSTATE_INSIDE);
        a.peripheral().set_millivolts(0, 2000);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1) >> 4, WSTATE_ABOVE);
        assert_eq!(a.peek_n(0x06, 1) & WIN0, WIN0, "left the window");
    }

    #[test]
    fn swap_inverts_and_hysteresis_holds_near_the_threshold() {
        let a = ac();
        a.peripheral().set_millivolts(0, 1110);
        // HYST 50 mV: ±25 mV around the bandgap.
        a.poke(0x10, compctrl(0, 6, C_ENABLE | C_HYSTEN | 1 << 20));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "10 mV above is inside the band");
        a.peripheral().set_millivolts(0, 1130);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 1);
        a.peripheral().set_millivolts(0, 1090);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 1, "10 mV below still holds");
        let b = ac();
        b.peripheral().set_millivolts(0, 1500);
        b.poke(0x10, compctrl(0, 6, C_ENABLE | C_SWAP));
        b.poke_n(0x00, 1, ENABLE);
        periph::run_for(&b, u64::from(STARTUP) + 1);
        assert_eq!(b.peek_n(0x07, 1), 1, "swapped and inverted: the same answer");
    }

    #[test]
    fn an_enabled_comparator_locks_its_control() {
        let a = ac();
        a.poke(0x10, compctrl(0, 6, C_ENABLE));
        a.poke(0x10, compctrl(1, 4, C_ENABLE));
        assert_eq!(a.peek(0x10) >> 12 & 7, 0);
        a.poke(0x10, 0);
        a.poke(0x10, compctrl(1, 4, 0));
        assert_eq!(a.peek(0x10) >> 12 & 7, 1);
    }

    #[test]
    fn reads_have_no_side_effects_and_a_snapshot_round_trips() {
        let a = ac();
        a.peripheral().set_millivolts(1, 700);
        a.poke(0x10, compctrl(1, 6, C_ENABLE | 1 << 24));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, 2);
        for off in (0..0x28).step_by(4) {
            let _ = a.peek(off);
        }
        let b = ac();
        periph::round_trip(&a, &b);
        periph::run_for(&b, 10);
        assert_eq!(b.peek_n(0x08, 1), 1);
        assert_eq!(b.peek_n(0x07, 1), 0, "0.7 V under the bandgap");
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x24) & 0xffff, 0x0101);
    }
