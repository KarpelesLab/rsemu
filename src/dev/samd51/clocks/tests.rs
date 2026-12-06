    use super::*;
    use crate::core::device::Device;

    fn clocks() -> Block<Clocks> {
        build(&Props::new().with("xosc0", 12_000_000u64)).unwrap()
    }

    fn win(c: &Block<Clocks>, name: &str, offset: u32, value: u32) {
        let region = c.region(name).unwrap();
        crate::dev::samd51::periph::region_poke(&region, offset, value);
    }

    fn win_peek(c: &Block<Clocks>, name: &str, offset: u32) -> u32 {
        let region = c.region(name).unwrap();
        crate::dev::samd51::periph::region_peek(&region, offset)
    }

    fn hz(r: Rational) -> u64 {
        assert_eq!(r.den(), 1, "{r:?} is a whole number of hertz");
        r.num()
    }

    #[test]
    fn out_of_reset_the_cpu_runs_on_the_dfll_at_48_mhz() {
        let c = clocks();
        let r = c.peripheral().rates();
        assert_eq!(hz(r.cpu), 48_000_000);
        assert_eq!(hz(r.generator[0]), 48_000_000);
        assert_eq!(win_peek(&c, "oscctrl", 0x10) & DFLLRDY, DFLLRDY);
        assert_eq!(win_peek(&c, "gclk", 0x20), 0x106);
        assert_eq!(win_peek(&c, "mclk", 0x00) >> 24, 1, "CKRDY");
    }

    #[test]
    fn dpll0_from_xosc32k_at_120_mhz_then_the_cpu_switches_to_it() {
        let c = clocks();
        // XOSC32K on, then DPLL0 = 32768 × (3661 + 1 + 0) ≈ 119.99 MHz.
        win(&c, "osc32kctrl", 0x14, ENABLE | 1 << 2 | 1 << 3);
        assert_eq!(win_peek(&c, "osc32kctrl", 0x0c) & 1, 1);
        win(&c, "oscctrl", 0x30 + 0x04, 3661);
        win(&c, "oscctrl", 0x30 + 0x08, 1 << 5);
        win(&c, "oscctrl", 0x30, ENABLE);
        assert_eq!(win_peek(&c, "oscctrl", 0x30 + 0x10), 3, "LOCK | CLKRDY");
        assert_eq!(hz(c.peripheral().rates().dpll[0]), 32_768 * 3662);
        win(&c, "gclk", 0x20, GENEN | SRC_DPLL0);
        assert_eq!(hz(c.peripheral().rates().cpu), 32_768 * 3662);
        // CPUDIV = 2.
        c.shared().run(|p, ctx| p.window_write(ctx, WIN_MCLK, 0x04, 2 << 8, 0xff00));
        assert_eq!(hz(c.peripheral().rates().cpu), 32_768 * 3662 / 2);
    }

    #[test]
    fn dpll_from_a_divided_xosc_and_a_fraction() {
        let c = clocks();
        win(&c, "oscctrl", 0x14, ENABLE);
        // REFCLK = XOSC0, DIV = 2: 12 MHz / 6 = 2 MHz; × (59 + 1 + 16/32).
        win(&c, "oscctrl", 0x30 + 0x08, 2 << 5 | 2 << 16);
        win(&c, "oscctrl", 0x30 + 0x04, 59 | 16 << 16);
        win(&c, "oscctrl", 0x30, ENABLE);
        assert_eq!(hz(c.peripheral().rates().dpll[0]), 121_000_000);
    }

    #[test]
    fn a_generator_divides_and_a_channel_follows_it() {
        let c = clocks();
        // Generator 2: DFLL / 48 = 1 MHz; channel 9 (TC0/TC1) on it.
        win(&c, "gclk", 0x28, GENEN | SRC_DFLL | 48 << 16);
        win(&c, "gclk", 0x80 + 9 * 4, CHEN | 2);
        let r = c.peripheral().rates();
        assert_eq!(hz(r.pch[9]), 1_000_000);
        // DIVSEL: 2^(DIV+1).
        win(&c, "gclk", 0x28, GENEN | SRC_DFLL | DIVSEL | 3 << 16);
        assert_eq!(hz(c.peripheral().rates().pch[9]), 3_000_000);
        // A locked channel keeps its generator, too.
        win(&c, "gclk", 0x80 + 9 * 4, CHEN | WRTLOCK | 2);
        win(&c, "gclk", 0x28, 0);
        assert_eq!(hz(c.peripheral().rates().pch[9]), 3_000_000);
    }

    #[test]
    fn closed_loop_dfll_multiplies_its_reference_channel() {
        let c = clocks();
        // Generator 3 on OSCULP32K, channel 0 on it, DFLL closed loop ×1465.
        win(&c, "gclk", 0x2c, GENEN | SRC_OSCULP32K);
        win(&c, "gclk", 0x80, CHEN | 3);
        win(&c, "oscctrl", 0x28, 1465);
        win(&c, "oscctrl", 0x20, DFLL_MODE);
        assert_eq!(hz(c.peripheral().rates().dfll), 32_768 * 1465);
        assert_eq!(win_peek(&c, "oscctrl", 0x10) & DFLLLCKC, DFLLLCKC);
        // USB clock recovery locks to the start of frame: 48 MHz.
        win(&c, "oscctrl", 0x20, DFLL_MODE | DFLL_USBCRM);
        assert_eq!(hz(c.peripheral().rates().dfll), 48_000_000);
    }

    #[test]
    fn a_ready_flag_raises_its_interrupt_line() {
        let c = clocks();
        win(&c, "oscctrl", 0x08, XOSCRDY0);
        win(&c, "oscctrl", 0x14, ENABLE);
        assert_eq!(c.irq(), 1 << 1, "xosc0");
        win(&c, "oscctrl", 0x0c, XOSCRDY0);
        assert_eq!(c.irq(), 0);
    }

    #[test]
    fn a_generator_loop_is_stopped_not_followed_forever() {
        let c = clocks();
        // Generator 1 from DPLL0, DPLL0 referenced to channel 1 on generator 1.
        win(&c, "gclk", 0x80 + 4, CHEN | 1);
        win(&c, "oscctrl", 0x30, ENABLE);
        win(&c, "gclk", 0x24, GENEN | SRC_DPLL0);
        assert!(c.peripheral().rates().generator[1].is_zero());
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = clocks();
        win(&a, "gclk", 0x28, GENEN | SRC_DFLL | 48 << 16);
        win(&a, "oscctrl", 0x14, ENABLE);
        let b = clocks();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().rates(), a.peripheral().rates());
    }
