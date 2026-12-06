    use super::*;
    use crate::core::clock::ClockForest;
    use crate::core::props::Value;
    use crate::dev::rp2::clksrc::testing::watch_irq;
    use crate::dev::rp2::pll::Pll;
    use crate::dev::rp2::pll::tests::sdk_pll_init;
    use crate::dev::rp2::rosc::Rosc;
    use crate::dev::rp2::rosc::tests::boot_rom_speed_up;
    use crate::dev::rp2::xosc::Xosc;
    use crate::dev::rp2::xosc::tests::{boot_rom_xosc_enable, sdk_xosc_init};

    const MHZ: u64 = 1_000_000;

    fn ctrl(clock: Clock) -> u64 {
        u64::from(clock.0) * 12
    }
    fn div(clock: Clock) -> u64 {
        ctrl(clock) + 4
    }
    fn selected(clock: Clock) -> u64 {
        ctrl(clock) + 8
    }

    fn read(dev: &Clocks, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Clocks, offset: u64, value: u32, op: AliasOp) {
        dev.regs
            .write_reg(offset, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    /// The SDK's `hw_write_masked`: an XOR-alias write of the difference.
    fn write_masked(dev: &Clocks, offset: u64, values: u32, mask: u32) {
        let old = read(dev, offset);
        write(dev, offset, (old ^ values) & mask, AliasOp::Xor);
    }

    fn hz(dev: &Clocks, clock: Clock) -> Rational {
        dev.rates().hz(clock)
    }

    /// The whole clock subsystem of an RP2350 on a 12 MHz crystal.
    struct Board {
        xosc: Xosc,
        rosc: Rosc,
        pll_sys: Pll,
        pll_usb: Pll,
        clocks: Clocks,
        control: Arc<ClockControl>,
        /// The domain of each generator, in generator order.
        domains: Vec<DomainId>,
    }

    fn board() -> Board {
        let mut props = Props::new();
        for generator in &GENERATORS {
            props.insert(generator.property, Value::from("x"));
        }
        let clocks = Clocks::new(&props).expect("every output named");
        assert_eq!(clocks.regs.named.len(), Clock::COUNT);
        let (xosc, rosc) = (Xosc::default(), Rosc::default());
        let (pll_sys, pll_usb) = (Pll::default(), Pll::default());
        clocks.connect_sources(
            Some(xosc.source()),
            Some(rosc.source()),
            Some(pll_sys.source()),
            Some(pll_usb.source()),
        );
        // What `bind` fills in on a real board: a domain per named output,
        // each declared against the crystal.
        let mut forest = ClockForest::new();
        let xtal = forest
            .add_oscillator("xtal", Rational::integer(12 * MHZ))
            .expect("a crystal");
        let domains: Vec<DomainId> = GENERATORS
            .iter()
            .map(|g| forest.add_domain(g.property, xtal, 1, 1).expect("a domain"))
            .collect();
        *clocks.regs.domains.lock() = domains
            .iter()
            .enumerate()
            .map(|(index, domain)| (Clock(index as u16), *domain))
            .collect();
        let control = Arc::new(ClockControl::new());
        Device::attach_clock_control(&clocks, Arc::clone(&control));
        Board {
            xosc,
            rosc,
            pll_sys,
            pll_usb,
            clocks,
            control,
            domains,
        }
    }

    impl Board {
        /// The ratio last asked for `clock`'s domain in the pending batch.
        fn asked(&self, clock: Clock) -> Option<Rational> {
            let domain = self.domains[usize::from(clock.0)];
            self.control
                .take()
                .iter()
                .find(|request| request.domain == domain)
                .map(|request| request.ratio())
        }
    }

    /// pico-sdk's `clock_configure_undivided`, register for register, with
    /// every wait loop's condition asserted. `hardware_clocks/clocks.c`.
    fn sdk_clock_configure_undivided(dev: &Clocks, clock: Clock, src: u32, auxsrc: u32) {
        let new_div = 1 << 16;
        if new_div > read(dev, div(clock)) {
            write(dev, div(clock), new_div, AliasOp::Write);
        }
        let glitchless = clock == Clock::SYS || clock == Clock::REF;
        if glitchless && src == 1 {
            write(dev, ctrl(clock), 3, AliasOp::Clear);
            assert_ne!(read(dev, selected(clock)) & 1, 0, "away from aux");
        } else {
            write(dev, ctrl(clock), CTRL_ENABLE, AliasOp::Clear);
        }
        write_masked(dev, ctrl(clock), auxsrc << 5, 0xe0);
        if glitchless {
            write_masked(dev, ctrl(clock), src, 3);
            assert_ne!(
                read(dev, selected(clock)) & (1 << src),
                0,
                "`clock_configure` spins on SELECTED"
            );
        }
        write(dev, ctrl(clock), CTRL_ENABLE, AliasOp::Set);
        write(dev, div(clock), new_div, AliasOp::Write);
    }

    #[test]
    fn power_on_runs_everything_from_the_ring_oscillator() {
        let b = board();
        assert_eq!(read(&b.clocks, ctrl(Clock::SYS)), 0x41);
        assert_eq!(read(&b.clocks, selected(Clock::SYS)), 2);
        assert_eq!(read(&b.clocks, selected(Clock::REF)), 1);
        assert_eq!(read(&b.clocks, selected(Clock::PERI)), 1);
        assert_eq!(read(&b.clocks, div(Clock::USB)), 0x1_0000);
        assert_eq!(read(&b.clocks, WAKE_EN1), 0x7fff_ffff);
        assert_eq!(read(&b.clocks, ENABLED0), 0xffff_ffff);
        assert_eq!(read(&b.clocks, RESUS_CTRL), 0xff);
        assert_eq!(read(&b.clocks, FC0_MAX_KHZ), 0x01ff_ffff);
        assert_eq!(hz(&b.clocks, Clock::REF), Rational::integer(11 * MHZ));
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(11 * MHZ));
        // Not enabled, so stopped — and nothing is asked of its domain.
        assert!(hz(&b.clocks, Clock::PERI).is_zero());
        let batch = b.control.take();
        assert_eq!(batch.len(), 2, "clk_ref and clk_sys, at attach");
        for request in batch {
            assert_eq!(request.ratio(), Rational::new(11, 12).unwrap());
        }
    }

    /// `dormant` is the DORMANT state and nothing less: the oscillator
    /// behind `clk_sys` asleep. Another oscillator asleep, or a source that
    /// was never started, stops no processor.
    #[test]
    fn dormant_is_high_only_while_a_sleeping_oscillator_has_taken_clk_sys() {
        use crate::core::device::Device;
        use crate::core::wire::{Level, WireId};
        use crate::dev::rp2::tickin::probe::watch;
        use crate::dev::rp2::xosc::WAKE_PIN;

        const XOSC_DORMANT: u64 = 0x08;
        const COMA: u32 = 0x636f_6d61;
        let b = board();
        let c = &b.clocks;
        let (_wire, dormant) = watch(c, DORMANT_PIN);
        let coma = |dev: &dyn Device| {
            let region = dev.region("").expect("registers");
            let crate::core::space::RegionKind::Io(ops) = region.kind() else {
                unreachable!("a register block");
            };
            ops.write(XOSC_DORMANT, &COMA.to_le_bytes(), MemAttrs::DEFAULT)
                .expect("a word write");
        };
        sdk_xosc_init(&b.xosc);

        assert!(!dormant.is_high(), "a crystal starting up beside the ROSC");

        // The crystal asleep under a chip running from the ring oscillator:
        // nothing stops.
        coma(&b.xosc);
        assert!(b.xosc.source().dormant());
        assert!(!dormant.is_high());
        let id = WireId::new(9);
        let wake = Device::sink(&b.xosc, WAKE_PIN, &[id]).expect("wake");
        wake.sink.set_level(id, wake.line, Level::High);
        wake.sink.set_level(id, wake.line, Level::Low);
        let now = Device::current_tick(&b.xosc);
        Device::advance_to(&b.xosc, now + 1_000_000);
        assert_eq!(b.xosc.source().rate(), Rational::integer(12 * MHZ));

        // pico_sleep's arrangement: clk_ref on the crystal, clk_sys on
        // clk_ref. Now the crystal going dormant is the chip going dormant.
        sdk_clock_configure_undivided(c, Clock::REF, 2, 0);
        sdk_clock_configure_undivided(c, Clock::SYS, 0, 0);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(12 * MHZ));
        assert!(!dormant.is_high());
        coma(&b.xosc);
        assert!(hz(c, Clock::SYS).is_zero());
        assert!(dormant.is_high());

        // Awake, but not until the crystal is stable again.
        wake.sink.set_level(id, wake.line, Level::High);
        assert!(dormant.is_high(), "restarting, not running");
        let now = Device::current_tick(&b.xosc);
        Device::advance_to(&b.xosc, now + 1_000_000);
        assert!(!dormant.is_high());
        assert_eq!(hz(c, Clock::SYS), Rational::integer(12 * MHZ));
    }

    /// The gates (§6.5.1, §6.5.2): `ENABLED` reads `WAKE_EN` while either
    /// processor is awake and `SLEEP_EN` while both sleep deeply, and a
    /// named block's domain is asked to stop exactly while a gate it needs
    /// is closed — or the chip is DORMANT, whatever the gates say.
    #[test]
    fn the_gates_follow_sleep_and_stop_what_they_close() {
        use crate::core::device::Device;
        use crate::core::wire::{Level, WireId};
        use crate::dev::rp2::xosc::WAKE_PIN;

        let b = board();
        let c = &b.clocks;
        let mut forest = ClockForest::new();
        let xtal = forest
            .add_oscillator("xtal", Rational::integer(12 * MHZ))
            .expect("a crystal");
        let timer = forest.add_domain("tick", xtal, 1, 12).expect("a tick");
        let pwm = forest.add_domain("pwm", xtal, 1, 1).expect("a pwm");
        let index = |name: &str| CONSUMERS.iter().position(|k| k.property == name).unwrap();
        *c.regs.gate_domains.lock() = vec![(index("gate-timer0"), timer), (index("gate-pwm"), pwm)];
        let pins: Vec<_> = (0..2u32)
            .map(|n| {
                let id = WireId::new(20 + u64::from(n));
                (id, Device::sink(c, SLEEP_PINS[n as usize], &[id]).expect("a sleep input"))
            })
            .collect();
        let sleep = |n: usize, high: bool| {
            let (id, pin) = &pins[n];
            pin.sink.set_level(*id, pin.line, Level::from_bool(high));
        };
        let gates = || b.control.take_gates();
        assert!(gates().is_empty(), "everything starts running");

        // pico-extras' sleep_goto_sleep_until: only POWMAN while asleep.
        write(c, SLEEP_EN0, 1 << 23, AliasOp::Write);
        write(c, SLEEP_EN1, 0, AliasOp::Write);
        assert!(gates().is_empty(), "nobody is asleep");
        assert_eq!(read(c, ENABLED1), EN_MASK[1]);
        sleep(1, true);
        assert!(gates().is_empty(), "one processor is not the chip");
        sleep(0, true);
        assert_eq!(read(c, ENABLED0), 1 << 23);
        assert_eq!(read(c, ENABLED1), 0);
        assert_eq!(gates(), vec![(timer, true), (pwm, true)]);
        sleep(0, false);
        assert_eq!(read(c, ENABLED1), EN_MASK[1]);
        assert_eq!(gates(), vec![(timer, false), (pwm, false)]);

        // sleep_goto_sleep_for: the timer and its tick stay on.
        write(c, SLEEP_EN1, EN1_REF_TICKS | EN1_SYS_TIMER0, AliasOp::Write);
        sleep(0, true);
        assert_eq!(gates(), vec![(pwm, true)]);
        sleep(0, false);
        assert_eq!(gates(), vec![(pwm, false)]);

        // A gate closed while awake stops its block awake.
        write(c, WAKE_EN0, EN0_SYS_PWM, AliasOp::Clear);
        assert_eq!(gates(), vec![(pwm, true)]);
        write(c, WAKE_EN0, EN0_SYS_PWM, AliasOp::Set);
        assert_eq!(gates(), vec![(pwm, false)]);

        // DORMANT stops everything, the timer included, and waking starts
        // it all again.
        const XOSC_DORMANT: u64 = 0x08;
        sdk_xosc_init(&b.xosc);
        sdk_clock_configure_undivided(c, Clock::REF, 2, 0);
        sdk_clock_configure_undivided(c, Clock::SYS, 0, 0);
        let _ = gates();
        let region = b.xosc.region("").expect("registers");
        let crate::core::space::RegionKind::Io(ops) = region.kind() else {
            unreachable!("a register block");
        };
        ops.write(XOSC_DORMANT, &0x636f_6d61u32.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
        assert_eq!(gates(), vec![(timer, true), (pwm, true)]);
        let id = WireId::new(9);
        let wake = Device::sink(&b.xosc, WAKE_PIN, &[id]).expect("wake");
        wake.sink.set_level(id, wake.line, Level::High);
        let now = Device::current_tick(&b.xosc);
        Device::advance_to(&b.xosc, now + 1_000_000);
        assert_eq!(gates(), vec![(timer, false), (pwm, false)]);
    }

    /// The A4 boot ROM's clock writes, then pico-sdk 2.2.0's
    /// `runtime_init_clocks` on a Pico 2, in order, asserting every wait
    /// loop's exit condition and the tree at each stage.
    #[test]
    fn the_boot_rom_and_the_sdk_bring_the_tree_to_150_mhz() {
        let b = board();
        let c = &b.clocks;
        let _ = b.control.take();

        // --- Boot ROM, NOTES-bootrom §1.3 steps 2 and 2b -------------------
        write(c, WAKE_EN0, 0xffff_ffff, AliasOp::Write);
        write(c, WAKE_EN1, 0xffff_ffff, AliasOp::Write);
        write(c, div(Clock::REF), 0x5404_0000, AliasOp::Write);
        assert_eq!(read(c, div(Clock::REF)), 0x0004_0000);
        boot_rom_speed_up(&b.rosc);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(44 * MHZ));
        assert_eq!(hz(c, Clock::REF), Rational::integer(11 * MHZ));
        assert_eq!(b.asked(Clock::SYS), Some(Rational::new(11, 3).unwrap()));

        // --- runtime_init_clocks -------------------------------------------
        write(c, RESUS_CTRL, 0, AliasOp::Write);
        sdk_xosc_init(&b.xosc);

        write(c, ctrl(Clock::SYS), 1, AliasOp::Clear);
        assert_eq!(read(c, selected(Clock::SYS)), 1, "spins until == 1");
        assert_eq!(hz(c, Clock::SYS), Rational::integer(11 * MHZ));
        write(c, ctrl(Clock::REF), 3, AliasOp::Clear);
        assert_eq!(read(c, selected(Clock::REF)), 1, "spins until == 1");

        // PLL_SYS: 12 MHz × 125 / 5 / 2. PLL_USB: 12 MHz × 100 / 5 / 5.
        sdk_pll_init(&b.pll_sys, 1, 125, 5, 2);
        sdk_pll_init(&b.pll_usb, 1, 100, 5, 5);

        sdk_clock_configure_undivided(c, Clock::REF, 2, 0);
        assert_eq!(read(c, selected(Clock::REF)), 4);
        assert_eq!(hz(c, Clock::REF), Rational::integer(12 * MHZ));

        sdk_clock_configure_undivided(c, Clock::SYS, 1, 0);
        assert_eq!(read(c, selected(Clock::SYS)), 2);
        sdk_clock_configure_undivided(c, Clock::USB, 0, 0);
        sdk_clock_configure_undivided(c, Clock::ADC, 0, 0);
        sdk_clock_configure_undivided(c, Clock::PERI, 0, 0);
        sdk_clock_configure_undivided(c, Clock::HSTX, 0, 0);

        for (clock, mhz) in [
            (Clock::REF, 12),
            (Clock::SYS, 150),
            (Clock::PERI, 150),
            (Clock::HSTX, 150),
            (Clock::USB, 48),
            (Clock::ADC, 48),
        ] {
            assert_eq!(hz(c, clock), Rational::integer(mhz * MHZ), "{clock:?}");
            // ENABLED follows ENABLE on the generators that have one.
            let has_enable = clock != Clock::REF && clock != Clock::SYS;
            assert_eq!(
                read(c, ctrl(clock)) & CTRL_ENABLED != 0,
                has_enable,
                "{clock:?}"
            );
        }
        // What the scheduler is left asked for: exact ratios of 12 MHz.
        let batch = b.control.take();
        let asked = |clock: Clock| {
            let domain = b.domains[usize::from(clock.0)];
            batch
                .iter()
                .find(|request| request.domain == domain)
                .map(|request| request.ratio())
        };
        assert_eq!(asked(Clock::REF), Some(Rational::ONE));
        assert_eq!(asked(Clock::SYS), Some(Rational::new(25, 2).unwrap()));
        assert_eq!(asked(Clock::PERI), Some(Rational::new(25, 2).unwrap()));
        assert_eq!(asked(Clock::HSTX), Some(Rational::new(25, 2).unwrap()));
        assert_eq!(asked(Clock::USB), Some(Rational::integer(4)));
        assert_eq!(asked(Clock::ADC), Some(Rational::integer(4)));
        assert_eq!(asked(Clock::GPOUT0), None, "never enabled");

        // --- frequency_count_khz(clk_sys) ----------------------------------
        assert_eq!(read(c, FC0_STATUS) & 0x100, 0, "spins while RUNNING");
        write(c, FC0_REF_KHZ, 12_000, AliasOp::Write);
        write(c, FC0_INTERVAL, 10, AliasOp::Write);
        write(c, FC0_MIN_KHZ, 0, AliasOp::Write);
        write(c, FC0_MAX_KHZ, 0xffff_ffff, AliasOp::Write);
        write(c, FC0_SRC, 0x09, AliasOp::Write);
        assert_ne!(read(c, FC0_STATUS) & FC0_STATUS_DONE, 0, "spins on DONE");
        assert_eq!(read(c, FC0_RESULT) >> 5, 150_000);
        assert_eq!(read(c, FC0_STATUS), FC0_STATUS_DONE | FC0_STATUS_PASS);
    }

    #[test]
    fn the_boot_rom_usb_path_runs_from_pll_usb() {
        // NOTES-bootrom §8: XOSC on, PLL_USB at 48 MHz, clk_sys and clk_ref
        // muxed to it with no SELECTED polling, CLK_REF_DIV = 2.
        let b = board();
        let c = &b.clocks;
        boot_rom_xosc_enable(&b.xosc);
        sdk_pll_init(&b.pll_usb, 1, 100, 5, 5);
        write(c, ctrl(Clock::SYS), (1 << 5) | 1, AliasOp::Write);
        write(c, ctrl(Clock::REF), 1, AliasOp::Write);
        write(c, div(Clock::REF), 2 << 16, AliasOp::Write);
        write(c, ctrl(Clock::PERI), CTRL_ENABLE, AliasOp::Write);
        write(c, ctrl(Clock::USB), CTRL_ENABLE, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(48 * MHZ));
        assert_eq!(hz(c, Clock::REF), Rational::integer(24 * MHZ));
        assert_eq!(hz(c, Clock::PERI), Rational::integer(48 * MHZ));
        assert_eq!(hz(c, Clock::USB), Rational::integer(48 * MHZ));
        // Stopping the crystal stops the PLL it feeds.
        Device::reset(&b.xosc, ResetKind::Cold);
        assert!(hz(c, Clock::SYS).is_zero());
    }

    #[test]
    fn dividers_are_exact_and_zero_means_the_maximum_plus_one() {
        let b = board();
        let c = &b.clocks;
        // clk_sys = ROSC 11 MHz / 2.5, exactly.
        write(c, div(Clock::SYS), (2 << 16) | 0x8000, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::integer(4_400_000));
        // A divisor with no finite decimal is still exact: 11 MHz / 3.
        write(c, div(Clock::SYS), 3 << 16, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::new(11 * MHZ, 3).unwrap());
        // INT = 0: 65536 for a 16-bit field, 256 for clk_ref, 4 for
        // clk_peri, 16 for clk_usb. The reserved fraction bits do not exist.
        write(c, div(Clock::SYS), 0, AliasOp::Write);
        assert_eq!(hz(c, Clock::SYS), Rational::new(11 * MHZ, 65536).unwrap());
        write(c, div(Clock::REF), 0x0000_ffff, AliasOp::Write);
        assert_eq!(read(c, div(Clock::REF)), 0);
        assert_eq!(hz(c, Clock::REF), Rational::new(11 * MHZ, 256).unwrap());
        write(c, div(Clock::SYS), 1 << 16, AliasOp::Write);
        write(c, ctrl(Clock::SYS), 0x41, AliasOp::Write);
        write(c, ctrl(Clock::PERI), CTRL_ENABLE, AliasOp::Write);
        write(c, div(Clock::PERI), 0, AliasOp::Write);
        assert_eq!(hz(c, Clock::PERI), Rational::integer(11 * MHZ / 4));
        write(c, ctrl(Clock::USB), CTRL_ENABLE | (2 << 5), AliasOp::Write);
        write(c, div(Clock::USB), 0, AliasOp::Write);
        assert_eq!(hz(c, Clock::USB), Rational::integer(11 * MHZ / 16));
        // KILL stops it, and ENABLED says so.
        write(c, ctrl(Clock::USB), CTRL_KILL, AliasOp::Set);
        assert!(hz(c, Clock::USB).is_zero());
        assert_eq!(read(c, ctrl(Clock::USB)) & CTRL_ENABLED, 0);
        // A gpout of a generator: clk_gpout0 = clk_sys / 1.
        write(c, ctrl(Clock::GPOUT0), CTRL_ENABLE | (8 << 5), AliasOp::Write);
        assert_eq!(hz(c, Clock::GPOUT0), Rational::integer(11 * MHZ));
    }

    #[test]
    fn the_frequency_counter_reports_against_the_stated_reference() {
        let b = board();
        let c = &b.clocks;
        assert_eq!(read(c, FC0_STATUS), 0);
        // clk_ref is 11 MHz; say so, and measure the ROSC: 11000 kHz.
        write(c, FC0_REF_KHZ, 11_000, AliasOp::Write);
        write(c, FC0_SRC, 0x03, AliasOp::Write);
        assert_eq!(read(c, FC0_RESULT), 11_000 << 5);
        // The low-power oscillator, 32.768 kHz: 32 and 24/32, truncated.
        write(c, FC0_SRC, 0x0e, AliasOp::Write);
        assert_eq!(read(c, FC0_RESULT), (32 << 5) | 24);
        // Outside the window.
        write(c, FC0_MIN_KHZ, 100, AliasOp::Write);
        write(c, FC0_SRC, 0x0e, AliasOp::Write);
        assert_eq!(
            read(c, FC0_STATUS),
            FC0_STATUS_DONE | FC0_STATUS_SLOW | FC0_STATUS_FAIL
        );
        write(c, FC0_MIN_KHZ, 0, AliasOp::Write);
        write(c, FC0_MAX_KHZ, 100, AliasOp::Write);
        write(c, FC0_SRC, 0x09, AliasOp::Write);
        assert_eq!(
            read(c, FC0_STATUS),
            FC0_STATUS_DONE | FC0_STATUS_FAST | FC0_STATUS_FAIL
        );
        // A stopped source: the crystal has not been started.
        write(c, FC0_SRC, 0x05, AliasOp::Write);
        assert_eq!(
            read(c, FC0_STATUS),
            FC0_STATUS_DONE | FC0_STATUS_DIED | FC0_STATUS_FAIL
        );
        assert_eq!(read(c, FC0_RESULT), 0);
    }

    #[test]
    fn intf_raises_the_irq_and_resus_needs_a_running_clk_ref() {
        let clocks = Clocks::default();
        let (_wire, probe) = watch_irq(&clocks);
        // `clocks_enable_resus`.
        write(&clocks, INTE, 1, AliasOp::Write);
        write(&clocks, RESUS_CTRL, (1 << 8) | 6, AliasOp::Write);
        assert_eq!(read(&clocks, RESUS_CTRL), 0x106);
        assert_eq!(read(&clocks, RESUS_STATUS), 0);
        assert!(!probe.is_high());
        write(&clocks, INTF, 1, AliasOp::Set);
        assert_eq!(read(&clocks, INTS), 1);
        assert_eq!(read(&clocks, INTR), 0);
        assert!(probe.is_high());
        write(&clocks, INTF, 1, AliasOp::Clear);
        assert!(!probe.is_high());
    }

    /// hello_resus.c from pico-examples: `clocks_enable_resus`, then
    /// `pll_deinit(pll_sys)` under a running clk_sys, then the SDK's
    /// handler putting clk_sys on clk_ref and clearing the resus.
    #[test]
    fn a_clk_sys_whose_pll_stops_is_resuscitated_onto_clk_ref() {
        let b = board();
        let (_wire, probe) = watch_irq(&b.clocks);
        sdk_xosc_init(&b.xosc);
        sdk_pll_init(&b.pll_sys, 1, 125, 5, 2);
        sdk_clock_configure_undivided(&b.clocks, Clock::REF, 2, 0);
        sdk_clock_configure_undivided(&b.clocks, Clock::SYS, 1, 0);
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(150 * MHZ));
        write(&b.clocks, INTE, 1, AliasOp::Write);
        write(&b.clocks, RESUS_CTRL, RESUS_ENABLE | 6, AliasOp::Write);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 0);
        assert!(!probe.is_high());
        // pll_deinit: PWR = all powered down.
        crate::dev::rp2::pll::tests::write(&b.pll_sys, 0x04, 0x2d, AliasOp::Write);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 1);
        assert_eq!((read(&b.clocks, INTR), read(&b.clocks, INTS)), (1, 1));
        assert!(probe.is_high());
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(12 * MHZ), "on clk_ref");
        assert_eq!(read(&b.clocks, ctrl(Clock::SYS)) & 1, 1, "CTRL is not rewritten");
        // clocks_handle_resus.
        sdk_clock_configure_undivided(&b.clocks, Clock::SYS, 0, 0);
        write(&b.clocks, RESUS_CTRL, RESUS_CLEAR, AliasOp::Set);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 0);
        write(&b.clocks, RESUS_CTRL, RESUS_CLEAR, AliasOp::Clear);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 0, "clk_sys runs, so it stays clear");
        assert!(!probe.is_high());
        // FRCE forces one.
        write(&b.clocks, RESUS_CTRL, RESUS_FRCE, AliasOp::Set);
        assert_eq!(read(&b.clocks, RESUS_STATUS), 1);
        // A snapshot carries it.
        let restored = Clocks::default();
        crate::dev::rp2::round_trip(&b.clocks, &restored);
        assert_eq!(read(&restored, RESUS_STATUS), 1);
    }

    #[test]
    fn a_block_with_no_producers_is_stopped_and_still_answers() {
        let clocks = Clocks::default();
        assert!(hz(&clocks, Clock::SYS).is_zero());
        write(&clocks, ctrl(Clock::REF), 2, AliasOp::Write);
        assert_eq!(read(&clocks, selected(Clock::REF)), 4);
        assert_eq!(read(&clocks, 0x100), 0);
        write(&clocks, 0x100, 0xffff_ffff, AliasOp::Write);
        assert_eq!(Clock::SYS.property(), Some("clk-sys"));
        assert_eq!(Clock(10).property(), None);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let b = board();
        let c = &b.clocks;
        write(c, div(Clock::REF), 4 << 16, AliasOp::Write);
        write(c, ctrl(Clock::PERI), CTRL_ENABLE | (3 << 5), AliasOp::Write);
        write(c, div(Clock::GPOUT2), 0x0003_8000, AliasOp::Write);
        write(c, DFTCLK_XOSC_CTRL + 4, 2, AliasOp::Write);
        write(c, RESUS_CTRL, 0x110, AliasOp::Write);
        write(c, FC0_REF_KHZ, 2_750, AliasOp::Write);
        write(c, FC0_SRC, 0x09, AliasOp::Write);
        write(c, WAKE_EN0, 0x1234_5678, AliasOp::Write);
        write(c, SLEEP_EN1, 0x0bad_cafe, AliasOp::Write);
        write(c, INTE, 1, AliasOp::Write);
        // The restored block has the same producers, as it would in a
        // machine: they are wiring.
        let restored = Clocks::default();
        restored.connect_sources(Some(b.xosc.source()), Some(b.rosc.source()), None, None);
        crate::dev::rp2::round_trip(c, &restored);
        let before = *c.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::power_on());
        assert_eq!(read(&restored, FC0_RESULT), 11_000 << 5);
        for index in 0..Clock::COUNT as u16 {
            assert_eq!(hz(&restored, Clock(index)), hz(c, Clock(index)));
        }
        assert_eq!(hz(&restored, Clock::PERI), Rational::integer(11 * MHZ));
    }

    #[test]
    fn a_reset_restores_power_on_values() {
        let b = board();
        write(&b.clocks, ctrl(Clock::SYS), 0, AliasOp::Write);
        write(&b.clocks, div(Clock::SYS), 7 << 16, AliasOp::Write);
        Device::reset(&b.clocks, ResetKind::Cold);
        assert_eq!(*b.clocks.regs.state.lock(), State::power_on());
        assert_eq!(hz(&b.clocks, Clock::SYS), Rational::integer(11 * MHZ));
    }
