    use super::*;
    use crate::core::props::Value;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const TIMER0_CTRL: u64 = 0x18;
    const TIMER0_CYCLES: u64 = 0x1c;
    const TIMER0_COUNT: u64 = 0x20;
    const WATCHDOG_CTRL: u64 = 0x30;

    fn read(dev: &Ticks, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Ticks, offset: u64, value: u32) {
        let ops = Aliased(Arc::clone(&dev.regs));
        ops.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn tick_start_raises_the_pin_and_tick_stop_drops_it() {
        let dev = Ticks::default();
        let (_w, timer0) = watch(&dev, "timer0");
        let (_w2, watchdog) = watch(&dev, "watchdog");
        assert_eq!(read(&dev, TIMER0_CTRL), 0);
        assert!(!timer0.is_high());

        // The SDK's `tick_start(TICK_TIMER0, 12)`.
        write(&dev, TIMER0_CYCLES, 12);
        assert!(!timer0.is_high(), "CYCLES alone starts nothing");
        write(&dev, TIMER0_CTRL, CTRL_ENABLE);
        assert_eq!(read(&dev, TIMER0_CTRL), CTRL_ENABLE | CTRL_RUNNING);
        assert_eq!(read(&dev, TIMER0_CYCLES), 12);
        assert_eq!(read(&dev, TIMER0_COUNT), 12);
        assert!(timer0.is_high());
        assert!(!watchdog.is_high(), "each generator is its own");

        // `tick_stop`: `hw_clear_bits(&ctrl, ENABLE)`.
        write(&dev, 0x3000 + TIMER0_CTRL, CTRL_ENABLE);
        assert_eq!(read(&dev, TIMER0_CTRL), 0);
        assert_eq!(read(&dev, TIMER0_COUNT), 0);
        assert!(!timer0.is_high());
    }

    #[test]
    fn a_zero_divisor_produces_no_tick() {
        let dev = Ticks::default();
        let (_w, watchdog) = watch(&dev, "watchdog");
        write(&dev, WATCHDOG_CTRL, 0xffff_ffff);
        assert_eq!(read(&dev, WATCHDOG_CTRL), CTRL_ENABLE | CTRL_RUNNING);
        assert!(!watchdog.is_high());
        write(&dev, WATCHDOG_CTRL + 4, 0xffff_ffff);
        assert_eq!(read(&dev, WATCHDOG_CTRL + 4), CYCLES_MASK);
        assert!(watchdog.is_high());
        // COUNT is read-only, and there is nothing past RISCV_COUNT.
        write(&dev, WATCHDOG_CTRL + 8, 5);
        assert_eq!(read(&dev, WATCHDOG_CTRL + 8), CYCLES_MASK);
        write(&dev, 0x48, 1);
        assert_eq!(read(&dev, 0x48), 0);
    }

    #[test]
    fn cycles_re_rates_the_named_domain() {
        let dev = Ticks::with_named(vec![(2, String::from("tick_timer0"))]);
        let mut forest = crate::core::clock::ClockForest::new();
        let osc = forest
            .add_oscillator("clk_ref", crate::core::clock::Rational::integer(12_000_000))
            .unwrap();
        let tick = forest.add_domain("tick_timer0", osc, 1, 12).unwrap();
        *dev.regs.domains.lock() = vec![(2, tick)];
        let control = Arc::new(ClockControl::new());
        Device::attach_clock_control(&dev, Arc::clone(&control));
        assert!(!control.is_pending(), "CYCLES = 0 asks for nothing");

        write(&dev, TIMER0_CYCLES, 24);
        let batch = control.take();
        assert_eq!(batch.len(), 1);
        forest.set_ratings(&batch).unwrap();
        assert_eq!(
            forest.domain_frequency(tick).unwrap(),
            crate::core::clock::Rational::integer(500_000)
        );
        // Another generator's CYCLES names no domain and asks for nothing.
        write(&dev, WATCHDOG_CTRL + 4, 12);
        assert!(!control.is_pending());
    }

    #[test]
    fn a_reset_stops_every_generator() {
        let dev = Ticks::default();
        let (_w, timer0) = watch(&dev, "timer0");
        write(&dev, TIMER0_CYCLES, 12);
        write(&dev, TIMER0_CTRL, 1);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(*dev.regs.state.lock(), State::POWER_ON);
        assert!(!timer0.is_high());
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Ticks::default();
        write(&saved, TIMER0_CYCLES, 12);
        write(&saved, TIMER0_CTRL, 1);
        write(&saved, WATCHDOG_CTRL + 4, 24);
        let restored = Ticks::default();
        let (_w, timer0) = watch(&restored, "timer0");
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        assert!(timer0.is_high(), "the pins are driven again on load");
    }

    #[test]
    fn the_class_takes_object_names_and_nothing_else() {
        let props = Props::new().with("timer0", Value::from("tick_timer0"));
        let dev = Ticks::new(&props).unwrap();
        assert_eq!(dev.regs.named, vec![(2, String::from("tick_timer0"))]);
        assert!(Ticks::new(&Props::new().with("timer2", Value::from("x"))).is_err());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named("riscv").map(|p| p.dir), Some(PortDir::Out));
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(Device::connect(&dev, "timer2", WireSource::new(wire, ids.alloc())).is_err());
    }
