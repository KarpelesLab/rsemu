    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    fn read(dev: &Adc, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Adc, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Adc, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `adc_read()`: start once, spin on `READY`, counting the cycles.
    fn adc_read(dev: &Adc) -> (u32, u64) {
        write(dev, SET + CS, CS_START_ONCE);
        let mut cycles = 0;
        while read(dev, CS) & CS_READY == 0 {
            run(dev, 1);
            cycles += 1;
        }
        (read(dev, RESULT), cycles)
    }

    fn select(dev: &Adc, ainsel: u32) {
        write(dev, CLR + CS, 0xf << CS_AINSEL_SHIFT);
        write(dev, SET + CS, ainsel << CS_AINSEL_SHIFT);
    }

    #[test]
    fn a_one_shot_conversion_takes_96_cycles_and_reads_the_level() {
        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        assert_eq!(read(&dev, CS) & CS_READY, 0, "not enabled, not ready");
        write(&dev, CS, CS_EN);
        assert_ne!(read(&dev, CS) & CS_READY, 0);
        assert_eq!(adc_read(&dev), (2048, CONVERSION_CYCLES));
        assert_eq!(read(&dev, CS) & CS_START_ONCE, 0, "self-clearing");
        dev.set_millivolts(0, 3300);
        assert_eq!(adc_read(&dev).0, 4095, "full scale saturates");
        dev.set_millivolts(1, 825);
        select(&dev, 1);
        assert_eq!(adc_read(&dev).0, 1024);
        assert_eq!(dev.millivolts(1), Some(825));
        assert_eq!(dev.millivolts(4), None);
        // No FIFO: nothing was queued.
        assert_ne!(read(&dev, FCS) & FCS_EMPTY, 0);
    }

    #[test]
    fn the_temperature_sensor_inverts_the_datasheet_formula() {
        let dev = Adc::default();
        write(&dev, CS, CS_EN);
        select(&dev, 4);
        assert_eq!(adc_read(&dev).0, 0, "the bias source is off");
        write(&dev, SET + CS, CS_TS_EN);
        assert_eq!(adc_read(&dev).0, 876, "0.706 V at 27 °C");
        // §12.4.6's note: 891 is 20.1 °C.
        dev.set_temperature_mc(20_100);
        assert_eq!(adc_read(&dev).0, 891);
        select(&dev, 7);
        assert_eq!(adc_read(&dev).0, 0, "no such channel on an RP2350A");
    }

    #[test]
    fn free_running_fills_the_fifo_at_the_paced_rate_and_requests() {
        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        let (_wi, irq) = watch(&dev, IRQ_PIN);
        let (_wd, dreq) = watch(&dev, DREQ_PIN);
        write(&dev, CS, CS_EN);
        // `adc_fifo_setup(true, true, 4, false, false)` and 1 kS/s... scaled
        // down: one conversion per 480 cycles.
        write(&dev, FCS, FCS_EN | FCS_DREQ_EN | (4 << FCS_THRESH_SHIFT));
        write(&dev, DIV, 479 << 8);
        write(&dev, INTE, 1);
        write(&dev, SET + CS, CS_START_MANY);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 96)
        );
        run(&dev, 95);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 0);
        run(&dev, 1);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 1);
        assert_ne!(read(&dev, CS) & CS_READY, 0, "between conversions");
        // The second starts at 480 and ends at 576; the fourth at 1536.
        run(&dev, 480 - 96);
        assert_eq!(read(&dev, CS) & CS_READY, 0);
        run(&dev, 96 + 2 * 480 - 1);
        assert!(!irq.is_high() && !dreq.is_high(), "three samples, threshold four");
        run(&dev, 1);
        assert!(irq.is_high() && dreq.is_high());
        assert_eq!(read(&dev, INTR), 1);
        assert_eq!(read(&dev, FIFO), 2048);
        assert!(!irq.is_high() && !dreq.is_high(), "draining below THRESH clears it");
        assert_eq!(read(&dev, INTS), 0);
        // Stop, and let the FIFO overflow first.
        run(&dev, 480 * 10);
        let fcs = read(&dev, FCS);
        assert_ne!(fcs & FCS_FULL, 0);
        assert_ne!(fcs & FCS_OVER, 0);
        write(&dev, CLR + CS, CS_START_MANY);
        run(&dev, 96);
        assert_eq!(Device::next_event_tick(&dev), None);
        write(&dev, FCS, fcs & FCS_RW | FCS_OVER);
        assert_eq!(read(&dev, FCS) & FCS_OVER, 0, "write one to clear");
        for _ in 0..FIFO_DEPTH {
            assert_eq!(read(&dev, FIFO), 2048);
        }
        assert_eq!(read(&dev, FCS) & FCS_UNDER, 0);
        assert_eq!(read(&dev, FIFO), 0);
        assert_ne!(read(&dev, FCS) & FCS_UNDER, 0, "a read of an empty FIFO");
    }

    #[test]
    fn back_to_back_round_robin_with_shift() {
        let props = Props::new()
            .with("channel0-mv", 3300u64)
            .with("channel1-mv", 1650u64)
            .with("channel2-mv", 825u64);
        let dev = Adc::new(&props).unwrap();
        write(&dev, CS, CS_EN);
        write(&dev, FCS, FCS_EN | FCS_SHIFT | (1 << FCS_THRESH_SHIFT));
        // §12.4.3.3's example: AINSEL 0, RROBIN 0x06.
        write(&dev, SET + CS, CS_START_MANY | (0x06 << CS_RROBIN_SHIFT));
        run(&dev, 96 * 5);
        let got: Vec<u32> = (0..5).map(|_| read(&dev, FIFO)).collect();
        assert_eq!(got, [0xff, 0x80, 0x40, 0x80, 0x40]);
        assert_eq!((read(&dev, CS) >> CS_AINSEL_SHIFT) & 0xf, 1);
        // A debugger's read pops nothing and advances nothing.
        run(&dev, 96);
        let peek = dev.regs.read_reg(FIFO, MemAttrs::DEBUG).unwrap();
        assert_eq!(peek, 0x80);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 1);
        assert!(dev.regs.write_reg(CS, 0, AliasOp::Write, MemAttrs::DEBUG).is_err());
    }

    #[test]
    fn a_fractional_divider_alternates_the_interval() {
        let dev = Adc::default();
        write(&dev, CS, CS_EN);
        write(&dev, FCS, FCS_EN);
        // 199.5 + 1 cycles on average: intervals of 200 and 201.
        write(&dev, DIV, (199 << 8) | 0x80);
        write(&dev, SET + CS, CS_START_MANY);
        // Starts at 0, 200, 401, 601, 802: the fifth ends at 898.
        run(&dev, 897);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 4);
        run(&dev, 1);
        assert_eq!((read(&dev, FCS) >> FCS_LEVEL_SHIFT) & 0xf, 5);
    }

    #[test]
    fn a_snapshot_mid_conversion_completes_on_the_same_cycle() {
        let saved = Adc::new(&Props::new().with("channel3-mv", 100u64)).unwrap();
        write(&saved, CS, CS_EN | (3 << CS_AINSEL_SHIFT));
        write(&saved, FCS, FCS_EN | FCS_DREQ_EN | (1 << FCS_THRESH_SHIFT));
        write(&saved, DIV, 999 << 8);
        write(&saved, SET + CS, CS_START_MANY);
        run(&saved, 1040);
        saved.set_millivolts(3, 200);

        let restored = Adc::default();
        let (_w, dreq) = watch(&restored, DREQ_PIN);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::power_on(&saved.regs.config));
        assert!(dreq.is_high(), "one sample was already waiting");
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(read(&restored, FIFO), 124);
        assert!(!dreq.is_high());
        run(&restored, 55);
        assert!(!dreq.is_high());
        run(&restored, 1);
        assert!(dreq.is_high());
        assert_eq!(read(&restored, FIFO), 248);
    }

    #[test]
    fn a_reset_keeps_the_levels_and_drops_the_lines() {
        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        write(&dev, CS, CS_EN);
        write(&dev, INTE, 1);
        write(&dev, INTF, 1);
        assert!(irq.is_high());
        Device::reset(&dev, ResetKind::Warm);
        assert!(!irq.is_high());
        assert_eq!(read(&dev, CS), 0);
        assert_eq!(dev.millivolts(0), Some(1650));
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err());
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("").is_some());
        assert!(Adc::new(&Props::new().with("channels", 5u64)).is_err());
        assert!(Adc::new(&Props::new().with("channel9-mv", 5u64)).is_err());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named(DREQ_PIN).map(|p| p.dir), Some(PortDir::Out));
        assert_eq!(schema.port_named(IRQ_PIN).map(|p| p.dir), Some(PortDir::Out));
    }


    #[test]
    fn the_resets_line_restores_the_registers_and_spares_the_levels() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Adc::new(&Props::new().with("channel0-mv", 1650u64)).unwrap();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        let pin = line::released(&dev);
        write(&dev, CS, CS_EN);
        write(&dev, DIV, 0x1234);
        write(&dev, FCS, FCS_EN);
        write(&dev, INTE, 1);
        write(&dev, INTF, 1);
        write(&dev, SET + CS, CS_START_ONCE);
        run(&dev, 10);
        assert!(irq.is_high());

        // `reset_block(RESET_ADC)`, in the middle of a conversion.
        line::set(&pin, true);
        assert!(!irq.is_high());
        assert_eq!(Device::next_event_tick(&dev), None, "nothing converting");
        assert_eq!(line::rd(&dev, CS), 0, "a held block reads zero");
        line::wr(&dev, CS, CS_EN);
        run(&dev, 2 * CONVERSION_CYCLES);

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &Adc::default());
        // The input is the outside world's, and the ADC works again.
        assert_eq!(dev.millivolts(0), Some(1650));
        write(&dev, CS, CS_EN);
        assert_eq!(adc_read(&dev), (2048, CONVERSION_CYCLES));
    }
