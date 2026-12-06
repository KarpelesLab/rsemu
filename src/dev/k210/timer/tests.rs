    use super::probe::watch;
    use super::*;

    fn read(dev: &Timer, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn peek(dev: &Timer, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEBUG).unwrap();
        u32::from_le_bytes(b)
    }

    fn write(dev: &Timer, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Timer, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    fn ch(n: u64, reg: u64) -> u64 {
        n * CHANNEL_STRIDE + reg
    }

    #[test]
    fn a_user_mode_channel_fires_every_load_plus_one_counts() {
        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        run(&dev, 7);
        write(&dev, ch(1, LOAD_COUNT), 99);
        // The SDK's `timer_set_enable(.., 1)`: user mode, enabled, unmasked.
        write(&dev, ch(1, CONTROL), CR_USER_MODE | CR_ENABLE);
        assert_eq!(read(&dev, ch(1, CURRENT_VALUE)), 99);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 100)
        );
        run(&dev, 99);
        assert_eq!(read(&dev, ch(1, CURRENT_VALUE)), 0);
        assert!(!irq0.is_high(), "one count short");
        run(&dev, 1);
        assert!(irq0.is_high(), "on the rollover");
        assert_eq!(read(&dev, ch(1, CURRENT_VALUE)), 99, "reloaded");
        assert_eq!(read(&dev, INTR_STAT), 0b10);
        assert_eq!(read(&dev, ch(1, CH_INTR_STAT)), 1);
        assert_eq!(read(&dev, RAW_INTR_STAT), 0b10);
        // Pending: no event until it is acknowledged.
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 30);
        // The channel's `eoi` clears it, and the period runs on.
        assert_eq!(read(&dev, ch(1, CH_EOI)), 0);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, RAW_INTR_STAT), 0);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 70)
        );
        run(&dev, 70);
        assert!(irq0.is_high(), "periodic, at 200");
    }

    #[test]
    fn a_single_shot_is_the_handler_disabling_the_channel() {
        let dev = Timer::default();
        let (_w, irq1) = watch(&dev, "irq1");
        write(&dev, ch(2, LOAD_COUNT), 9);
        write(&dev, ch(2, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 10);
        assert!(irq1.is_high());
        // `timer_set_enable(.., 0)` then `readl(&channel.eoi)`.
        write(&dev, ch(2, CONTROL), CR_INTERRUPT_MASK);
        read(&dev, ch(2, CH_EOI));
        assert!(!irq1.is_high());
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1000);
        assert_eq!(read(&dev, RAW_INTR_STAT), 0);
        assert_eq!(read(&dev, ch(2, CURRENT_VALUE)), 9, "stopped where it was");
    }

    #[test]
    fn the_two_lines_split_by_channel_and_the_mask_gates_them() {
        let dev = Timer::default();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");
        for (n, load) in [(0, 4), (1, 9), (2, 14), (3, 19)] {
            write(&dev, ch(n, LOAD_COUNT), load);
        }
        write(
            &dev,
            ch(3, CONTROL),
            CR_USER_MODE | CR_ENABLE | CR_INTERRUPT_MASK,
        );
        write(&dev, ch(2, CONTROL), CR_USER_MODE | CR_ENABLE);
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 5);
        assert!(irq0.is_high() && !irq1.is_high());
        run(&dev, 10);
        assert!(irq1.is_high());
        run(&dev, 5);
        // Channel 3 rolled over: raw, but masked.
        assert_eq!(read(&dev, RAW_INTR_STAT), 0b1101);
        assert_eq!(read(&dev, INTR_STAT), 0b0101);
        assert_eq!(read(&dev, ch(3, CH_INTR_STAT)), 0);
        // Channel 2's eoi leaves line A alone.
        read(&dev, ch(2, CH_EOI));
        assert!(irq0.is_high() && !irq1.is_high());
        // The block's eoi clears everything.
        read(&dev, EOI);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, RAW_INTR_STAT), 0);
    }

    #[test]
    fn free_running_reloads_all_ones() {
        let dev = Timer::default();
        write(&dev, ch(0, LOAD_COUNT), 3);
        write(&dev, ch(0, CONTROL), CR_ENABLE);
        run(&dev, 4);
        assert_eq!(read(&dev, RAW_INTR_STAT), 1);
        assert_eq!(read(&dev, ch(0, CURRENT_VALUE)), u32::MAX);
        run(&dev, 10);
        assert_eq!(read(&dev, ch(0, CURRENT_VALUE)), u32::MAX - 10);
    }

    #[test]
    fn the_sdk_interval_arithmetic_gives_its_period() {
        // `timer_set_interval(.., 1 ms)` on a 26 MHz timer clock, whose
        // step (38.46 ns) is not a whole number of nanoseconds.
        let clk: u64 = 26_000_000;
        let ns: u64 = 1_000_000;
        let min_step = 1e9 / clk as f64;
        let value = (ns as f64 / min_step) as u32;
        let returned = (min_step * f64::from(value)) as u64;
        assert_eq!(value, 26_000);
        assert_eq!(returned, 1_000_000);

        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, ch(0, LOAD_COUNT), value);
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, u64::from(value));
        assert!(!irq0.is_high());
        run(&dev, 1);
        assert!(irq0.is_high(), "load_count + 1 counts: 1 ms and one count");
    }

    #[test]
    fn pwm_alternates_the_two_reloads() {
        let dev = Timer::default();
        // `pwm_set_frequency` with 10 periods at 30 %: 7 and 3.
        write(&dev, ch(3, LOAD_COUNT), 7);
        write(&dev, LOAD_COUNT2 + 12, 3);
        write(
            &dev,
            ch(3, CONTROL),
            CR_INTERRUPT_MASK | CR_PWM_ENABLE | CR_USER_MODE | CR_ENABLE,
        );
        assert_eq!(peek(&dev, LOAD_COUNT2 + 12), 3);
        assert_eq!(Device::next_event_tick(&dev), None, "masked: no events");
        run(&dev, 8);
        assert_eq!(read(&dev, ch(3, CURRENT_VALUE)), 3);
        run(&dev, 4);
        assert_eq!(read(&dev, ch(3, CURRENT_VALUE)), 7);
        // Many whole periods later, the same phase.
        run(&dev, 12 * 1000 + 2);
        assert_eq!(read(&dev, ch(3, CURRENT_VALUE)), 5);
    }

    #[test]
    fn debug_reads_have_no_side_effects_and_debug_writes_are_refused() {
        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, ch(0, LOAD_COUNT), 0);
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 1);
        assert!(irq0.is_high());
        assert_eq!(peek(&dev, ch(0, CH_EOI)), 0);
        assert_eq!(peek(&dev, EOI), 0);
        assert!(irq0.is_high());
        assert_eq!(peek(&dev, RAW_INTR_STAT), 1);
        assert_eq!(peek(&dev, COMP_VERSION), VERSION);
        assert!(dev.regs.write(CONTROL, &[0; 4], MemAttrs::DEBUG).is_err());
        // A byte write merges into the register.
        dev.regs
            .write(ch(1, LOAD_COUNT) + 1, &[0x12], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, ch(1, LOAD_COUNT)), 0x1200);
        assert!(dev.regs.write(1, &[0; 2], MemAttrs::DEFAULT).is_err());
    }

    #[test]
    fn a_snapshot_mid_countdown_fires_at_the_same_tick() {
        let saved = Timer::default();
        write(&saved, ch(2, LOAD_COUNT), 999);
        write(&saved, ch(2, CONTROL), CR_USER_MODE | CR_ENABLE);
        write(&saved, ch(0, LOAD_COUNT), 3);
        write(&saved, ch(0, CONTROL), CR_ENABLE | CR_INTERRUPT_MASK);
        run(&saved, 400);

        let restored = Timer::default();
        let (_w, irq1) = watch(&restored, "irq1");
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::RESET);
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&restored) + 600)
        );
        run(&restored, 599);
        assert!(!irq1.is_high());
        run(&restored, 1);
        assert!(irq1.is_high());
    }

    #[test]
    fn a_reset_stops_everything_and_drops_the_lines() {
        let dev = Timer::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, ch(0, CONTROL), CR_USER_MODE | CR_ENABLE);
        run(&dev, 1);
        assert!(irq0.is_high());
        Device::reset(&dev, ResetKind::Warm);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, ch(0, CONTROL)), 0);
        assert_eq!(Device::current_tick(&dev), 1);
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("").is_some());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named("irq1").map(|p| p.dir), Some(PortDir::Out));
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(
            dev.connect("irq2", WireSource::new(wire, ids.alloc()))
                .is_err()
        );
    }
