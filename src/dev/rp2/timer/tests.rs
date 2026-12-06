    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    fn read(dev: &Timer, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn peek(dev: &Timer, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEBUG).unwrap()
    }

    /// A bus write at a block offset, so `0x3000 + INTR` is the CLR alias.
    fn write(dev: &Timer, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Timer, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// The SDK's `timer_time_us_64`: high, low, high again.
    fn time_us_64(dev: &Timer) -> u64 {
        let mut hi = read(dev, TIMERAWH);
        loop {
            let lo = read(dev, TIMERAWL);
            let next_hi = read(dev, TIMERAWH);
            if hi == next_hi {
                return (u64::from(hi) << 32) | u64::from(lo);
            }
            hi = next_hi;
        }
    }

    /// A timer whose tick generator has been started.
    fn started() -> Timer {
        let dev = Timer::default();
        tickin::drive(&*dev.regs, false);
        run(&dev, 50);
        assert_eq!(read(&dev, TIMERAWL), 0, "no tick, no count");
        tickin::drive(&*dev.regs, true);
        dev
    }

    /// A read from a processor `lead` ticks past where the device stands.
    fn read_ahead(dev: &Timer, offset: u64, lead: u64) -> u32 {
        let at = Device::current_tick(dev) + lead;
        dev.regs.read_register(offset, MemAttrs::DEFAULT, at)
    }

    #[test]
    fn the_counter_is_read_where_its_reader_stands() {
        let dev = started();
        let (_w0, irq0) = watch(&dev, "irq0");
        run(&dev, 1000);
        write(&dev, 0x2000 + INTE, 1);
        write(&dev, ALARM0, 1100);

        // A processor 40 ticks into the round reads 40 more, both ways, and
        // one at or behind the device reads what the device holds.
        assert_eq!(read_ahead(&dev, TIMERAWL, 40), 1040);
        assert_eq!(read_ahead(&dev, TIMELR, 40), 1040);
        assert_eq!(read_ahead(&dev, TIMERAWL, 0), 1000);
        assert_eq!(dev.regs.read_register(TIMERAWL, MemAttrs::DEFAULT, 0), 1000);

        // Nothing moved: the device is where it was, and a reader that
        // looked past the alarm did not fire it.
        assert_eq!(read_ahead(&dev, TIMERAWL, 100), 1100);
        assert_eq!(peek(&dev, TIMERAWL), 1000);
        assert_eq!(read(&dev, ARMED), 1);
        assert!(!irq0.is_high());
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 100)
        );
        run(&dev, 100);
        assert!(irq0.is_high(), "on the device's own tick");

        // The carry into the high word is the reader's too, and `TIMELR`
        // latches the high word that goes with the low word it returned.
        write(&dev, TIMELW, 0xffff_fff0);
        write(&dev, TIMEHW, 0);
        assert_eq!(read_ahead(&dev, TIMERAWH, 0x20), 1);
        assert_eq!(read_ahead(&dev, TIMELR, 0x20), 0x10);
        assert_eq!(read(&dev, TIMEHR), 1);
        assert_eq!(read(&dev, TIMELR), 0xffff_fff0);
        assert_eq!(read(&dev, TIMEHR), 0);
    }

    #[test]
    fn a_stopped_counter_reads_the_same_from_anywhere() {
        let dev = started();
        run(&dev, 500);
        write(&dev, PAUSE, 1);
        assert_eq!(read_ahead(&dev, TIMERAWL, 300), 500, "paused");
        write(&dev, PAUSE, 0);
        assert_eq!(read_ahead(&dev, TIMERAWL, 300), 800);
        tickin::drive(&*dev.regs, false);
        assert_eq!(read_ahead(&dev, TIMERAWL, 300), 500, "no tick");
    }

    #[test]
    fn an_alarm_armed_from_ahead_matches_what_the_writer_has_not_passed() {
        let dev = started();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");
        run(&dev, 1000);
        write(&dev, 0x2000 + INTE, 0b11);
        let at = Device::current_tick(&dev) + 40;

        // The writer stands at 1040. An alarm for 1050 fires ten ticks
        // after the writer, wherever the device was when it was armed.
        dev.regs
            .write_register(ALARM0, 1050, AliasOp::Write, at);
        // The device's own present value has gone by for this writer: it
        // is not a match inside the write, and comes round a wrap later.
        dev.regs
            .write_register(ALARM0 + 4, 1000, AliasOp::Write, at);
        dev.regs.refresh_irq();
        assert_eq!(read(&dev, ARMED), 0b11);
        assert!(!irq0.is_high() && !irq1.is_high());
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 50)
        );
        run(&dev, 49);
        assert!(!irq0.is_high(), "one tick short");
        run(&dev, 1);
        assert!(irq0.is_high());
        assert!(!irq1.is_high());
        assert_eq!(read(&dev, ARMED), 0b10);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + (1 << 32) - 50)
        );

        // From where the device stands, the same value fires in the write.
        write(&dev, ALARM0 + 4, 1050);
        assert!(irq1.is_high());
    }

    #[test]
    fn the_sdk_sequence() {
        let dev = started();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");

        // Read the time twice, both ways.
        run(&dev, 1000);
        let lo = read(&dev, TIMELR);
        let hi = read(&dev, TIMEHR);
        assert_eq!((hi, lo), (0, 1000));
        assert_eq!(time_us_64(&dev), 1000);
        run(&dev, 234);
        assert_eq!(read(&dev, TIMELR), 1234);
        assert_eq!(time_us_64(&dev), 1234);

        // Two alarms a little way off.
        write(&dev, 0x2000 + INTE, 0b11);
        let now = read(&dev, TIMERAWL);
        write(&dev, ALARM0, now + 100);
        write(&dev, ALARM0 + 4, now + 100);
        assert_eq!(read(&dev, ARMED), 0b11);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 100)
        );

        run(&dev, 99);
        assert!(!irq0.is_high(), "one tick short");
        assert_eq!(read(&dev, ARMED), 0b11);
        run(&dev, 1);
        assert!(irq0.is_high() && irq1.is_high(), "exactly at the compare");
        assert_eq!(read(&dev, ARMED), 0, "an alarm disarms itself");
        assert_eq!(read(&dev, INTR), 0b11);
        assert_eq!(read(&dev, INTS), 0b11);
        assert_eq!(Device::next_event_tick(&dev), None);

        // `hw_clear_bits(&timer_hw->intr, 1u << 0)` clears only alarm 0.
        write(&dev, 0x3000 + INTR, 0b01);
        assert_eq!(read(&dev, INTR), 0b10);
        assert!(!irq0.is_high() && irq1.is_high());
        // And so does a plain write of the bit.
        write(&dev, INTR, 0b10);
        assert_eq!(read(&dev, INTR), 0);
        assert!(!irq1.is_high());
        assert_eq!(read(&dev, TIMERAWL), now + 100);
    }

    #[test]
    fn the_counter_is_frozen_while_its_tick_is_disabled() {
        let dev = started();
        let (_w, irq0) = watch(&dev, "irq0");
        run(&dev, 10);
        write(&dev, INTE, 1);
        write(&dev, ALARM0, 15);
        // `tick_stop`.
        tickin::drive(&*dev.regs, false);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1000);
        assert_eq!(read(&dev, TIMERAWL), 10);
        assert!(!irq0.is_high());
        // And it goes on from where it stopped.
        tickin::drive(&*dev.regs, true);
        run(&dev, 4);
        assert!(!irq0.is_high());
        run(&dev, 1);
        assert!(irq0.is_high());
        assert_eq!(read(&dev, TIMERAWL), 15);
    }

    #[test]
    fn an_unwired_timer_counts_and_pause_stops_it() {
        let dev = Timer::default();
        run(&dev, 7);
        assert_eq!(read(&dev, TIMERAWL), 7);
        write(&dev, PAUSE, 1);
        run(&dev, 7);
        assert_eq!(read(&dev, TIMERAWL), 7);
        write(&dev, 0x3000 + PAUSE, 1);
        run(&dev, 1);
        assert_eq!(read(&dev, TIMERAWL), 8);
    }

    #[test]
    fn reading_timelr_latches_timehr() {
        let dev = started();
        write(&dev, TIMELW, 0xffff_fff0);
        assert_eq!(read(&dev, TIMERAWL), 0, "held until TIMEHW");
        write(&dev, TIMEHW, 5);
        assert_eq!(time_us_64(&dev), 0x5_ffff_fff0);
        assert_eq!(read(&dev, TIMELR), 0xffff_fff0);
        run(&dev, 0x20);
        assert_eq!(read(&dev, TIMEHR), 5, "the latched high word");
        assert_eq!(read(&dev, TIMERAWH), 6, "the raw one has moved on");
        // A debugger's read of TIMELR latches nothing and advances nothing.
        assert_eq!(peek(&dev, TIMELR), 0x10);
        assert_eq!(peek(&dev, TIMEHR), 5);
        assert_eq!(read(&dev, TIMELR), 0x10);
        assert_eq!(read(&dev, TIMEHR), 6);
        assert_eq!(read(&dev, TIMEHW), 0);
        assert!(
            dev.regs
                .write_reg(INTR, 1, AliasOp::Write, MemAttrs::DEBUG)
                .is_err()
        );
    }

    #[test]
    fn an_alarm_matches_the_low_word_across_its_wrap() {
        let dev = started();
        write(&dev, TIMELW, 0xffff_fffe);
        write(&dev, TIMEHW, 0);
        write(&dev, ALARM0 + 8, 3);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 5)
        );
        run(&dev, 4);
        assert_eq!(read(&dev, INTR), 0);
        run(&dev, 1);
        assert_eq!(read(&dev, INTR), 0b100);
        assert_eq!(time_us_64(&dev), 0x1_0000_0003);
    }

    #[test]
    fn armed_disarms_and_intf_forces() {
        let dev = started();
        let (_w, irq3) = watch(&dev, "irq3");
        write(&dev, ALARM3, 10);
        write(&dev, ALARM0, 20);
        assert_eq!(read(&dev, ARMED), 0b1001);
        // Write-one-to-clear: disarm alarm 3 only.
        write(&dev, ARMED, 0b1000);
        assert_eq!(read(&dev, ARMED), 0b0001);
        run(&dev, 15);
        assert_eq!(read(&dev, INTR), 0);
        // INTF raises the line with no alarm behind it.
        write(&dev, INTE, 0b1000);
        write(&dev, 0x2000 + INTF, 0b1000);
        assert!(irq3.is_high());
        assert_eq!(read(&dev, INTS), 0b1000);
        assert_eq!(read(&dev, INTR), 0);
        write(&dev, 0x3000 + INTF, 0b1000);
        assert!(!irq3.is_high());
        // An alarm armed on the present value fires in the write.
        write(&dev, ALARM3, 15);
        assert_eq!(read(&dev, INTR), 0b1000);
        assert_eq!(read(&dev, ARMED), 0b0001);
    }

    #[test]
    fn the_storage_registers_and_the_lock() {
        let dev = started();
        assert_eq!(read(&dev, DBGPAUSE), 7);
        write(&dev, DBGPAUSE, 0);
        assert_eq!(read(&dev, DBGPAUSE), 1);
        write(&dev, SOURCE, 0xffff_ffff);
        assert_eq!(read(&dev, SOURCE), 1);
        write(&dev, LOCKED, 1);
        write(&dev, LOCKED, 0);
        assert_eq!(read(&dev, LOCKED), 1, "sticky");
        write(&dev, TIMELW, 99);
        write(&dev, TIMEHW, 99);
        write(&dev, PAUSE, 1);
        write(&dev, SOURCE, 0);
        assert_eq!(time_us_64(&dev), 0);
        assert_eq!(read(&dev, PAUSE), 0);
        assert_eq!(read(&dev, SOURCE), 1);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, LOCKED), 0);
        assert_eq!(read(&dev, 0x4c), 0);
    }

    #[test]
    fn a_snapshot_mid_count_fires_at_the_same_tick() {
        let saved = started();
        write(&saved, TIMELW, 0x1234_5678);
        write(&saved, TIMEHW, 0x9a);
        run(&saved, 500);
        write(&saved, INTE, 0b0100);
        write(&saved, INTF, 0b1000);
        write(&saved, ALARM0 + 8, 0x1234_5678 + 800);
        assert_eq!(read(&saved, TIMELR), 0x1234_5678 + 500);
        run(&saved, 100);

        let restored = Timer::default();
        // The restored machine's wire exists too, and starts low.
        tickin::drive(&*restored.regs, false);
        let (_w, irq2) = watch(&restored, "irq2");
        crate::dev::rp2::round_trip(&saved, &restored);

        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::RESET);
        assert!(restored.regs.tick_in.running(), "the level came with it");
        assert_eq!(
            Device::next_event_tick(&saved),
            Device::next_event_tick(&restored)
        );
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&restored) + 200)
        );
        run(&restored, 199);
        assert!(!irq2.is_high());
        run(&restored, 1);
        assert!(irq2.is_high());
        assert_eq!(peek(&restored, TIMEHR), 0x9a);
        assert_eq!(time_us_64(&restored), 0x9a_1234_5678 + 800);
    }

    #[test]
    fn a_reset_zeroes_the_counter_and_drops_the_lines() {
        let dev = started();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, INTE, 1);
        write(&dev, ALARM0, 5);
        run(&dev, 5);
        assert!(irq0.is_high());
        let tick = Device::current_tick(&dev);
        Device::reset(&dev, ResetKind::Warm);
        assert!(!irq0.is_high());
        assert_eq!(Device::current_tick(&dev), tick, "the cursor is not rewound");
        assert_eq!(time_us_64(&dev), 0);
        assert_eq!(read(&dev, INTE), 0);
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err());
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("").is_some());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named("irq3").map(|p| p.dir), Some(PortDir::Out));
        assert_eq!(
            schema.port_named(tickin::ENABLE_PIN).map(|p| p.dir),
            Some(PortDir::In)
        );
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(dev.connect("irq4", WireSource::new(wire, ids.alloc())).is_err());
        assert!(dev.sink("enable", &[ids.alloc()]).is_some());
        assert!(dev.sink("reset", &[ids.alloc()]).is_some());
        assert!(dev.sink("clock", &[]).is_none());
    }

    #[test]
    fn the_resets_line_zeroes_the_timer_and_holds_it_still() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = started();
        let (_w, irq0) = watch(&dev, "irq0");
        let pin = line::released(&dev);
        run(&dev, 100);
        write(&dev, INTE, 1);
        write(&dev, ALARM0 + 4, 5000);
        write(&dev, ALARM0, 105);
        write(&dev, PAUSE, 0);
        run(&dev, 5);
        assert!(irq0.is_high());
        assert_eq!(read(&dev, ARMED), 0b10);

        // `reset_block(RESET_TIMER0)`.
        line::set(&pin, true);
        assert!(!irq0.is_high(), "the interrupt goes with its enable");
        assert_eq!(Device::next_event_tick(&dev), None);
        // Held: deaf, and not counting.
        write(&dev, ALARM0, 3);
        write(&dev, INTF, 1);
        let mut word = [0xffu8; 4];
        Aliased(Arc::clone(&dev.regs))
            .read(DBGPAUSE, &mut word, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(word, [0; 4], "a held block reads zero");
        run(&dev, 1000);
        assert!(!irq0.is_high());

        // `unreset_block_wait`: every register at its reset value, and the
        // counter starts from zero at the release.
        line::set(&pin, false);
        assert_eq!(time_us_64(&dev), 0);
        for (offset, reset) in [
            (ALARM0, 0),
            (ALARM0 + 4, 0),
            (ARMED, 0),
            (DBGPAUSE, 7),
            (PAUSE, 0),
            (INTR, 0),
            (INTE, 0),
            (INTF, 0),
            (INTS, 0),
        ] {
            assert_eq!(read(&dev, offset), reset, "reset of {offset:#x}");
        }
        run(&dev, 40);
        assert_eq!(time_us_64(&dev), 40);
        // What the line spares: the tick's `enable` (it is still running),
        // and the cursor in the domain.
        assert!(dev.regs.tick_in.running());
        assert_eq!(Device::current_tick(&dev), 50 + 100 + 5 + 1000 + 40);
        // And it works again.
        write(&dev, INTE, 1);
        write(&dev, ALARM0, 45);
        run(&dev, 5);
        assert!(irq0.is_high());
    }
