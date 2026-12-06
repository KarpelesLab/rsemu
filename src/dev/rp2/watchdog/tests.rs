    use super::*;
    use crate::core::device::Deferred;
    use crate::core::hosts::HostObjects;
    use crate::core::space::{MemOps, RequesterId};
    use crate::dev::rp2::tickin::probe::watch;

    const MAGIC: u32 = 0xb007_c0d3;

    fn read(dev: &Watchdog, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Watchdog, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Watchdog, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// A realized watchdog and the machine's reset request.
    fn realized() -> (Watchdog, Arc<MachineReset>) {
        let dev = Watchdog::default();
        let hosts = HostObjects::new();
        let mut deferred = Deferred::new();
        let mut ctx = RealizeCtx::new("watchdog", RequesterId::default(), &mut deferred, &hosts);
        Device::realize(&dev, &mut ctx).unwrap();
        let machine = MachineReset::open(&hosts).unwrap();
        (dev, machine)
    }

    /// The SDK's `_watchdog_enable(delay_ms, false)`.
    fn sdk_enable(dev: &Watchdog, delay_ms: u32) {
        write(dev, 0x3000 + CTRL, CTRL_ENABLE);
        write(dev, 0x3000 + CTRL, CTRL_PAUSE);
        if delay_ms == 0 {
            write(dev, 0x2000 + CTRL, CTRL_TRIGGER);
        } else {
            write(dev, LOAD, delay_ms * 1000);
            write(dev, 0x2000 + CTRL, CTRL_ENABLE);
        }
    }

    #[test]
    fn countdown_kick_and_reset() {
        let (dev, machine) = realized();
        let (_w, reset) = watch(&dev, RESET_PIN);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE);
        assert_eq!(read(&dev, REASON), 0, "a power-on is not a watchdog reset");

        sdk_enable(&dev, 2);
        assert_eq!(read(&dev, CTRL), CTRL_ENABLE | 2000);
        assert_eq!(read(&dev, LOAD), 0, "write-only");
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 2000)
        );
        run(&dev, 1500);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 500);

        // `watchdog_update`: the kick.
        write(&dev, LOAD, 2000);
        run(&dev, 1999);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 1);
        assert_eq!(reset.rises(), 0);
        assert!(machine.take().is_none());

        run(&dev, 1);
        assert_eq!(reset.rises(), 1);
        assert!(
            machine.take().is_none(),
            "a board with a reset tree decides for itself what restarts"
        );
        assert_eq!(read(&dev, REASON), REASON_TIMER);
        // Having fired it is disabled: it does not fire again.
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 5000);
        assert_eq!(reset.rises(), 1);
    }

    use crate::dev::rp2::resetin::testkit::strobe;

    #[test]
    fn a_chip_level_reset_clears_what_a_core_reset_and_its_own_event_keep() {
        let (dev, _machine) = realized();
        let (_w, reset) = watch(&dev, RESET_PIN);
        write(&dev, SCRATCH0, 0x1234_5678);
        write(&dev, 0x2000 + CTRL, CTRL_TRIGGER);
        assert_eq!(reset.rises(), 1);
        assert_eq!(read(&dev, REASON), REASON_FORCE);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678, "scratch survives the event");

        // SYSRESETREQ on a core: the reason goes, the scratch stays.
        strobe(&dev, CORE_RESET_PIN);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);

        // A chip-level reset: everything goes, a running countdown too.
        sdk_enable(&dev, 5);
        write(&dev, 0x2000 + CTRL, CTRL_TRIGGER);
        assert_eq!(read(&dev, REASON), REASON_FORCE);
        sdk_enable(&dev, 5);
        strobe(&dev, CHIP_RESET_PIN);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(read(&dev, SCRATCH0), 0);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE);
        assert_eq!(Device::next_event_tick(&dev), None);
    }

    #[test]
    fn a_countdown_starts_where_its_writer_stands() {
        let (dev, machine) = realized();
        sdk_enable(&dev, 2);
        run(&dev, 100);
        let regs = &dev.regs;
        let at = Device::current_tick(&dev) + 300;

        // A processor 300 ticks into the round sees 300 fewer left.
        assert_eq!(regs.read_register(CTRL, at) & CTRL_TIME, 1600);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 1900, "the device did not move");

        // Its kick lasts 2000 ticks from where *it* stands, and it reads
        // the whole count back.
        assert!(!regs.write_register(LOAD, 2000, AliasOp::Write, at));
        assert_eq!(regs.read_register(CTRL, at) & CTRL_TIME, 2000);
        assert_eq!(Device::next_event_tick(&dev), Some(at + 2000));

        // Disabled there, the counter holds what was left there; enabled
        // again further on, it counts from there.
        run(&dev, 300);
        let at = Device::current_tick(&dev) + 50;
        assert!(!regs.write_register(CTRL, CTRL_ENABLE, AliasOp::Clear, at));
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 1950);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1000);
        let at = Device::current_tick(&dev) + 70;
        assert!(!regs.write_register(CTRL, CTRL_ENABLE, AliasOp::Set, at));
        assert_eq!(regs.read_register(CTRL, at) & CTRL_TIME, 1950);
        assert_eq!(Device::next_event_tick(&dev), Some(at + 1950));
        run(&dev, 70 + 1949);
        assert!(machine.take().is_none(), "one tick short");
        run(&dev, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm));
    }

    #[test]
    fn watchdog_reboot_keeps_scratch_and_reason_across_its_reset() {
        let (dev, machine) = realized();
        // `watchdog_reboot(pc, sp, 0)`.
        let (pc, sp) = (0x2000_0101u32, 0x2008_2000u32);
        write(&dev, 0x3000 + CTRL, CTRL_ENABLE);
        write(&dev, SCRATCH0 + 4 * 2, 0x1111_1111);
        write(&dev, SCRATCH0 + 4 * 4, MAGIC);
        write(&dev, SCRATCH0 + 4 * 5, pc ^ MAGIC.wrapping_neg());
        write(&dev, SCRATCH0 + 4 * 6, sp);
        write(&dev, SCRATCH0 + 4 * 7, pc);
        sdk_enable(&dev, 0);
        assert_eq!(machine.take(), Some(ResetKind::Warm));
        assert_eq!(read(&dev, CTRL) & CTRL_TRIGGER, 0, "self-clearing");

        // What the machine does next.
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, REASON), REASON_FORCE);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE, "stopped again");
        // The boot ROM's `try_vector` check on SCRATCH4…7.
        let word = |i: u64| read(&dev, SCRATCH0 + 4 * i);
        assert_eq!(word(4), MAGIC);
        assert_eq!(word(5) ^ word(4).wrapping_neg(), word(7));
        assert_eq!((word(6), word(7), word(2)), (sp, pc, 0x1111_1111));

        // A warm reset that was not the watchdog's clears REASON only.
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(word(4), MAGIC);
        // A power-on clears the scratch registers too.
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(word(4), 0);
        assert_eq!(*dev.regs.state.lock(), State::POWER_ON);
    }

    #[test]
    fn a_timeout_reads_timer_after_the_reset() {
        let (dev, _machine) = realized();
        write(&dev, SCRATCH0, 0xdead_beef);
        sdk_enable(&dev, 1);
        run(&dev, 1000);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, REASON), REASON_TIMER);
        assert_eq!(read(&dev, SCRATCH0), 0xdead_beef);
        // A wake from a powered-down core is a power-on for this block.
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(read(&dev, REASON), 0);
        assert_eq!(read(&dev, SCRATCH0), 0);
    }

    #[test]
    fn the_counter_waits_for_enable_and_for_its_tick() {
        let (dev, machine) = realized();
        tickin::drive(&*dev.regs, false);
        write(&dev, LOAD, 100);
        run(&dev, 500);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 100, "not enabled");
        write(&dev, 0x2000 + CTRL, CTRL_ENABLE);
        assert_eq!(Device::next_event_tick(&dev), None, "and no tick");
        run(&dev, 500);
        assert_eq!(read(&dev, CTRL) & CTRL_TIME, 100);
        // `watchdog_start_tick`.
        tickin::drive(&*dev.regs, true);
        run(&dev, 60);
        // `watchdog_disable` pauses it where it is.
        write(&dev, 0x3000 + CTRL, CTRL_ENABLE);
        run(&dev, 500);
        assert_eq!(read(&dev, CTRL), CTRL_PAUSE | 40);
        assert!(machine.take().is_none());
        // Enabled at zero: the next tick.
        write(&dev, LOAD, 0);
        write(&dev, 0x2000 + CTRL, CTRL_ENABLE);
        assert!(machine.take().is_none());
        run(&dev, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm));
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let (dev, machine) = realized();
        sdk_enable(&dev, 1);
        assert_eq!(
            dev.regs.read_reg(CTRL, MemAttrs::DEBUG).unwrap(),
            CTRL_ENABLE | 1000
        );
        assert!(
            dev.regs
                .write_reg(CTRL, CTRL_TRIGGER, AliasOp::Write, MemAttrs::DEBUG)
                .is_err()
        );
        assert!(machine.take().is_none());
    }

    #[test]
    fn a_snapshot_mid_count_fires_at_the_same_tick() {
        let (saved, _m) = realized();
        tickin::drive(&*saved.regs, true);
        write(&saved, SCRATCH0 + 4 * 4, MAGIC);
        sdk_enable(&saved, 3);
        run(&saved, 1234);

        let (restored, machine) = realized();
        tickin::drive(&*restored.regs, false);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&saved) + 3000 - 1234)
        );
        run(&restored, 3000 - 1234 - 1);
        assert!(machine.take().is_none());
        run(&restored, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm));

        // And one taken between the event and the reset still knows why.
        let (third, _m3) = realized();
        crate::dev::rp2::round_trip(&restored, &third);
        Device::reset(&third, ResetKind::Warm);
        assert_eq!(read(&third, REASON), REASON_TIMER);
        assert_eq!(read(&third, SCRATCH0 + 4 * 4), MAGIC);
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("regs").is_some());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(RESET_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(dev.connect("irq", WireSource::new(wire, ids.alloc())).is_err());
        assert!(dev.sink("enable", &[ids.alloc()]).is_some());
    }
