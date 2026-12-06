    use super::super::timer::probe::watch;
    use super::*;
    use crate::core::device::Deferred;
    use crate::core::hosts::HostObjects;
    use crate::core::space::RequesterId;

    fn read(dev: &Wdt, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn peek(dev: &Wdt, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEBUG).unwrap();
        u32::from_le_bytes(b)
    }

    fn write(dev: &Wdt, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Wdt, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// The SDK's `wdt_init` after its sysctl calls: interrupt mode, `TOP`
    /// in both fields, then `wdt_enable`.
    fn sdk_start(dev: &Wdt, top: u32) {
        let cr = read(dev, CR);
        write(dev, CR, (cr & !CR_RMOD_INTERRUPT) | CR_RMOD_INTERRUPT);
        write(dev, TORR, (top << 4) | top);
        write(dev, CRR, RESTART_KEY);
        let cr = read(dev, CR);
        write(dev, CR, cr | CR_ENABLE);
    }

    fn realized() -> (Wdt, Arc<MachineReset>) {
        let dev = Wdt::default();
        let hosts = HostObjects::new();
        let mut deferred = Deferred::new();
        let mut ctx = RealizeCtx::new("wdt", RequesterId::default(), &mut deferred, &hosts);
        Device::realize(&dev, &mut ctx).unwrap();
        (dev, MachineReset::open(&hosts).unwrap())
    }

    #[test]
    fn a_timeout_interrupts_and_the_next_resets_the_machine() {
        let (dev, machine) = realized();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_start(&dev, 0);
        let p = period(0);
        assert_eq!(read(&dev, CCVR), (p - 1) as u32);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + p)
        );
        run(&dev, p - 1);
        assert!(!irq.is_high());
        run(&dev, 1);
        assert!(irq.is_high(), "the first timeout interrupts");
        assert_eq!(read(&dev, STAT), 1);
        assert_eq!(machine.take(), None);
        run(&dev, p - 1);
        assert_eq!(machine.take(), None);
        run(&dev, 1);
        assert_eq!(machine.take(), Some(ResetKind::Warm), "the second resets");
        assert!(!irq.is_high());
        assert_eq!(read(&dev, CR), 0, "and the watchdog with it");
        assert_eq!(Device::next_event_tick(&dev), None);
    }

    #[test]
    fn the_restart_key_postpones_the_timeout_and_a_wrong_key_does_not() {
        let (dev, machine) = realized();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_start(&dev, 1);
        let p = period(1);
        run(&dev, p - 10);
        write(&dev, CRR, 0x75);
        write(&dev, CRR, 0x76 << 8);
        assert_eq!(read(&dev, CCVR), 9, "a wrong key changes nothing");
        // `wdt_feed`.
        write(&dev, CRR, RESTART_KEY);
        assert_eq!(read(&dev, CCVR), (p - 1) as u32);
        run(&dev, p - 1);
        assert!(!irq.is_high());
        run(&dev, 1);
        assert!(irq.is_high());
        // Feeding also clears the interrupt.
        write(&dev, CRR, RESTART_KEY);
        assert!(!irq.is_high());
        run(&dev, p);
        assert!(irq.is_high());
        // `wdt_clear_interrupt`: eoi = eoi. The counter is not restarted.
        let eoi = read(&dev, EOI);
        write(&dev, EOI, eoi);
        assert!(!irq.is_high());
        run(&dev, p);
        assert!(irq.is_high());
        assert_eq!(machine.take(), None);
    }

    #[test]
    fn reset_mode_resets_at_the_first_timeout_through_the_pin() {
        let dev = Wdt::default();
        let (_w, reset) = watch(&dev, RESET_PIN);
        write(&dev, TORR, 0x20);
        write(&dev, CR, CR_ENABLE);
        // `TOP_INIT` sets the first period.
        let p = period(2);
        run(&dev, p - 1);
        assert_eq!(reset.rises(), 0);
        run(&dev, 1);
        assert_eq!(reset.rises(), 1);
        assert!(!reset.is_high(), "a pulse");
    }

    #[test]
    fn a_stopped_watchdog_does_not_count() {
        let (dev, machine) = realized();
        sdk_start(&dev, 0);
        run(&dev, 100);
        // `wdt_stop`.
        write(&dev, CRR, RESTART_KEY);
        let cr = read(&dev, CR);
        write(&dev, CR, cr & !CR_ENABLE);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1 << 30);
        assert_eq!(machine.take(), None);
    }

    #[test]
    fn debug_reads_have_no_side_effects() {
        let dev = Wdt::default();
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_start(&dev, 0);
        run(&dev, period(0));
        assert!(irq.is_high());
        assert_eq!(peek(&dev, EOI), 0);
        assert!(irq.is_high());
        assert_eq!(peek(&dev, STAT), 1);
        assert_eq!(peek(&dev, COMP_TYPE), TYPE);
        assert_eq!(peek(&dev, PROT_LEVEL), PROT_LEVEL_RESET);
        assert!(
            dev.regs
                .write(CRR, &[0x76, 0, 0, 0], MemAttrs::DEBUG)
                .is_err()
        );
        read(&dev, EOI);
        assert!(!irq.is_high());
    }

    #[test]
    fn a_snapshot_mid_countdown_times_out_at_the_same_tick() {
        let saved = Wdt::default();
        sdk_start(&saved, 0);
        run(&saved, 1000);
        let restored = Wdt::default();
        let (_w, irq) = watch(&restored, IRQ_PIN);
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::RESET);
        let left = period(0) - 1000;
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&restored) + left)
        );
        run(&restored, left - 1);
        assert!(!irq.is_high());
        run(&restored, 1);
        assert!(irq.is_high());
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(RESET_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        assert!(Wdt::new(&Props::new().with("top", 3u64)).is_err());
    }
