    use super::*;
    use crate::dev::rp2::tickin::probe::watch;

    const CORE0: MemAttrs = MemAttrs {
        secure: true,
        privileged: true,
        ..MemAttrs::DEFAULT
    };

    fn rd(dev: &Mtime, sio_offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs
            .read(sio_offset - SIO_OFFSET, &mut b, CORE0)
            .unwrap();
        u32::from_le_bytes(b)
    }

    fn rd_as(dev: &Mtime, sio_offset: u64, attrs: MemAttrs) -> u32 {
        let mut b = [0u8; 4];
        dev.regs
            .read(sio_offset - SIO_OFFSET, &mut b, attrs)
            .unwrap();
        u32::from_le_bytes(b)
    }

    fn wr_as(dev: &Mtime, sio_offset: u64, value: u32, attrs: MemAttrs) {
        dev.regs
            .write(sio_offset - SIO_OFFSET, &value.to_le_bytes(), attrs)
            .unwrap();
    }

    fn wr(dev: &Mtime, sio_offset: u64, value: u32) {
        wr_as(dev, sio_offset, value, CORE0);
    }

    fn run(dev: &Mtime, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `riscv_timer_get_mtime`: high, low, high again.
    fn mtime(dev: &Mtime) -> u64 {
        loop {
            let hi = rd(dev, 0x1b4);
            let lo = rd(dev, 0x1b0);
            if rd(dev, 0x1b4) == hi {
                return (u64::from(hi) << 32) | u64::from(lo);
            }
        }
    }

    /// `riscv_timer_set_mtimecmp`: all ones low, the high half, the low.
    fn set_cmp(dev: &Mtime, attrs: MemAttrs, value: u64) {
        wr_as(dev, 0x1b8, u32::MAX, attrs);
        wr_as(dev, 0x1bc, (value >> 32) as u32, attrs);
        wr_as(dev, 0x1b8, value as u32, attrs);
    }

    fn two_cores() -> (Mtime, MemAttrs) {
        let dev = Mtime::default();
        assert!(dev.attach_processor(0, RequesterId(1)));
        assert!(dev.attach_processor(1, RequesterId(2)));
        assert!(!dev.attach_processor(0, RequesterId(2)), "one core each");
        let core1 = MemAttrs {
            requester: RequesterId(2),
            ..CORE0
        };
        (dev, core1)
    }

    /// The timer is only in the Secure SIO: the Non-secure one reads zero
    /// here and ignores a write.
    #[test]
    fn non_secure_code_finds_no_timer() {
        let dev = Mtime::default();
        let ns = CORE0.with_secure(false);
        assert_eq!(rd_as(&dev, 0x1a4, ns), 0);
        assert_eq!(rd_as(&dev, 0x1b8, ns), 0);
        wr_as(&dev, 0x1b8, 5, ns);
        assert_eq!(rd(&dev, 0x1b8), u32::MAX);
    }

    /// `FORCE_CORE_NS.CORE1` makes core 1 Non-secure to the SIO whatever
    /// its own state: it finds no timer either, and core 0 still does.
    #[test]
    fn the_core_force_core_ns_names_finds_no_timer() {
        use crate::core::space::RequesterId;
        let dev = Mtime::default();
        let bank = PinBank::bank0(30);
        dev.attach_bank(Arc::clone(&bank));
        let core1 = CORE0.with_requester(RequesterId(7));
        wr(&dev, 0x1b8, 5);
        assert_eq!(rd_as(&dev, 0x1b8, core1), 5, "not forced yet");
        bank.set_security(0, RequesterId(7));
        assert_eq!(rd_as(&dev, 0x1b8, core1), 0);
        wr_as(&dev, 0x1b8, 9, core1);
        assert_eq!(rd(&dev, 0x1b8), 5, "its write went nowhere");
        assert_eq!(rd_as(&dev, 0x1b8, CORE0.with_requester(RequesterId(6))), 5);
        bank.set_security(0, RequesterId::ANONYMOUS);
        assert_eq!(rd_as(&dev, 0x1b8, core1), 5);
    }

    #[test]
    fn reset_values_and_the_counter_counting_its_tick() {
        let dev = Mtime::default();
        assert_eq!(rd(&dev, 0x1a4), 0xd);
        assert_eq!((rd(&dev, 0x1b8), rd(&dev, 0x1bc)), (u32::MAX, u32::MAX));
        assert_eq!(mtime(&dev), 0);
        run(&dev, 1000);
        assert_eq!(mtime(&dev), 1000, "an unwired tick runs");
        // EN clear stops it, and it goes on from there.
        wr(&dev, 0x1a4, 0xc);
        run(&dev, 500);
        assert_eq!(mtime(&dev), 1000);
        wr(&dev, 0x1a4, 0xd);
        run(&dev, 7);
        assert_eq!(mtime(&dev), 1007);
        // Writes replace a half at a time, and the count carries.
        wr(&dev, 0x1b0, 0xffff_fff0);
        wr(&dev, 0x1b4, 5);
        run(&dev, 0x20);
        assert_eq!(mtime(&dev), 0x6_0000_0010);
        // A byte write is replicated.
        dev.regs.write(MTIME_CTRL, &[0x0c], CORE0).unwrap();
        assert_eq!(rd(&dev, 0x1a4), 0xc);
    }

    #[test]
    fn a_wired_tick_gates_the_counter() {
        let dev = Mtime::default();
        tickin::drive(&*dev.regs, false);
        run(&dev, 100);
        assert_eq!(mtime(&dev), 0, "no tick, no count");
        tickin::drive(&*dev.regs, true);
        run(&dev, 100);
        assert_eq!(mtime(&dev), 100);
    }

    #[test]
    fn each_core_has_its_comparator_and_its_line() {
        let (dev, core1) = two_cores();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");
        assert!(!irq0.is_high() && !irq1.is_high());
        set_cmp(&dev, CORE0, 100);
        set_cmp(&dev, core1, 250);
        assert_eq!(rd(&dev, 0x1b8), 100);
        assert_eq!(rd_as(&dev, 0x1b8, core1), 250);
        assert_eq!(Device::next_event_tick(&dev), Some(100));
        Device::advance_to(&dev, 99);
        assert!(!irq0.is_high());
        Device::advance_to(&dev, 100);
        assert!(irq0.is_high(), "MTIME >= MTIMECMP, on the tick");
        assert!(!irq1.is_high());
        assert_eq!(Device::next_event_tick(&dev), Some(250));
        Device::advance_to(&dev, 250);
        assert!(irq1.is_high());
        // Moving the comparator ahead drops the line: it is a level.
        set_cmp(&dev, CORE0, 1000);
        assert!(!irq0.is_high());
        // A comparator out of reach is looked at again after 2^32 counts.
        set_cmp(&dev, core1, u64::MAX);
        assert_eq!(Device::next_event_tick(&dev), Some(1000));
        set_cmp(&dev, CORE0, u64::MAX);
        assert_eq!(Device::next_event_tick(&dev), Some(250 + (1 << 32)));
        // The all-ones-first sequence never makes a spurious match.
        assert_eq!(irq0.rises(), 1);
    }

    #[test]
    fn a_snapshot_resumes_the_count_and_the_comparators() {
        let (saved, core1) = two_cores();
        set_cmp(&saved, CORE0, 5000);
        set_cmp(&saved, core1, 7000);
        run(&saved, 1234);
        let (restored, _) = two_cores();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        let after = *restored.regs.state.lock();
        assert_eq!(before, after);
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
    }

    #[test]
    fn the_restart_strobe_and_a_reset_restore_the_reset_values() {
        let dev = Mtime::default();
        wr(&dev, 0x1a4, 0x3);
        set_cmp(&dev, CORE0, 10);
        run(&dev, 50);
        Strobed::strobe(&*dev.regs, 0);
        assert_eq!(rd(&dev, 0x1a4), 0xd);
        assert_eq!(mtime(&dev), 0);
        assert_eq!(rd(&dev, 0x1b8), u32::MAX);
        run(&dev, 3);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(mtime(&dev), 0);
    }

    #[test]
    fn the_class_agrees_with_its_schema() {
        let schema = &schemas()[0];
        assert!(schema.port_named("irq1").is_some());
        assert!(schema.port_named(tickin::ENABLE_PIN).is_some());
        let mut registry = crate::core::Registry::new();
        register(&mut registry).unwrap();
    }
