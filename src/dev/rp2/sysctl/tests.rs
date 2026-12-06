    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::pins::FUNCSEL_NULL;
    use crate::dev::rp2::resetin::testkit as line;

    #[test]
    fn the_resets_line_reaches_busctrl_and_tbman_and_no_other_kind() {
        for kind in [Kind::Accessctrl, Kind::GlitchDetector] {
            assert!(Sysctl::with_kind(kind).sink("reset", &[]).is_none());
        }
        let rd = |dev: &Sysctl, offset: u64| {
            let mut word = [0u8; 4];
            Aliased(Arc::clone(&dev.regs))
                .read(offset, &mut word, MemAttrs::DEFAULT)
                .unwrap();
            u32::from_le_bytes(word)
        };
        let wr = |dev: &Sysctl, offset: u64, value: u32| {
            Aliased(Arc::clone(&dev.regs))
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };

        let bus = Sysctl::with_kind(Kind::Busctrl);
        wr(&bus, BUS_PRIORITY, 0x1111);
        let pin = line::wire(&bus);
        // Held: deaf, and the registers are already back.
        assert_eq!(rd(&bus, BUS_PRIORITY_ACK), 0);
        wr(&bus, BUS_PRIORITY, 0x0101);
        line::set(&pin, false);
        assert_eq!(rd(&bus, BUS_PRIORITY), 0);
        assert_eq!(rd(&bus, BUS_PRIORITY_ACK), 1);
        assert_eq!(rd(&bus, BUS_PERFCTR0 + 4), BUS_PERFSEL_RESET);
        wr(&bus, BUS_PRIORITY, 0x0101);
        line::pulse(&pin);
        assert_eq!(rd(&bus, BUS_PRIORITY), 0);

        let tbman = Sysctl::with_kind(Kind::Tbman);
        let pin = line::wire(&tbman);
        assert_eq!(rd(&tbman, TBMAN_PLATFORM), 0, "held in reset");
        line::set(&pin, false);
        assert_eq!(rd(&tbman, TBMAN_PLATFORM), TBMAN_PLATFORM_ASIC);
    }

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    fn read(dev: &Sysctl, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn try_write(dev: &Sysctl, offset: u64, value: u32) -> MemResult {
        Aliased(Arc::clone(&dev.regs)).write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
    }

    fn write(dev: &Sysctl, offset: u64, value: u32) {
        try_write(dev, offset, value).unwrap();
    }

    #[test]
    fn accessctrl_reset_values() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        assert_eq!(read(&dev, AC_LOCK), 0x4);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0);
        assert_eq!(read(&dev, AC_CFGRESET), 0);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(read(&dev, AC_GPIO_NSMASK1), 0);
        // Spot checks against accessctrl.h, one per run of the table.
        for (offset, value) in [
            (0x14, 0xff), // ROM
            (0x40, 0xff), // SRAM9
            (0x44, 0xfc), // DMA
            (0x54, 0xfc), // PIO2
            (0x58, 0xb8), // CORESIGHT_TRACE
            (0x5c, 0xb8), // CORESIGHT_PERIPH
            (0x60, 0xff), // SYSINFO
            (0x64, 0xfc), // RESETS
            (0xa0, 0xfc), // UART0
            (0xac, 0xfc), // TBMAN
            (0xb0, 0xb8), // POWMAN
            (0xb4, 0xb8), // TRNG
            (0xb8, 0xf8), // SHA256
            (0xbc, 0xb8), // SYSCFG
            (0xe4, 0xb8), // XIP_QMI
            (0xe8, 0xf8), // XIP_AUX
        ] {
            assert_eq!(read(&dev, offset), value, "reset of {offset:#x}");
        }
        assert_eq!(read(&dev, 0xec), 0);
        assert_eq!(AC_RESETS.iter().map(|r| r.0).sum::<usize>(), 54);
    }

    #[test]
    fn accessctrl_needs_the_password_and_faults_without_it() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        // No password: a bus fault and no change, plainly or through an alias.
        assert_eq!(try_write(&dev, 0xa0, 0x0000_00ff), Err(BusError::BadAccess));
        assert_eq!(
            try_write(&dev, SET + 0xa0, 0xacc0_0003),
            Err(BusError::BadAccess)
        );
        assert_eq!(read(&dev, 0xa0), 0xfc);
        // A byte write is replicated and can never carry it.
        assert_eq!(
            Aliased(Arc::clone(&dev.regs)).write(0xa0, &[0xff], MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        // With it: only the low 8 bits exist.
        write(&dev, 0xa0, 0xacce_ffff);
        assert_eq!(read(&dev, 0xa0), 0xff);
        write(&dev, CLR + 0xa0, 0xacce_0003);
        assert_eq!(read(&dev, 0xa0), 0xfc);
        write(&dev, SET + 0xa0, 0xacce_0002);
        assert_eq!(read(&dev, 0xa0), 0xfe);
        write(&dev, XOR + 0xa0, 0xacce_00ff);
        assert_eq!(read(&dev, 0xa0), 0x01);
        // GPIO_NSMASK0/1 are the exception: no password, all 32 bits.
        write(&dev, AC_GPIO_NSMASK0, 0x1234_5678);
        write(&dev, AC_GPIO_NSMASK1, 0xffff_ffff);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0x1234_5678);
        assert_eq!(read(&dev, AC_GPIO_NSMASK1), 0xff00_ffff);
        write(&dev, AC_FORCE_CORE_NS, 0xacce_ffff);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0x2);
    }

    /// Datasheet §10.6, with `enforce`: who may write the block.
    #[test]
    fn accessctrl_writes_are_for_secure_privileged_code() {
        let dev = Sysctl::build(Kind::Accessctrl, true);
        let block = Aliased(Arc::clone(&dev.regs));
        let put = |offset: u64, value: u32, secure: bool, privileged: bool| {
            let attrs = MemAttrs::DEFAULT
                .with_secure(secure)
                .with_privileged(privileged);
            block.write(offset, &value.to_le_bytes(), attrs)
        };
        // Secure, privileged: as ever.
        assert_eq!(put(0xa0, 0xacce_00fe, true, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Unprivileged, in either state: a bus fault and no change.
        assert_eq!(put(0xa0, 0xacce_0000, true, false), Err(BusError::BadAccess));
        assert_eq!(put(0xa0, 0xacce_0000, false, false), Err(BusError::BadAccess));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Non-secure, privileged: only NSU moves, because NSP is set.
        assert_eq!(put(0xa0, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xff);
        assert_eq!(put(0xa0, 0xacce_0000, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // With NSP clear it does not.
        assert_eq!(put(0xa4, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa4), 0xfc);
        // And nothing else is Non-secure-writable.
        assert_eq!(put(AC_GPIO_NSMASK0, 0xffff_ffff, false, true), Ok(()));
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(put(AC_CFGRESET, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Reads are open to everyone.
        let mut buf = [0u8; 4];
        assert_eq!(block.read(0xa0, &mut buf, MemAttrs::DEFAULT), Ok(()));
        assert_eq!(u32::from_le_bytes(buf), 0xfe);
    }

    #[test]
    fn accessctrl_cfgreset_spares_lock_and_force_core_ns() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        write(&dev, 0x14, 0xacce_0000);
        write(&dev, 0xe8, 0xacce_0000);
        write(&dev, AC_GPIO_NSMASK0, 0xffff_ffff);
        write(&dev, AC_FORCE_CORE_NS, 0xacce_0002);
        write(&dev, AC_LOCK, 0xacce_0002);
        // Without the password CFGRESET faults and resets nothing.
        assert_eq!(try_write(&dev, AC_CFGRESET, 1), Err(BusError::BadAccess));
        assert_eq!(read(&dev, 0x14), 0);
        // The boot ROM's first write.
        write(&dev, AC_CFGRESET, 0xacce_0001);
        assert_eq!(read(&dev, AC_CFGRESET), 0);
        assert_eq!(read(&dev, 0x14), 0xff);
        assert_eq!(read(&dev, 0xe8), 0xf8);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0x2);
        assert_eq!(read(&dev, AC_LOCK), 0x6);
    }

    #[test]
    fn accessctrl_lock_bits_only_ever_set() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        write(&dev, AC_LOCK, 0xacce_0001);
        assert_eq!(read(&dev, AC_LOCK), 0x5);
        write(&dev, AC_LOCK, 0xacce_0008);
        assert_eq!(read(&dev, AC_LOCK), 0xd);
        write(&dev, CLR + AC_LOCK, 0xacce_000f);
        assert_eq!(read(&dev, AC_LOCK), 0xd);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(read(&dev, AC_LOCK), 0x4);
    }

    #[test]
    fn dma_channels_below_a_peripherals_least_level_lose_its_requests() {
        // §10.6.2.2, with the levels a `SECCFG_CHn` encodes: NSU 0, NSP 1,
        // SU 2, SP 3.
        assert_eq!(least_level(0xff), 0);
        assert_eq!(least_level(0xfc), 2, "SP and SU");
        assert_eq!(least_level(0xb8), 3, "SP alone");
        assert_eq!(least_level(0x01), 4, "NSU ignored without NSP");
        assert_eq!(least_level(0x06), 1, "SU ignored without SP");
        assert_eq!(least_level(0x00), 4, "nobody");
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        let dreqs = Arc::new(DreqSecurity::open());
        dev.attach_dreqs(Arc::clone(&dreqs));
        // At reset UART0 is Secure-only (SP, SU): a Secure channel sees
        // DREQ_UART0_TX, a Non-secure one does not; SHA-256 is SP alone.
        assert!(dreqs.connected(0x3, 28) && dreqs.connected(0x2, 28));
        assert!(!dreqs.connected(0x1, 28) && !dreqs.connected(0x0, 28));
        assert!(dreqs.connected(0x3, 54) && !dreqs.connected(0x2, 54));
        // UART0 opened to Non-secure privileged code: NSP channels too.
        write(&dev, 0xa0, 0xacce_00fe);
        assert!(dreqs.connected(0x1, 28) && dreqs.connected(0x1, 29));
        assert!(!dreqs.connected(0x0, 28));
        assert!(!dreqs.connected(0x1, 30), "UART1 is still Secure");
        // PWM opened to everyone: all twelve wrap requests, every level.
        write(&dev, 0x8c, 0xacce_00ff);
        assert!((32..44).all(|n| dreqs.connected(0x0, n)));
        // Timers and the permanent request have no peripheral.
        assert!(dreqs.connected(0x0, 0x3b) && dreqs.connected(0x0, 0x3f));
    }

    #[test]
    fn busctrl_acknowledges_at_once_and_counts_nothing() {
        let dev = Sysctl::with_kind(Kind::Busctrl);
        assert_eq!(read(&dev, BUS_PRIORITY), 0);
        assert_eq!(read(&dev, BUS_PRIORITY_ACK), 1);
        assert_eq!(read(&dev, BUS_PERFCTR_EN), 0);
        for n in 0..4 {
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n), 0);
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n + 4), 0x1f);
        }
        for offset in (0..=0x2c).step_by(4) {
            write(&dev, offset, 0xffff_ffff);
        }
        assert_eq!(read(&dev, BUS_PRIORITY), 0x1111);
        assert_eq!(read(&dev, BUS_PRIORITY_ACK), 1);
        assert_eq!(read(&dev, BUS_PERFCTR_EN), 1);
        for n in 0..4 {
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n), 0);
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n + 4), 0x7f);
        }
        assert_eq!(read(&dev, 0x2c), 0);
    }

    #[test]
    fn tbman_reports_an_asic() {
        let dev = Sysctl::with_kind(Kind::Tbman);
        assert_eq!(read(&dev, TBMAN_PLATFORM), 1);
        write(&dev, TBMAN_PLATFORM, 0xffff_ffff);
        assert_eq!(read(&dev, TBMAN_PLATFORM), 1);
        assert_eq!(read(&dev, 0x4), 0);
    }

    #[test]
    fn the_glitch_detector_stores_locks_and_only_triggers_when_forced() {
        let dev = Sysctl::with_kind(Kind::GlitchDetector);
        assert_eq!(read(&dev, GD_ARM), 0x5bad);
        for offset in [GD_DISARM, GD_SENSITIVITY, GD_LOCK, GD_TRIG_STATUS] {
            assert_eq!(read(&dev, offset), 0);
        }
        write(&dev, GD_ARM, 0xffff_0000);
        write(&dev, GD_DISARM, 0xffff_dcaf);
        write(&dev, GD_SENSITIVITY, 0xffff_ffff);
        assert_eq!(read(&dev, GD_ARM), 0);
        assert_eq!(read(&dev, GD_DISARM), 0xdcaf);
        assert_eq!(read(&dev, GD_SENSITIVITY), 0xff00_ffff);
        // TRIG_FORCE sets TRIG_STATUS and reads zero; WC clears exactly the
        // bits written, plainly or through the CLR alias.
        write(&dev, GD_TRIG_FORCE, 0xff);
        assert_eq!(read(&dev, GD_TRIG_FORCE), 0);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xf);
        write(&dev, GD_TRIG_STATUS, 0x1);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xe);
        write(&dev, CLR + GD_TRIG_STATUS, 0x2);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xc);
        write(&dev, SET + GD_TRIG_STATUS, 0x4);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xc);
        // LOCK freezes the configuration, itself included.
        write(&dev, GD_LOCK, 0x1ff);
        assert_eq!(read(&dev, GD_LOCK), 0xff);
        write(&dev, GD_ARM, 0x5bad);
        write(&dev, GD_LOCK, 0);
        assert_eq!(read(&dev, GD_ARM), 0);
        assert_eq!(read(&dev, GD_LOCK), 0xff);
    }

    #[test]
    fn snapshots_round_trip_to_identical_state() {
        for kind in [
            Kind::Accessctrl,
            Kind::Busctrl,
            Kind::Tbman,
            Kind::GlitchDetector,
        ] {
            let saved = Sysctl::with_kind(kind);
            // Disturb every register the block has, password included.
            for offset in (0..0xec).step_by(4) {
                let _ = try_write(&saved, offset, 0xacce_0055 ^ (offset as u32) << 8);
            }
            if kind == Kind::Accessctrl {
                write(&saved, AC_GPIO_NSMASK0, 0xdead_beef);
            }
            let restored = Sysctl::with_kind(kind);
            crate::dev::rp2::round_trip(&saved, &restored);
            let before = *saved.regs.words.lock();
            assert_eq!(before, *restored.regs.words.lock(), "{kind:?}");
            if kind != Kind::Tbman {
                assert_ne!(before, kind.power_on(), "{kind:?}");
            }
            Device::reset(&saved, ResetKind::Cold);
            assert_eq!(*saved.regs.words.lock(), kind.power_on(), "{kind:?}");
        }
    }

    // -- the bus filters -----------------------------------------------------

    use crate::core::space::AccessConstraints;
    use crate::core::value::Width;

    const UART0: u64 = 0x4007_0000;
    const TIMER0: u64 = 0x400b_0000;
    const POWMAN: u64 = 0x4010_0000;
    const BOOTRAM: u64 = 0x400e_0000;
    const OTP_DATA: u64 = 0x4013_0000;
    const AC_UART0: u64 = 0xa0;
    const AC_TIMER0: u64 = 0x98;
    const AC_POWMAN: u64 = 0xb0;
    const AC_OTP: u64 = 0xa8;
    const CORE0: RequesterId = RequesterId(11);
    const CORE1: RequesterId = RequesterId(12);
    const DMA: RequesterId = RequesterId(40);

    /// A peripheral that counts what reaches it.
    #[derive(Debug, Default)]
    struct Port(AtomicU64);

    impl MemOps for Port {
        fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
            self.0.fetch_add(1, Ordering::Relaxed);
            dst.fill(0);
            Ok(())
        }

        fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
            self.0.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }

        fn constraints(&self) -> AccessConstraints {
            AccessConstraints::IO
        }
    }

    /// ACCESSCTRL over a space with a few of its destinations in it.
    struct Board {
        space: Arc<AddressSpace>,
        dev: Sysctl,
        uart: Arc<Port>,
    }

    fn board() -> Board {
        board_with(|_| {})
    }

    /// [`board`], with whatever `more` maps beside the peripherals mapped
    /// before ACCESSCTRL is given the space, as a machine file has it.
    fn board_with(more: impl FnOnce(&mut crate::core::space::TopologyGuard<'_>)) -> Board {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let dev = Sysctl::enforcing();
        let uart = Arc::new(Port::default());
        {
            let mut t = space.topology();
            more(&mut t);
            t.map(Region::io("uart0", 0x4000, uart.clone()), UART0)
                .unwrap();
            for base in [TIMER0, POWMAN, BOOTRAM, OTP_DATA, 0x4015_8000] {
                t.map(Region::io("port", 0x4000, Arc::new(Port::default())), base)
                    .unwrap();
            }
            t.map(Arc::clone(&dev.region), 0x4006_0000).unwrap();
        }
        dev.attach_masters([CORE0, CORE1], DMA);
        dev.attach_space(&space);
        Board { space, dev, uart }
    }

    const fn attrs(secure: bool, privileged: bool) -> MemAttrs {
        MemAttrs::DEFAULT
            .with_secure(secure)
            .with_privileged(privileged)
            .with_requester(CORE0)
    }
    const SP: MemAttrs = attrs(true, true);
    const SU: MemAttrs = attrs(true, false);
    const NSP: MemAttrs = attrs(false, true);
    const NSU: MemAttrs = attrs(false, false);

    impl Board {
        fn reaches(&self, addr: u64, attrs: MemAttrs) -> bool {
            self.space.read(addr, Width::U32, attrs).is_ok()
        }

        /// The four states, most privileged first.
        fn states(&self, addr: u64) -> [bool; 4] {
            [SP, SU, NSP, NSU].map(|a| self.reaches(addr, a))
        }

        /// A Secure, privileged write of a bus access register from core 0,
        /// outside any access — so the filters follow at once.
        fn set(&self, register: u64, value: u32) {
            Aliased(Arc::clone(&self.dev.regs))
                .write(register, &(0xacce_0000 | value).to_le_bytes(), SP)
                .unwrap();
        }
    }

    #[test]
    fn the_bus_filters_come_up_at_the_reset_permissions() {
        let b = board();
        // 0xfc: Secure only, from anybody.
        assert_eq!(b.states(UART0), [true, true, false, false]);
        assert_eq!(b.states(OTP_DATA), [true, true, false, false]);
        // 0xb8: Secure and privileged, and not the DMA.
        assert_eq!(b.states(POWMAN), [true, false, false, false]);
        assert!(!b.reaches(POWMAN, SP.with_requester(DMA)));
        assert!(b.reaches(UART0, SP.with_requester(DMA)));
        assert!(b.reaches(UART0, SP.with_requester(CORE1)));
        // The boot RAM is Secure-only with no register to say so.
        assert_eq!(b.states(BOOTRAM), [true, true, false, false]);
        // A destination with no register is not filtered, and neither is
        // ACCESSCTRL itself, which everybody may read.
        assert_eq!(b.states(0x4015_8000), [true; 4]);
        assert_eq!(b.states(0x4006_0000 + AC_UART0), [true; 4]);
        // A refused access never reached the peripheral.
        let before = b.uart.0.load(Ordering::Relaxed);
        assert_eq!(
            b.space.write(UART0, Width::U32, 0x55, NSP),
            Err(BusError::BadAccess)
        );
        assert_eq!(b.uart.0.load(Ordering::Relaxed), before);
    }

    #[test]
    fn a_bus_access_register_admits_exactly_what_its_bits_say() {
        let b = board();
        // The whole byte, one bit at a time below `SP` and `NSP`.
        b.set(AC_UART0, 0xff);
        assert_eq!(b.states(UART0), [true; 4]);
        b.set(AC_UART0, 0xfe);
        assert_eq!(b.states(UART0), [true, true, true, false]);
        b.set(AC_UART0, 0xfa);
        assert_eq!(b.states(UART0), [true, false, true, false]);
        // `SU` and `NSU` are in addition to `SP` and `NSP`.
        b.set(AC_UART0, 0xf5);
        assert_eq!(b.states(UART0), [false; 4]);
        b.set(AC_UART0, 0xf2);
        assert_eq!(b.states(UART0), [false, false, true, false]);
        // One register, one destination.
        assert_eq!(b.states(TIMER0), [true, true, false, false]);

        // The managers.
        b.set(AC_UART0, 0xff & !AC_CORE1);
        assert!(b.reaches(UART0, SP));
        assert!(!b.reaches(UART0, SP.with_requester(CORE1)));
        assert!(b.reaches(UART0, SP.with_requester(DMA)));
        b.set(AC_UART0, 0xff & !(AC_CORE0 | AC_DMA));
        assert!(!b.reaches(UART0, SP));
        assert!(!b.reaches(UART0, NSU.with_requester(DMA)));
        assert!(b.reaches(UART0, SU.with_requester(CORE1)));
        // The debugger has a bit, and is otherwise Secure and privileged.
        assert!(b.reaches(UART0, MemAttrs::DEBUG));
        b.set(AC_UART0, 0xff & !AC_DBG);
        assert!(!b.reaches(UART0, MemAttrs::DEBUG));
        assert!(b.reaches(UART0, SP));

        // OTP's register covers the control block and the data aliases.
        b.set(AC_OTP, 0xff);
        assert_eq!(b.states(OTP_DATA), [true; 4]);

        // CFGRESET puts the filters back with the registers.
        b.set(AC_CFGRESET, 1);
        assert_eq!(b.states(UART0), [true, true, false, false]);
        assert_eq!(b.states(OTP_DATA), [true, true, false, false]);
    }

    /// The Non-secure side grants its own unprivileged code, and the filter
    /// follows that write too.
    #[test]
    fn non_secure_code_opens_its_peripheral_to_unprivileged_code() {
        let b = board();
        b.set(AC_TIMER0, 0xfe);
        assert_eq!(b.states(TIMER0), [true, true, true, false]);
        Aliased(Arc::clone(&b.dev.regs))
            .write(AC_TIMER0, &0xacce_0001u32.to_le_bytes(), NSP)
            .unwrap();
        assert_eq!(read(&b.dev, AC_TIMER0), 0xff);
        assert_eq!(b.states(TIMER0), [true; 4]);
    }

    /// FORCE_CORE_NS keeps core 1 out of whatever Non-secure code is kept
    /// out of, whatever state core 1 says it is in.
    #[test]
    fn force_core_ns_shuts_core_1_out_of_secure_peripherals() {
        let b = board();
        let core1 = SP.with_requester(CORE1);
        assert!(b.reaches(UART0, core1));
        b.set(AC_FORCE_CORE_NS, AC_FORCE_CORE1);
        assert!(!b.reaches(UART0, core1));
        assert!(b.reaches(UART0, SP), "core 0 is as it was");
        b.set(AC_UART0, 0xfe);
        assert!(b.reaches(UART0, core1), "granted to Non-secure, privileged");
        // And its writes to ACCESSCTRL are a Non-secure master's: ignored.
        Aliased(Arc::clone(&b.dev.regs))
            .write(AC_TIMER0, &0xacce_00ffu32.to_le_bytes(), core1)
            .unwrap();
        assert_eq!(read(&b.dev, AC_TIMER0), 0xfc);
        // CFGRESET does not undo it.
        b.set(AC_CFGRESET, 1);
        assert!(!b.reaches(UART0, core1));
    }

    #[test]
    fn a_locked_master_is_ignored_and_the_dma_always_faults() {
        let b = board();
        let regs = Aliased(Arc::clone(&b.dev.regs));
        let put = |attrs: MemAttrs| regs.write(AC_UART0, &0xacce_00ffu32.to_le_bytes(), attrs);
        // The DMA may never write the block, at any level.
        assert_eq!(put(SP.with_requester(DMA)), Err(BusError::BadAccess));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
        // Lock core 1 out: its write is taken without complaint and does
        // nothing, core 0's still lands.
        b.set(AC_LOCK, AC_LOCK_CORE1);
        assert_eq!(put(SP.with_requester(CORE1)), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
        assert_eq!(b.states(UART0), [true, true, false, false]);
        // An unprivileged write is still a fault, and so is the DMA's.
        assert_eq!(put(SU.with_requester(CORE1)), Err(BusError::BadAccess));
        assert_eq!(put(SP.with_requester(DMA)), Err(BusError::BadAccess));
        assert_eq!(put(SP), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xff);
        // The debugger's bit is its own.
        b.set(AC_LOCK, AC_LOCK_DEBUG);
        b.set(AC_UART0, 0xfc);
        assert_eq!(put(MemAttrs::DEBUG), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
    }

    /// A write made through the space cannot retopologise it: the change is
    /// owed, the block asks for an event, and the next advance makes it.
    #[test]
    fn a_write_through_the_space_takes_effect_at_the_next_advance() {
        let b = board();
        assert!(Device::is_lazy(&b.dev));
        assert_eq!(Device::next_event_tick(&b.dev), None);
        {
            let view = b.space.view();
            view.write(0x4006_0000 + AC_UART0, Width::U32, 0xacce_00ff, SP)
                .unwrap();
            // Still as it was while the access is in flight.
            assert!(view.read(UART0, Width::U32, NSU).is_err());
        }
        assert_eq!(Device::next_event_tick(&b.dev), Some(1));
        Device::advance_to(&b.dev, 5);
        assert_eq!(Device::next_event_tick(&b.dev), None);
        assert_eq!(b.states(UART0), [true; 4]);
        // A write that changes no filter owes nothing.
        b.space
            .write(0x4006_0000 + AC_UART0, Width::U32, 0xacce_00ff, SP)
            .unwrap();
        assert_eq!(Device::next_event_tick(&b.dev), None);
    }

    /// The filters are derived state: a restored block applies what it was
    /// restored to, and a reset puts them back with the registers.
    #[test]
    fn the_filters_follow_a_restore_and_a_reset() {
        let saved = board();
        saved.set(AC_UART0, 0xff);
        saved.set(AC_POWMAN, 0xff);
        let restored = board();
        crate::dev::rp2::round_trip(&saved.dev, &restored.dev);
        assert_eq!(restored.states(UART0), [true; 4]);
        assert_eq!(restored.states(POWMAN), [true; 4]);

        Device::reset(&restored.dev, ResetKind::Warm);
        assert_eq!(restored.states(UART0), [true, true, false, false]);
        assert_eq!(restored.states(POWMAN), [true, false, false, false]);
    }

    /// FORCE_CORE_NS exactly (§10.6.2): core 1 privileged is judged by
    /// `NSP`, unprivileged by `NSP` and `NSU`, whatever state it is in.
    #[test]
    fn force_core_ns_judges_core_1_by_the_non_secure_bits() {
        let b = board();
        b.set(AC_FORCE_CORE_NS, AC_FORCE_CORE1);
        // NSP only, no Secure bit: Secure core 1 reaches it, core 0 does not.
        b.set(AC_UART0, AC_NSP | AC_CORE0 | AC_CORE1 | AC_DMA | AC_DBG);
        assert!(b.reaches(UART0, SP.with_requester(CORE1)));
        assert!(b.reaches(UART0, NSP.with_requester(CORE1)));
        assert!(!b.reaches(UART0, SU.with_requester(CORE1)), "unprivileged needs NSU");
        assert!(!b.reaches(UART0, SP));
        b.set(AC_UART0, AC_NSP | AC_NSU | AC_CORE1);
        assert!(b.reaches(UART0, SU.with_requester(CORE1)));
        // An open destination stays unfiltered.
        b.set(AC_UART0, 0xff);
        assert_eq!(b.states(UART0), [true; 4]);
    }

    const ROM: u64 = 0x0000_0000;
    const XIP: u64 = 0x1000_0000;
    const SRAM: u64 = 0x2000_0000;
    const DPRAM: u64 = 0x5010_0000;
    const AC_ROM: u64 = 0x14;
    const AC_XIP_MAIN: u64 = 0x18;
    const AC_USBCTRL: u64 = 0x48;

    /// [`board`] with the memories: the ROM, a flash window, the SRAM as
    /// one RAM the way the catalog board maps it, the USB RAM.
    fn memory_board() -> (Board, Arc<RamStore>) {
        let store = Arc::new(RamStore::new(520 * 1024));
        let b = board_with(|t| {
            t.map(Region::ram("rom", Arc::new(RamStore::new(0x8000))), ROM)
                .unwrap();
            t.map(Region::ram("xip", Arc::new(RamStore::new(0x1000))), XIP)
                .unwrap();
            t.map(Region::ram("sram", Arc::clone(&store)), SRAM).unwrap();
            t.map(Region::ram("dpram", Arc::new(RamStore::new(0x1000))), DPRAM)
                .unwrap();
        });
        (b, store)
    }

    #[test]
    fn the_memories_are_filtered_and_open_ones_cost_nothing() {
        let (b, store) = memory_board();
        for addr in [ROM, XIP, SRAM, SRAM + 0x8_1ffc] {
            assert_eq!(b.states(addr), [true; 4]);
        }
        // Open: no filter at all on the RAM's mapping, so it is host memory.
        let t = b.space.topology();
        let sram = t.mappings().find(|(_, m)| m.base == SRAM).unwrap().0;
        assert_eq!(t.masters_of(sram), Some(Masters::ALL));
        drop(t);
        // The USB RAM is USBCTRL's, which resets Secure-only.
        assert_eq!(b.states(DPRAM), [true, true, false, false]);
        b.set(AC_USBCTRL, 0xff);
        assert_eq!(b.states(DPRAM), [true; 4]);
        // The ROM and XIP to Secure code only, XIP to no processor.
        b.set(AC_ROM, 0xfc);
        assert_eq!(b.states(ROM), [true, true, false, false]);
        b.set(AC_XIP_MAIN, 0xff & !(AC_CORE0 | AC_CORE1));
        assert!(!b.reaches(XIP, SP));
        assert!(b.reaches(XIP, SP.with_requester(DMA)));

        // Every SRAM bank alike: the one mapping is filtered.
        for bank in 0..10 {
            b.set(AC_SRAM0 + 4 * bank, 0xfc);
        }
        assert_eq!(b.states(SRAM + 0x4_0010), [true, true, false, false]);
        assert_eq!(b.space.topology().mappings().filter(|(_, m)| m.base >= SRAM && m.base < SRAM + 0x10_0000).count(), 1);
        for bank in 0..10 {
            b.set(AC_SRAM0 + 4 * bank, 0xff);
        }
        assert_eq!(b.states(SRAM + 0x4_0010), [true; 4]);

        // SRAM5 Secure-only: every fourth word of the second striped group,
        // from the second (address bits 3:2 = 1), and nothing else.
        b.set(AC_SRAM0 + 4 * 5, 0xfc);
        store.write_at(0x4_0014, &0x1234_5678u32.to_le_bytes()).unwrap();
        assert_eq!(b.states(SRAM + 0x4_0014), [true, true, false, false]);
        assert_eq!(b.states(SRAM + 0x4_0024), [true, true, false, false]);
        assert_eq!(b.states(SRAM + 0x4_0010), [true; 4]);
        assert_eq!(b.states(SRAM + 0x4_0018), [true; 4]);
        assert_eq!(b.states(SRAM + 0x0_0014), [true; 4], "SRAM1 is not SRAM5");
        assert_eq!(b.states(SRAM + 0x8_0000), [true; 4]);
        // The same store behind it.
        assert_eq!(b.space.read(SRAM + 0x4_0014, Width::U32, SP), Ok(0x1234_5678));
        b.space.write(SRAM + 0x4_0010, Width::U32, 0xabcd, NSU).unwrap();
        assert_eq!(store.read_value(0x4_0010, Width::U32, crate::core::Endian::Little), Ok(0xabcd));
        // A doubleword across the bank boundary asks both banks.
        assert!(b.space.read(SRAM + 0x4_0010, Width::U64, NSP).is_err());
        assert!(b.space.read(SRAM + 0x4_0010, Width::U64, SP).is_ok());
        // SRAM8 alone.
        b.set(AC_SRAM0 + 4 * 8, 0xb8);
        assert_eq!(b.states(SRAM + 0x8_0ffc), [true, false, false, false]);
        assert_eq!(b.states(SRAM + 0x8_1000), [true; 4]);
        // Opened again, nothing is laid over the SRAM any more.
        b.set(AC_CFGRESET, 1);
        assert_eq!(b.space.topology().mappings().filter(|(_, m)| m.base >= SRAM && m.base < SRAM + 0x10_0000).count(), 1);
        assert_eq!(b.states(SRAM + 0x4_0014), [true; 4]);
    }

    #[test]
    fn gpio_nsmask_and_force_core_ns_reach_the_pin_banks() {
        let b = board();
        let (bank0, qspi) = (PinBank::bank0(30), PinBank::qspi());
        assert!(!b.dev.attach_banks(Arc::clone(&qspi), Arc::clone(&bank0)));
        assert!(b.dev.attach_banks(Arc::clone(&bank0), Arc::clone(&qspi)));
        // No password: the two mask registers are the exception.
        let regs = Aliased(Arc::clone(&b.dev.regs));
        regs.write(AC_GPIO_NSMASK0, &0x8000_0003u32.to_le_bytes(), SP)
            .unwrap();
        regs.write(AC_GPIO_NSMASK1, &0xc000_0005u32.to_le_bytes(), SP)
            .unwrap();
        assert_eq!(bank0.ns_mask(), 0x5_8000_0003);
        assert_eq!(qspi.ns_mask(), 0xc0);
        let core1 = SP.with_requester(CORE1);
        assert!(!bank0.non_secure(core1));
        b.set(AC_FORCE_CORE_NS, AC_FORCE_CORE1);
        assert!(bank0.non_secure(core1) && qspi.non_secure(core1));
        assert!(!bank0.non_secure(SP));
        assert!(bank0.non_secure(NSU));
        b.set(AC_CFGRESET, 1);
        assert_eq!(bank0.ns_mask() | qspi.ns_mask(), 0);
        assert!(bank0.non_secure(core1), "CFGRESET spares FORCE_CORE_NS");
    }

    /// §10.6.2.2: a peripheral Non-secure code cannot reach is the null
    /// function on a Non-secure pin, and `RESETS` follows the filters.
    #[test]
    fn a_secure_peripheral_is_the_null_function_on_a_non_secure_pin() {
        use crate::dev::rp2::alias::RegBlock;
        use crate::dev::rp2::resets::{RESETS_NS, Resets};
        let b = board();
        let (bank0, qspi) = (PinBank::bank0(30), PinBank::qspi());
        assert!(b.dev.attach_banks(Arc::clone(&bank0), Arc::clone(&qspi)));
        let resets = Resets::default();
        let Some(crate::core::device::Export::Opaque(ns)) = resets.export(RESETS_NS) else {
            panic!("the reset controller publishes its Non-secure view")
        };
        b.dev.attach_resets(ns.downcast::<NsAccess>().unwrap());
        let ctrl = |n: u64| bank0.read_reg(n * 8 + 4, SP).unwrap() & 0x1f;
        let select = |n: u64, f: u32| {
            bank0
                .write_reg(n * 8 + 4, f, AliasOp::Write, SP)
                .unwrap()
        };
        // GPIO0 on UART0 (F2) while it is Secure; then granted: nulled.
        select(0, 2);
        assert_eq!(ctrl(0), 2);
        let regs = Aliased(Arc::clone(&b.dev.regs));
        regs.write(AC_GPIO_NSMASK0, &1u32.to_le_bytes(), SP).unwrap();
        assert_eq!(ctrl(0), FUNCSEL_NULL);
        select(0, 2);
        assert_eq!(ctrl(0), FUNCSEL_NULL, "and cannot be selected again");
        select(0, 5);
        assert_eq!(ctrl(0), 5, "the SIO always can");
        // UART0 opened to Non-secure, privileged code: it can be selected,
        // and its RESETS bit is Non-secure code's.
        b.set(AC_UART0, 0xfe);
        select(0, 2);
        assert_eq!(ctrl(0), 2);
        let nsp_resets = |offset| {
            let mut w = [0u8; 4];
            resets_ops(&resets).read(offset, &mut w, NSP).unwrap();
            u32::from_le_bytes(w)
        };
        // UART0's bit, and SYSINFO's, open to everybody from reset.
        assert_eq!(nsp_resets(0), 1 << 26 | 1 << 21);
        let mut w = [0u8; 4];
        resets_ops(&resets).read(0, &mut w, NSU).unwrap();
        assert_eq!(u32::from_le_bytes(w), 1 << 21, "UART0 has no NSU");
        // A Non-secure write of zero releases those two alone.
        resets_ops(&resets)
            .write(0, &0u32.to_le_bytes(), NSP)
            .unwrap();
        resets_ops(&resets).read(0, &mut w, SP).unwrap();
        assert_eq!(u32::from_le_bytes(w), ((1 << 29) - 1) & !(1 << 26 | 1 << 21));
        // UART0 shut again: the selection goes to the null function.
        b.set(AC_UART0, 0xfc);
        assert_eq!(ctrl(0), FUNCSEL_NULL);
        // A pin Secure code keeps may select anything.
        select(1, 2);
        assert_eq!(ctrl(1), 2);
    }

    /// The register block behind `rp.resets`' region.
    fn resets_ops(resets: &crate::dev::rp2::resets::Resets) -> Arc<dyn MemOps> {
        let region = resets.region("").unwrap();
        let RegionKind::Io(ops) = region.kind() else {
            unreachable!("a register block")
        };
        Arc::clone(ops)
    }

    /// Without a space the registers are what they always were.
    #[test]
    fn without_a_space_nothing_is_lazy_and_nothing_is_filtered() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        assert!(!Device::is_lazy(&dev));
        write(&dev, AC_UART0, 0xacce_0000);
        assert_eq!(Device::next_event_tick(&dev), None);
        // And the other three blocks never are.
        let space = Arc::new(AddressSpace::new("mem", 32));
        let other = Sysctl::with_kind(Kind::Busctrl);
        other.attach_space(&space);
        assert!(!Device::is_lazy(&other));
    }
