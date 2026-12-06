    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    fn read(dev: &Resets, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    #[test]
    fn reset_done_follows_a_release_through_the_clr_alias() {
        let dev = Resets::default();
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, RESET_DONE), 0);
        // What the boot ROM does for TRNG, SHA256 and SYSINFO: 0x40023000.
        let ops = Aliased(Arc::clone(&dev.regs));
        ops.write(0x3000, &0x0222_0000u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RESET_DONE), 0x0222_0000);
        ops.write(0x2000, &0x0020_0000u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RESET_DONE), 0x0202_0000);
        // RESET_DONE is read-only, and bits 29-31 do not exist.
        ops.write(RESET_DONE, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
        ops.write(RESET, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, RESET_DONE), 0);
    }

    #[test]
    fn the_watchdog_asserts_what_wdsel_names_and_a_restart_asserts_everything() {
        use crate::dev::rp2::resetin::testkit::strobe;

        let dev = Resets::default();
        let (_w1, pwm) = watch(&dev, "pwm");
        let (_w2, uart0) = watch(&dev, "uart0");
        let ops = Aliased(Arc::clone(&dev.regs));
        // Everything released, as `runtime_init` leaves it.
        ops.write(RESET, &0u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert!(!pwm.is_high() && !uart0.is_high());

        // Nothing selected: a watchdog event resets no peripheral.
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, RESET), 0);

        // PWM (bit 16) selected: it is reset and held; UART0 carries on.
        ops.write(WDSEL, &(1u32 << 16).to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, RESET), 1 << 16);
        assert!(pwm.is_high() && !uart0.is_high());
        assert_eq!(read(&dev, WDSEL), 1 << 16, "the selection is not consumed");

        // The power-on state machine's RESETS stage: the whole block.
        strobe(&dev, RESTART_PIN);
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, WDSEL), 0);
        assert!(pwm.is_high() && uart0.is_high());
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Resets::default();
        saved
            .regs
            .write_reg(RESET, 0x0123_4567, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        saved
            .regs
            .write_reg(WDSEL, 0x0000_ffff, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        let restored = Resets::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        // One lock at a time: both are DEVICE rank.
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
    }

    #[test]
    fn a_reset_restores_power_on_values() {
        let dev = Resets::default();
        dev.regs
            .write_reg(RESET, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(*dev.regs.state.lock(), State::POWER_ON);
    }

    #[test]
    fn the_names_are_the_headers_bit_order() {
        // `RESETS_RESET_*_LSB` in pico-sdk's `resets.h`.
        for (name, bit) in [
            ("adc", 0),
            ("busctrl", 1),
            ("dma", 2),
            ("hstx", 3),
            ("i2c0", 4),
            ("io_bank0", 6),
            ("jtag", 8),
            ("pads_bank0", 9),
            ("pio0", 11),
            ("pll_sys", 14),
            ("pwm", 16),
            ("sha256", 17),
            ("spi0", 18),
            ("syscfg", 20),
            ("sysinfo", 21),
            ("tbman", 22),
            ("timer0", 23),
            ("trng", 25),
            ("uart0", 26),
            ("usbctrl", 28),
        ] {
            assert_eq!(NAMES[bit], name);
        }
        assert_eq!(MASK, 0x1fff_ffff);
    }

    #[test]
    fn a_line_follows_its_bit_through_every_alias_and_a_reset() {
        let dev = Resets::default();
        let (_w0, uart1) = watch(&dev, "uart1");
        let (_w1, adc) = watch(&dev, "adc");
        assert!(uart1.is_high(), "every line starts asserted");
        assert!(adc.is_high());

        let ops = Aliased(Arc::clone(&dev.regs));
        let w = |offset: u64, value: u32| {
            ops.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };
        w(0x3000, 1 << 27); // CLR
        assert!(!uart1.is_high());
        assert!(adc.is_high(), "and no other line moved");
        w(0x2000, 1 << 27); // SET
        assert!(uart1.is_high());
        assert_eq!(uart1.rises(), 2);
        w(0x1000, (1 << 27) | 1); // XOR
        assert!(!uart1.is_high());
        assert!(!adc.is_high());
        w(RESET, 1); // a plain write
        assert!(adc.is_high());
        w(WDSEL, MASK);
        assert!(!uart1.is_high(), "WDSEL is storage");

        Device::reset(&dev, ResetKind::Warm);
        assert!(uart1.is_high(), "RESET resets to all ones");
        assert_eq!(uart1.rises(), 3);
    }

    #[test]
    fn a_load_does_not_drive_the_lines() {
        let saved = Resets::default();
        saved
            .regs
            .write_reg(RESET, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        let restored = Resets::default();
        let (_wire, line) = watch(&restored, "dma");
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(read(&restored, RESET), 0);
        assert!(line.is_high(), "the machine redelivers the wires");
        // Which is an announce of each source.
        restored.announce("dma");
        assert!(!line.is_high());
    }
