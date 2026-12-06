    use super::testkit::*;
    use super::*;
    use crate::core::sync::AtomicU32;

    #[test]
    fn reset_values_and_read_back() {
        let dev = Fpioa::default();
        let ops = &*dev.fabric;
        assert_eq!(read(ops, 0x00), 0x0090_0000);
        assert_eq!(read(ops, 0x0C), 0x0000_1F03);
        assert_eq!(read(ops, 0x10), 0x0090_0012);
        assert_eq!(read(ops, 0x14), 0x0000_1F13);
        assert_eq!(read(ops, 0x18), 120);
        assert_eq!(read(ops, 4 * 47), 120);
        assert_eq!(read(ops, TIE_EN), 1 << 16);
        assert_eq!(read(ops, TIE_EN + 8), 1 << 18);
        assert_eq!(read(ops, TIE_VAL), 1 << 16);
        assert!(dev.fabric.input(Function::SPI0_ARB));
        assert!(dev.fabric.input(Function::SPI1_ARB));
        // Reserved bits and pad_di do not take writes.
        write(ops, 0x18, 0xFFFF_FFFF);
        assert_eq!(read(ops, 0x18) & !PAD_DI, IO_WRITABLE);
        write(ops, TIE_VAL + 4, 0xDEAD_BEEF);
        assert_eq!(read(ops, TIE_VAL + 4), 0xDEAD_BEEF);
        // A byte write touches its byte only.
        dev.fabric
            .write(0x18 + 1, &[0x00], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(ops, 0x18) & 0xFFFF, 0x00FF);
        assert_eq!(read(ops, 0x100), 0);
    }

    #[test]
    fn a_function_output_reaches_its_pad_wire() {
        let dev = Fpioa::default();
        let (_w, probe) = probe(&dev, "io7");
        set_gpio_function(&dev, 7, Function::gpiohs(3));
        let fabric = dev.fabric();
        fabric.drive(Function::gpiohs(3), true, true);
        assert!(probe.high());
        assert!(fabric.pad(7));
        assert_ne!(read(&*fabric, 4 * 7) & PAD_DI, 0);
        fabric.drive(Function::gpiohs(3), false, true);
        assert!(!probe.high());
        // do_inv inverts the level on the pad.
        let cfg = read(&*fabric, 4 * 7);
        write(&*fabric, 4 * 7, cfg | DO_INV);
        assert!(probe.high());
        // Output disabled: the pad presents its pull.
        write(&*fabric, 4 * 7, cfg | PU);
        fabric.drive(Function::gpiohs(3), false, false);
        assert_eq!(dev.fabric.state.lock().drives[7], Drive::WeakHigh);
        assert!(fabric.pad(7), "an undriven pad with a pull-up reads high");
    }

    #[test]
    fn a_pad_input_reaches_its_function_with_inversion_and_ties() {
        let dev = Fpioa::default();
        let (_w, outside) = drive_into(&dev, "io10");
        set_gpio_function(&dev, 10, Function::gpio(2));
        let fabric = dev.fabric();
        assert!(!fabric.input(Function::gpio(2)));
        outside.set(Level::High);
        assert!(fabric.input(Function::gpio(2)));
        assert_eq!(fabric.inputs(Function::GPIO0, 8), 0b100);
        // di_inv.
        let cfg = read(&*fabric, 40);
        write(&*fabric, 40, cfg | DI_INV);
        assert!(!fabric.input(Function::gpio(2)));
        // ie_en off: the function hears nothing.
        write(&*fabric, 40, cfg & !IE_EN);
        assert!(!fabric.input(Function::gpio(2)));
        // A tie wins over the pad.
        write(&*fabric, 40, cfg);
        write(&*fabric, TIE_EN + 4, 1 << (58 - 32));
        assert!(!fabric.input(Function::gpio(2)), "tie_val is 0");
        write(&*fabric, TIE_VAL + 4, 1 << (58 - 32));
        outside.set(Level::Low);
        assert!(fabric.input(Function::gpio(2)));
    }

    #[test]
    fn the_spi_data_lines_drive_when_the_peripheral_says_so() {
        let dev = Fpioa::default();
        let (_w, probe) = probe(&dev, "io20");
        let fabric = dev.fabric();
        // FUNC_SPI0_D0's SDK default: oe_en, oe_inv, ie_en, ie_inv, st, ds.
        let cfg = u32::from(Function::SPI0_D0.0) | (0xf << 8) | OE_EN | OE_INV | IE_EN | IE_INV;
        write(&*fabric, 80, cfg | (1 << 23));
        fabric.drive(Function::SPI0_D0, true, true);
        assert!(probe.high());
        fabric.drive(Function::SPI0_D0, true, false);
        assert_eq!(dev.fabric.state.lock().drives[20], Drive::HiZ);
        // And the input buffer is open under the default ie_inv.
        let (_w2, outside) = drive_into(&dev, "io20");
        outside.set(Level::High);
        assert!(fabric.input(Function::SPI0_D0));
    }

    #[derive(Default)]
    struct Counter(AtomicU32);

    impl FunctionListener for Counter {
        fn inputs_changed(&self, _fabric: &Fabric) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn a_listener_hears_only_its_functions() {
        let dev = Fpioa::default();
        let fabric = dev.fabric();
        let counter = Arc::new(Counter::default());
        let weak: Weak<dyn FunctionListener> = Arc::downgrade(&counter) as Weak<_>;
        fabric.watch(weak, Function::GPIO0, 8);
        set_gpio_function(&dev, 1, Function::gpio(0));
        set_gpio_function(&dev, 2, Function::gpiohs(0));
        let (_w, outside) = drive_into(&dev, "io2");
        outside.set(Level::High);
        assert_eq!(counter.0.load(Ordering::Relaxed), 0);
        // Loop GPIO0's own output back through its pad.
        fabric.drive(Function::gpio(0), true, true);
        assert_eq!(counter.0.load(Ordering::Relaxed), 1);
        assert!(fabric.input(Function::gpio(0)));
    }

    #[test]
    fn debug_reads_are_side_effect_free() {
        let dev = Fpioa::default();
        let before = *dev.fabric.state.lock();
        assert_eq!(read_debug(&*dev.fabric, 0x10), 0x0090_0012);
        assert_eq!(*dev.fabric.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let saved = Fpioa::default();
        set_gpio_function(&saved, 9, Function::gpiohs(5));
        write(&*saved.fabric, TIE_EN + 12, 0x55);
        saved.fabric.drive(Function::gpiohs(5), true, true);
        saved.fabric.drive(Function::UART1_TX, true, false);
        let restored = Fpioa::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.fabric.state.lock();
        assert_eq!(before, *restored.fabric.state.lock());
        assert!(restored.fabric.pad(9));
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(read(&*saved.fabric, 4 * 9), 120);
    }
