    use super::*;
    use crate::dev::k210::fpioa::Fpioa;
    use crate::dev::k210::fpioa::testkit::{
        drive_into, probe, read, read_debug, set_gpio_function, write,
    };

    fn board() -> (Fpioa, Gpiohs) {
        let fpioa = Fpioa::default();
        let gpiohs = Gpiohs::default();
        gpiohs.attach(fpioa.fabric());
        (fpioa, gpiohs)
    }

    /// `set_gpio_bit`: the SDK's read-modify-write of one bit.
    fn set_bit(dev: &Gpiohs, offset: u64, pin: u32, on: bool) {
        let old = read(&*dev.regs, offset);
        let new = if on { old | (1 << pin) } else { old & !(1 << pin) };
        write(&*dev.regs, offset, new);
    }

    #[test]
    fn reset_values_and_read_back() {
        let dev = Gpiohs::default();
        for offset in (0..=OUTPUT_XOR).step_by(4) {
            let expect = if offset == LOW_IP { u32::MAX } else { 0 };
            assert_eq!(read(&*dev.regs, offset), expect, "{offset:#x}");
        }
        for offset in [INPUT_EN, OUTPUT_EN, OUTPUT_VAL, PULLUP_EN, DRIVE, IOF_EN, IOF_SEL] {
            write(&*dev.regs, offset, 0xA5A5_5A5A);
            assert_eq!(read(&*dev.regs, offset), 0xA5A5_5A5A);
        }
        write(&*dev.regs, INPUT_VAL, u32::MAX);
        assert_eq!(read(&*dev.regs, INPUT_VAL), 0, "read-only");
        assert_eq!(read(&*dev.regs, 0x44), 0);
    }

    #[test]
    fn an_output_reaches_a_pad_and_a_pad_reaches_input_val() {
        let (fpioa, dev) = board();
        let (_w, pad) = probe(&fpioa, "io12");
        set_gpio_function(&fpioa, 12, Function::gpiohs(4));
        // gpiohs_set_drive_mode(4, GPIO_DM_OUTPUT); gpiohs_set_pin(4, HIGH).
        set_bit(&dev, INPUT_EN, 4, false);
        set_bit(&dev, OUTPUT_EN, 4, true);
        set_bit(&dev, OUTPUT_VAL, 4, true);
        assert!(pad.high());
        set_bit(&dev, OUTPUT_XOR, 4, true);
        assert!(!pad.high(), "output_xor inverts");

        // An input pin reading a pad something outside drives.
        let (_w2, outside) = drive_into(&fpioa, "io13");
        set_gpio_function(&fpioa, 13, Function::gpiohs(9));
        set_bit(&dev, INPUT_EN, 9, true);
        assert_eq!(read(&*dev.regs, INPUT_VAL) & (1 << 9), 0);
        outside.set(Level::High);
        assert_ne!(read(&*dev.regs, INPUT_VAL) & (1 << 9), 0);
        // Input disabled: reads low.
        set_bit(&dev, INPUT_EN, 9, false);
        assert_eq!(read(&*dev.regs, INPUT_VAL) & (1 << 9), 0);
    }

    #[test]
    fn a_rising_edge_raises_its_irq_until_cleared() {
        let (fpioa, dev) = board();
        let (_wi, irq) = probe(&dev, "irq5");
        set_gpio_function(&fpioa, 30, Function::gpiohs(5));
        // Output and input on the same pad: the loopback firmware tests use.
        set_bit(&dev, INPUT_EN, 5, true);
        set_bit(&dev, OUTPUT_EN, 5, true);
        // gpiohs_set_pin_edge(5, GPIO_PE_RISING).
        for (ie, ip) in [(RISE_IE, RISE_IP), (FALL_IE, FALL_IP), (LOW_IE, LOW_IP), (HIGH_IE, HIGH_IP)] {
            set_bit(&dev, ie, 5, false);
            set_bit(&dev, ip, 5, true);
        }
        set_bit(&dev, RISE_IE, 5, true);
        assert!(!irq.high());
        set_bit(&dev, OUTPUT_VAL, 5, true);
        assert!(irq.high());
        assert_ne!(read(&*dev.regs, RISE_IP) & (1 << 5), 0);
        assert_ne!(read(&*dev.regs, INPUT_VAL) & (1 << 5), 0);
        // The handler: write 1 to clear.
        set_bit(&dev, RISE_IE, 5, false);
        set_bit(&dev, RISE_IP, 5, true);
        set_bit(&dev, RISE_IE, 5, true);
        assert!(!irq.high());
        assert_eq!(irq.rises(), 1);
        // A falling edge is not a rising one.
        set_bit(&dev, OUTPUT_VAL, 5, false);
        assert!(!irq.high());
        assert_ne!(read(&*dev.regs, FALL_IP) & (1 << 5), 0);
    }

    #[test]
    fn a_level_interrupt_stays_pending_while_the_level_holds() {
        let (fpioa, dev) = board();
        let (_wi, irq) = probe(&dev, "irq0");
        let (_w, outside) = drive_into(&fpioa, "io0");
        set_gpio_function(&fpioa, 0, Function::gpiohs(0));
        set_bit(&dev, INPUT_EN, 0, true);
        outside.set(Level::High);
        write(&*dev.regs, HIGH_IP, 1);
        set_bit(&dev, HIGH_IE, 0, true);
        assert!(irq.high(), "clearing a held level re-latches it");
        outside.set(Level::Low);
        write(&*dev.regs, HIGH_IP, 1);
        assert!(!irq.high());
    }

    #[test]
    fn debug_reads_are_side_effect_free() {
        let (_fpioa, dev) = board();
        let before = *dev.regs.state.lock();
        for offset in (0..=OUTPUT_XOR).step_by(4) {
            read_debug(&*dev.regs, offset);
        }
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let (fpioa, saved) = board();
        set_gpio_function(&fpioa, 3, Function::gpiohs(1));
        set_bit(&saved, INPUT_EN, 1, true);
        set_bit(&saved, OUTPUT_EN, 1, true);
        set_bit(&saved, FALL_IE, 1, true);
        set_bit(&saved, OUTPUT_VAL, 1, true);
        set_bit(&saved, OUTPUT_VAL, 1, false);
        let restored = Gpiohs::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let a = *saved.regs.state.lock();
        let b = *restored.regs.state.lock();
        assert_eq!(a.regs, b.regs);
        assert_eq!(a.sampled, b.sampled);
        let (_w, irq) = probe(&restored, "irq1");
        assert!(irq.high(), "the pending fall survives");
    }
