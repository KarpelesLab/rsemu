    use super::*;
    use crate::dev::k210::fpioa::Fpioa;
    use crate::dev::k210::fpioa::testkit::{
        drive_into, probe, read, read_debug, set_gpio_function, write,
    };

    fn board() -> (Fpioa, Gpio) {
        let fpioa = Fpioa::default();
        let gpio = Gpio::default();
        gpio.attach(fpioa.fabric());
        (fpioa, gpio)
    }

    fn set_bit(dev: &Gpio, offset: u64, pin: u32, on: bool) {
        let old = read(&*dev.regs, offset);
        let new = if on { old | (1 << pin) } else { old & !(1 << pin) };
        write(&*dev.regs, offset, new);
    }

    #[test]
    fn reset_values_and_read_back() {
        let dev = Gpio::default();
        for offset in (0..=0x68).step_by(4) {
            assert_eq!(read(&*dev.regs, offset), 0, "{offset:#x}");
        }
        assert_eq!(read(&*dev.regs, VER_ID_CODE), VER_ID_VALUE);
        assert_eq!(read(&*dev.regs, CONFIG_REG1), CONFIG_REG1_VALUE);
        for offset in [DATA_OUTPUT, DIRECTION, SOURCE, INT_MASK, INT_DEBOUNCE, INT_BOTHEDGE] {
            write(&*dev.regs, offset, 0xFFFF_FFA5);
            assert_eq!(read(&*dev.regs, offset), 0xA5, "{offset:#x}");
        }
        write(&*dev.regs, SYNC_LEVEL, 3);
        assert_eq!(read(&*dev.regs, SYNC_LEVEL), 1);
        write(&*dev.regs, DATA_INPUT, 0xff);
        assert_eq!(read(&*dev.regs, DATA_INPUT), 0, "read-only");
    }

    #[test]
    fn direction_and_output_through_the_fpioa() {
        let (fpioa, dev) = board();
        let (_w, pad) = probe(&fpioa, "io24");
        set_gpio_function(&fpioa, 24, Function::gpio(3));
        // gpio_set_drive_mode(3, GPIO_DM_OUTPUT); gpio_set_pin(3, HIGH).
        set_bit(&dev, DIRECTION, 3, true);
        set_bit(&dev, DATA_OUTPUT, 3, true);
        assert!(pad.high());
        assert_ne!(read(&*dev.regs, DATA_INPUT) & 8, 0, "an output reads itself");
        set_bit(&dev, DATA_OUTPUT, 3, false);
        assert!(!pad.high());
        // Back to input: the pad is released and reads what drives it.
        let (_w2, outside) = drive_into(&fpioa, "io24");
        set_bit(&dev, DIRECTION, 3, false);
        assert_eq!(read(&*dev.regs, DATA_INPUT) & 8, 0);
        outside.set(Level::High);
        assert_ne!(read(&*dev.regs, DATA_INPUT) & 8, 0);
    }

    #[test]
    fn edge_and_level_interrupts() {
        let (fpioa, dev) = board();
        let (_wi, irq) = probe(&dev, "irq");
        let (_w, outside) = drive_into(&fpioa, "io40");
        set_gpio_function(&fpioa, 40, Function::gpio(6));
        // Rising edge on pin 6.
        set_bit(&dev, INT_LEVEL, 6, true);
        set_bit(&dev, INT_POLARITY, 6, true);
        set_bit(&dev, INT_ENABLE, 6, true);
        assert!(!irq.high());
        outside.set(Level::High);
        assert!(irq.high());
        assert_eq!(read(&*dev.regs, INT_STATUS), 1 << 6);
        outside.set(Level::Low);
        assert!(irq.high(), "an edge latches");
        // Masked: raw stays, status and the line drop.
        set_bit(&dev, INT_MASK, 6, true);
        assert!(!irq.high());
        assert_eq!(read(&*dev.regs, INT_STATUS_RAW), 1 << 6);
        set_bit(&dev, INT_MASK, 6, false);
        write(&*dev.regs, INT_CLEAR, 1 << 6);
        assert!(!irq.high());
        // Level-low: pending while the pin is low.
        set_bit(&dev, INT_LEVEL, 6, false);
        set_bit(&dev, INT_POLARITY, 6, false);
        assert!(irq.high());
        outside.set(Level::High);
        assert!(!irq.high());
        // Both edges.
        set_bit(&dev, INT_LEVEL, 6, true);
        set_bit(&dev, INT_BOTHEDGE, 6, true);
        outside.set(Level::Low);
        assert!(irq.high());
    }

    #[test]
    fn debug_reads_are_side_effect_free() {
        let (_fpioa, dev) = board();
        set_bit(&dev, INT_ENABLE, 0, true);
        let before = *dev.regs.state.lock();
        for offset in (0..=CONFIG_REG1).step_by(4) {
            read_debug(&*dev.regs, offset);
        }
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let (fpioa, saved) = board();
        let (_w, outside) = drive_into(&fpioa, "io1");
        set_gpio_function(&fpioa, 1, Function::gpio(0));
        set_bit(&saved, INT_LEVEL, 0, true);
        set_bit(&saved, INT_POLARITY, 0, true);
        set_bit(&saved, INT_ENABLE, 0, true);
        set_bit(&saved, DATA_OUTPUT, 5, true);
        outside.set(Level::High);
        let restored = Gpio::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let mut a = *saved.regs.state.lock();
        let b = *restored.regs.state.lock();
        a.presented = b.presented;
        assert_eq!(a, b);
        assert_eq!(read(&*restored.regs, INT_STATUS), 1);
    }
