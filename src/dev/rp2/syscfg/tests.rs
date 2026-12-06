    use super::*;
    use crate::core::space::MemOps;

    fn read(dev: &Syscfg, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Syscfg, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn reset_values_and_masks() {
        let dev = Syscfg::default();
        for (offset, reset) in [(0x00, 0), (0x04, 0), (0x08, 0), (0x0c, 6), (0x10, 0), (0x14, 0)] {
            assert_eq!(read(&dev, offset), reset, "reset of {offset:#x}");
        }
        for offset in (0x00..=0x18).step_by(4) {
            write(&dev, offset, 0xffff_ffff);
        }
        // PROC_CONFIG is read-only, and SWDO in DBGFORCE is too.
        assert_eq!(read(&dev, 0x00), 0);
        assert_eq!(read(&dev, 0x04), 0xffff_ffff);
        assert_eq!(read(&dev, 0x08), 0xff00_ffff);
        assert_eq!(read(&dev, 0x0c), 0xe);
        assert_eq!(read(&dev, 0x10), 0x1fff);
        assert_eq!(read(&dev, 0x14), 0xff);
        assert_eq!(read(&dev, 0x18), 0);
    }

    fn bus_read(dev: &Syscfg, offset: u64) -> u32 {
        let mut word = [0u8; 4];
        Aliased(Arc::clone(&dev.regs))
            .read(offset, &mut word, MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(word)
    }

    #[test]
    fn the_resets_line_restores_the_reset_values_and_holds_the_block_deaf() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Syscfg::default();
        write(&dev, 0x14, 0x5a);
        write(&dev, 0x0c, 0x8);
        let pin = line::wire(&dev);
        assert_eq!(bus_read(&dev, 0x0c), 0, "a held block reads zero");
        write(&dev, 0x14, 0xff);
        line::set(&pin, false);
        assert_eq!(bus_read(&dev, 0x0c), 6);
        assert_eq!(bus_read(&dev, 0x14), 0, "and the write was dropped");
        write(&dev, 0x10, 0x1fff);
        line::pulse(&pin);
        assert_eq!(bus_read(&dev, 0x10), 0);
    }

    #[test]
    fn the_aliases_set_and_clear_fields() {
        let dev = Syscfg::default();
        // hw_set_bits(&syscfg_hw->dbgforce, ATTACH), then clear SWCLK.
        write(&dev, 0x2000 + 0x0c, 0x8);
        assert_eq!(read(&dev, 0x0c), 0xe);
        write(&dev, 0x3000 + 0x0c, 0x4);
        assert_eq!(read(&dev, 0x0c), 0xa);
        write(&dev, 0x1000 + 0x0c, 0xf);
        assert_eq!(read(&dev, 0x0c), 0x4);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Syscfg::default();
        write(&saved, 0x04, 0x1234_5678);
        write(&saved, 0x10, 0x0155);
        write(&saved, 0x0c, 0x8);
        let restored = Syscfg::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.words.lock();
        assert_eq!(before, *restored.regs.words.lock());
        assert_ne!(before, power_on());
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(*saved.regs.words.lock(), power_on());
    }
