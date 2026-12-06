    use super::*;
    use crate::core::props::Value;
    use crate::core::space::MemOps;

    fn read(dev: &Sysinfo, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    #[test]
    fn the_defaults_are_an_rp2350a_a2() {
        let dev = Sysinfo::new(&Props::new()).unwrap();
        assert_eq!(read(&dev, CHIP_ID), 0x2000_4927);
        assert_eq!(read(&dev, PACKAGE_SEL), 1);
        assert_eq!(read(&dev, PLATFORM), 0x2);
        assert_eq!(read(&dev, GITREF_RP2350), 0);
        assert_eq!(read(&dev, 0x0c), 0);
    }

    #[test]
    fn the_revision_property_replaces_the_top_nibble() {
        let mut props = Props::new();
        props.insert("revision", Value::Uint(3));
        props.insert("package-sel", Value::Uint(0));
        props.insert("gitref", Value::Uint(0x1234_5678));
        let dev = Sysinfo::new(&props).unwrap();
        assert_eq!(read(&dev, CHIP_ID), 0x3000_4927);
        assert_eq!(read(&dev, PACKAGE_SEL), 0);
        assert_eq!(read(&dev, GITREF_RP2350), 0x1234_5678);

        let mut bad = Props::new();
        bad.insert("revision", Value::Uint(16));
        assert!(Sysinfo::new(&bad).is_err());
    }

    #[test]
    fn writes_change_nothing_through_any_alias() {
        let dev = Sysinfo::new(&Props::new()).unwrap();
        let ops = Aliased(Arc::clone(&dev.regs));
        for alias in [0x0000, 0x1000, 0x2000, 0x3000] {
            for reg in [CHIP_ID, PACKAGE_SEL, PLATFORM, GITREF_RP2350] {
                ops.write(alias + reg, &[0xff; 4], MemAttrs::DEFAULT)
                    .unwrap();
            }
        }
        assert_eq!(read(&dev, CHIP_ID), 0x2000_4927);
        assert_eq!(read(&dev, PACKAGE_SEL), 1);
        assert_eq!(read(&dev, PLATFORM), 0x2);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Sysinfo::with_values(0x3000_4927, 1, 7);
        let restored = Sysinfo::with_values(0x3000_4927, 1, 7);
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(saved.chip_id(), restored.chip_id());
        assert_eq!(read(&restored, GITREF_RP2350), 7);
    }

    #[test]
    fn a_block_held_in_reset_reads_zero() {
        use crate::dev::rp2::resetin::testkit as line;

        // RP2350-E23: PACKAGE_SEL "is read as zero" while SYSINFO is in reset.
        let dev = Sysinfo::new(&Props::new()).unwrap();
        let ops = Aliased(Arc::clone(&dev.regs));
        let rd = |offset: u64| {
            let mut word = [0u8; 4];
            ops.read(offset, &mut word, MemAttrs::DEFAULT).unwrap();
            u32::from_le_bytes(word)
        };
        assert_eq!(rd(PACKAGE_SEL), 1, "no wire, no reset");
        let pin = line::wire(&dev);
        assert_eq!(rd(PACKAGE_SEL), 0);
        assert_eq!(rd(CHIP_ID), 0);
        line::set(&pin, false);
        assert_eq!(rd(PACKAGE_SEL), 1);
        assert_eq!(rd(CHIP_ID), 0x2000_4927);
    }
