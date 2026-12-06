    use super::*;
    use crate::core::space::MemOps;
    use crate::core::wire::Wire;
    use crate::dev::rp2::resetin::testkit::strobe;
    use crate::dev::rp2::tickin::probe::{Probe, watch};

    fn read(dev: &Psm, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Psm, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// Wire a probe to output `port`; the wire is kept alive beside it.
    fn probe(dev: &Psm, port: &str, _n: u32) -> (Arc<Probe>, Arc<Wire>) {
        let (wire, probe) = watch(dev, port);
        (probe, wire)
    }

    #[test]
    fn done_reflects_frce_off_as_the_boot_rom_checks_it() {
        let dev = Psm::default();
        assert_eq!(read(&dev, DONE), MASK);
        assert_eq!(read(&dev, WDSEL), 0);
        // The ROM: set PROC1 through the SET alias, require it to read
        // back, clear it through the CLR alias.
        write(&dev, FRCE_OFF + 0x2000, 1 << 24);
        assert_eq!(read(&dev, FRCE_OFF), 1 << 24);
        assert_eq!(read(&dev, DONE), MASK & !(1 << 24));
        write(&dev, FRCE_OFF + 0x3000, 1 << 24);
        assert_eq!(read(&dev, FRCE_OFF), 0);
        assert_eq!(read(&dev, DONE), MASK);
        for offset in [FRCE_ON, FRCE_OFF, WDSEL] {
            write(&dev, offset, u32::MAX);
            assert_eq!(read(&dev, offset), MASK, "{offset:#x}");
        }
        assert_eq!(read(&dev, DONE), 0);
    }

    #[test]
    fn the_watchdog_restarts_exactly_the_stages_wdsel_names() {
        let dev = Psm::default();
        let probes: Vec<_> = NAMES
            .iter()
            .enumerate()
            .map(|(n, name)| probe(&dev, name, n as u32))
            .collect();
        let (chip, _chip_wire) = probe(&dev, CHIP_WATCHDOG_PIN, 99);

        // pico-sdk's `watchdog_enable`: everything but the oscillators.
        let sdk = MASK & !(0b1100);
        write(&dev, WDSEL, sdk);
        assert!(probes.iter().all(|(p, _)| p.rises() == 0), "a write restarts nothing");
        strobe(&dev, WATCHDOG_PIN);
        for (bit, (p, _)) in probes.iter().enumerate() {
            assert_eq!(p.rises(), u32::from(sdk & (1 << bit) != 0), "{}", NAMES[bit]);
            assert!(!p.is_high(), "{}: a pulse", NAMES[bit]);
        }
        assert_eq!(chip.rises(), 1, "CLOCKS or earlier was selected");
        assert_eq!(read(&dev, WDSEL), sdk, "the selection survives its restart");

        // Only a late stage: POWMAN does not hear of it.
        write(&dev, WDSEL, 1 << 21);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(probes[21].0.rises(), 2);
        assert_eq!(probes[5].0.rises(), 1);
        assert_eq!(chip.rises(), 1);

        // Nothing selected: nothing happens.
        write(&dev, WDSEL, 0);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(probes[21].0.rises(), 2);
    }

    #[test]
    fn frce_off_restarts_a_stage_once_and_holds_a_processor() {
        let dev = Psm::default();
        let (proc1, _w1) = probe(&dev, "proc1", 1);
        let (hold1, _w2) = probe(&dev, "proc1-off", 2);
        let (hold0, _w3) = probe(&dev, "proc0-off", 3);
        let (sio, _w4) = probe(&dev, "sio", 4);

        write(&dev, FRCE_OFF + 0x2000, 1 << 24);
        assert_eq!(proc1.rises(), 1);
        assert!(hold1.is_high() && !hold0.is_high());
        // Setting it again is not another edge.
        write(&dev, FRCE_OFF + 0x2000, 1 << 24);
        assert_eq!(proc1.rises(), 1);
        write(&dev, FRCE_OFF + 0x3000, 1 << 24);
        assert!(!hold1.is_high());
        assert_eq!(proc1.rises(), 1, "releasing is not a restart");

        write(&dev, FRCE_OFF, 1 << 21);
        assert_eq!(sio.rises(), 1);

        // A debugger's write resets nothing.
        Aliased(Arc::clone(&dev.regs))
            .write(FRCE_OFF, &MASK.to_le_bytes(), MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(proc1.rises(), 1);
    }

    #[test]
    fn a_chip_level_reset_restarts_everything_and_clears_the_registers() {
        let dev = Psm::default();
        let probes: Vec<_> = NAMES
            .iter()
            .enumerate()
            .map(|(n, name)| probe(&dev, name, n as u32))
            .collect();
        let (hold1, _w) = probe(&dev, "proc1-off", 50);
        write(&dev, WDSEL, 0x1234);
        write(&dev, FRCE_OFF, 1 << 24);
        write(&dev, FRCE_ON, 7);
        strobe(&dev, CHIP_RESET_PIN);
        for offset in [FRCE_ON, FRCE_OFF, WDSEL] {
            assert_eq!(read(&dev, offset), 0, "{offset:#x}");
        }
        assert!(!hold1.is_high());
        assert_eq!(probes[24].0.rises(), 2, "FRCE_OFF, then the chip reset");
        assert_eq!(probes[0].0.rises(), 1);
    }

    /// The boot ROM's `reboot` writes `WDSEL = ~PROC_COLD` and, on the far
    /// side of the reset, will not enter BOOTSEL unless the register still
    /// names `ROSC` or an earlier stage.
    #[test]
    fn wdsel_survives_a_warm_reset_and_not_a_power_on() {
        let dev = Psm::default();
        write(&dev, WDSEL, !1);
        write(&dev, FRCE_OFF, 5);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, WDSEL), MASK & !1);
        assert_eq!(read(&dev, FRCE_OFF), 0);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(read(&dev, WDSEL), 0);
        write(&dev, WDSEL, MASK);
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(read(&dev, WDSEL), 0);
    }

    #[test]
    fn snapshot_round_trip_restores_every_register() {
        let saved = Psm::default();
        write(&saved, FRCE_ON, 0x0012_3456);
        write(&saved, FRCE_OFF, 1 << 24);
        write(&saved, WDSEL, 0x01ff_fff3);
        let restored = Psm::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let a = *saved.regs.state.lock();
        let b = *restored.regs.state.lock();
        assert_eq!(a, b);
        let (hold1, _w) = probe(&restored, "proc1-off", 1);
        assert!(hold1.is_high(), "the hold is announced from the restored register");
    }
