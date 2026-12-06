    use super::*;
    use crate::core::props::{Media, Value};

    const ECC: u64 = 0x0000;
    const RAW: u64 = 0x4000;
    const ECC_GUARDED: u64 = 0x8000;
    const RAW_GUARDED: u64 = 0xc000;

    fn blank() -> Otp {
        Otp::new(&Props::new().with("seed", Value::Uint(0x1234))).unwrap()
    }

    fn reg(dev: &Otp, offset: u64) -> u32 {
        dev.shared.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn set(dev: &Otp, offset: u64, value: u32) {
        dev.shared
            .write_reg(offset, value, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn ops(dev: &Otp, base: u64) -> Data {
        Data {
            shared: Arc::clone(&dev.shared),
            base,
        }
    }

    fn data(dev: &Otp, offset: u64) -> core::result::Result<u32, BusError> {
        let mut word = [0u8; 4];
        ops(dev, 0)
            .read(offset, &mut word, MemAttrs::DEFAULT)?;
        Ok(u32::from_le_bytes(word))
    }

    /// What the ROM's `otp_access` does to program one raw row.
    fn program(dev: &Otp, row: usize, value: u32) {
        let write = |target: u32, addr: usize, byte: u32| {
            set(
                dev,
                SBPI_INSTR,
                INSTR_EXEC
                    | INSTR_IS_WR
                    | INSTR_HAS_PAYLOAD
                    | (target << 16)
                    | ((0xc0 | addr as u32) << 8)
                    | (byte & 0xff),
            );
            assert_ne!(reg(dev, SBPI_STATUS) & STATUS_INSTR_DONE, 0);
            set(dev, SBPI_STATUS, 0x110);
            assert_eq!(reg(dev, SBPI_STATUS) & STATUS_INSTR_DONE, 0);
        };
        set(dev, USR, 0);
        write(TARGET_DAP, DAP_DPCR, 1);
        write(TARGET_PMC, PMC_CTRL_STATUS, 0xa);
        write(TARGET_DAP, DAP_CQ0, row as u32);
        write(TARGET_DAP, DAP_CQ1, (row >> 8) as u32);
        write(TARGET_DAP, DAP_DR0, value);
        write(TARGET_DAP, DAP_DR1, value >> 8);
        write(TARGET_DAP, DAP_ECC, value >> 16);
        set(
            dev,
            SBPI_INSTR,
            INSTR_EXEC | INSTR_IS_WR | (TARGET_PMC << 16) | (PMC_START << 8),
        );
        // Poll the PMC status as the ROM does: bit 7 is busy.
        set(
            dev,
            SBPI_INSTR,
            INSTR_EXEC
                | INSTR_HAS_PAYLOAD
                | (TARGET_PMC << 16)
                | ((0x80 | PMC_CTRL_STATUS as u32) << 8),
        );
        assert_ne!(reg(dev, SBPI_STATUS) & STATUS_RDATA_VLD, 0);
        assert_eq!(reg(dev, SBPI_RDATA0) & 0x80, 0);
        set(dev, USR, USR_DCTRL);
    }

    #[test]
    fn the_ecc_round_trips_and_corrects_any_single_bit() {
        for data in [0u16, 1, 0x8000, 0xffff, 0x1234, 0xa5a5, 0x0c00] {
            let row = ecc_encode(data);
            assert_eq!(row >> 22, 0);
            assert_eq!(ecc_decode(row), Ok(data));
            for bit in 0..22 {
                assert_eq!(ecc_decode(row ^ (1 << bit)), Ok(data), "bit {bit}");
            }
            // Two flips are detected, never miscorrected.
            for (a, b) in [(0, 1), (3, 17), (16, 21), (5, 15)] {
                assert!(ecc_decode(row ^ (1 << a) ^ (1 << b)).is_err());
            }
        }
        // The datasheet's C by hand for data = 1: bit 0 is in parity sets 0
        // and 1, and the overall parity then covers three set bits.
        assert_eq!(ecc_encode(0), 0);
        assert_eq!(ecc_encode(1) >> 16, 0b10_0011);
    }

    #[test]
    fn bit_repair_by_polarity_reads_through_a_stuck_bit() {
        let target = ecc_encode(0x1200);
        // A cell already set where the target wants zero: invert and flag.
        let stored = brp_encode(target, 1 << 3);
        assert_eq!(stored >> 22, 3);
        assert_eq!(stored & (1 << 3), 1 << 3);
        assert_eq!(ecc_decode(stored), Ok(0x1200));
        // Already set where the target wants one: nothing to repair.
        assert_eq!(brp_encode(target, 1 << 9), target);
    }

    #[test]
    fn a_blank_chip_meets_the_boot_roms_expectations() {
        let dev = blank();
        // Critical flags: nothing set, and the vote the ROM repeats agrees.
        assert_eq!(reg(&dev, CRITICAL), 0);
        for row in 0x40..0x48 {
            assert_eq!(data(&dev, RAW_GUARDED + 4 * row), Ok(0));
        }
        assert_eq!(reg(&dev, ARCHSEL_STATUS), 0);
        assert_eq!(reg(&dev, USR), 1);
        // CHIPID0..3 as the ROM's 8-byte `ldmia` at the ECC alias sees them.
        let low = data(&dev, ECC).unwrap();
        let high = data(&dev, ECC + 4).unwrap();
        assert_ne!((low, high), (0, 0));
        assert_eq!(low & 0xffff, u32::from(ecc_decode(dev.row(0)).unwrap()));
        assert_eq!(high >> 16, u32::from(ecc_decode(dev.row(3)).unwrap()));
        assert_eq!(data(&dev, ECC_GUARDED), Ok(low));
        // Boot flags: zero through the raw guarded alias, top byte clear.
        for row in 0x48..0x4e {
            assert_eq!(data(&dev, RAW_GUARDED + 4 * row), Ok(0));
        }
        // FLASH_DEVINFO by halfword, as the ROM's `ldrh` would read it.
        let mut half = [0xffu8; 2];
        ops(&dev, 0)
            .read(0xa8, &mut half, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(half, [0, 0]);
        assert_eq!(data(&dev, ECC + 2 * 0x18).unwrap() & 0xffff, 30);
        // The factory locks: page 0 read-only to all, 1 and 2 to Non-secure.
        assert_eq!(reg(&dev, 0), 0x5);
        assert_eq!(reg(&dev, 4), 0x4);
        assert_eq!(reg(&dev, 8), 0x4);
        assert_eq!(reg(&dev, 12), 0);
        assert_eq!(reg(&dev, 4 * 63), 0x4);
        // BOOTDIS: the ROM's write clears NOW and sets nothing.
        set(&dev, BOOTDIS, 0x5afe_0001);
        assert_eq!(reg(&dev, BOOTDIS), 0);
        // A different seed is a different chip.
        let other = Otp::new(&Props::new().with("seed", Value::Uint(7))).unwrap();
        assert_ne!(other.row(0) | other.row(1) << 8, dev.row(0) | dev.row(1) << 8);
    }

    #[test]
    fn the_info_crc_covers_the_rows_below_it() {
        let dev = blank();
        let bytes: Vec<u8> = (0..0x36)
            .flat_map(|row| ecc_decode(dev.row(row)).unwrap().to_le_bytes())
            .collect();
        let crc = crc32(bytes.into_iter());
        let stored = data(&dev, ECC + 2 * 0x36).unwrap();
        assert_eq!(stored, crc);
        // The standard check value.
        assert_eq!(crc32(b"123456789".iter().copied()), 0xcbf4_3926);
    }

    #[test]
    fn locks_fault_guarded_reads_and_blank_unguarded_ones() {
        let dev = blank();
        program(&dev, 0xc0, 0x00ab_cdef);
        assert_eq!(data(&dev, RAW + 4 * 0xc0), Ok(0x00ab_cdef));
        // Read-only still reads.
        set(&dev, 4 * 3, 1);
        assert_eq!(data(&dev, RAW_GUARDED + 4 * 0xc0), Ok(0x00ab_cdef));
        // Inaccessible, and a soft lock cannot be taken back.
        set(&dev, 4 * 3, 3);
        dev.shared
            .write_reg(4 * 3, 0xf, AliasOp::Clear, MemAttrs::DEFAULT)
            .unwrap();
        set(&dev, 4 * 3, 0);
        assert_eq!(reg(&dev, 4 * 3), 3);
        assert_eq!(data(&dev, RAW + 4 * 0xc0), Ok(u32::MAX));
        assert_eq!(data(&dev, RAW_GUARDED + 4 * 0xc0), Err(BusError::Protected));
        assert_eq!(data(&dev, ECC + 2 * 0xc0), Ok(u32::MAX));
        assert_eq!(data(&dev, ECC_GUARDED + 2 * 0xc0), Err(BusError::Protected));
        assert_ne!(reg(&dev, INTR) & INT_RD_SEC_FAIL, 0);
        // The neighbouring page is untouched, and the lock words always read.
        assert_eq!(data(&dev, RAW_GUARDED + 4 * 0x100), Ok(0));
        assert_eq!(data(&dev, RAW_GUARDED + 4 * 0xf81), Ok(0x0015_1515));
        // A reset reloads the locks from the array.
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(reg(&dev, 4 * 3), 0);
        assert_eq!(data(&dev, RAW_GUARDED + 4 * 0xc0), Ok(0x00ab_cdef));
    }

    #[test]
    fn the_data_aliases_fault_without_dctrl_and_on_every_write() {
        let dev = blank();
        set(&dev, USR, 0);
        assert_eq!(data(&dev, ECC), Err(BusError::Protected));
        assert_eq!(data(&dev, RAW), Err(BusError::Protected));
        assert_ne!(reg(&dev, INTR) & INT_DCTRL_FAIL, 0);
        // A debugger still sees the array, and disturbs nothing.
        let mut word = [0u8; 4];
        ops(&dev, RAW)
            .read(0, &mut word, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(u32::from_le_bytes(word), dev.row(0));
        set(&dev, USR, 1);
        set(&dev, INTR, INT_DCTRL_FAIL);
        assert_eq!(reg(&dev, INTR), 0);
        assert!(
            ops(&dev, 0)
                .write(0, &[0; 4], MemAttrs::DEFAULT)
                .is_err()
        );
        // Past the populated 8 kB of an ECC alias.
        assert_eq!(data(&dev, ECC + 0x2000), Err(BusError::Unassigned));
    }

    /// An OTP whose `image` slot has a host medium installed under it.
    fn backed(medium: Arc<dyn Medium>) -> Result<Otp> {
        use crate::core::hosts::HostObjects;

        let hosts = Arc::new(HostObjects::new());
        medium::install(&hosts, "otp", medium).expect("nothing else claimed the slot");
        Otp::new(
            &Props::new()
                .with("seed", Value::Uint(0x1234))
                .with("drive", "otp")
                .with_hosts(hosts),
        )
    }

    #[test]
    fn a_blank_file_becomes_a_factory_part_and_flush_writes_back_what_was_blown() {
        use crate::core::space::RamStore;

        let store = Arc::new(RamStore::new(IMAGE_BYTES as u64));
        let medium: Arc<dyn Medium> = store.clone();
        let dev = backed(Arc::clone(&medium)).unwrap();
        let row = |n: usize| {
            let mut word = [0u8; 4];
            medium.read_at(4 * n as u64, &mut word).unwrap();
            u32::from_le_bytes(word)
        };
        // All zeroes is nobody's part: it was given this chip's factory rows,
        // and the file has them after the first flush.
        assert_eq!(dev.row(ROW_NUM_GPIOS), blank().row(ROW_NUM_GPIOS));
        assert_eq!(row(ROW_NUM_GPIOS), 0);
        Device::flush(&dev).unwrap();
        assert_eq!(row(ROW_NUM_GPIOS), blank().row(ROW_NUM_GPIOS));
        assert_eq!(factory_image(0x1234, 30), {
            let mut all = vec![0u8; IMAGE_BYTES];
            medium.read_at(0, &mut all).unwrap();
            all
        });

        // A fuse blown by firmware reaches the file at the next flush.
        program(&dev, 0x100, 0x00a5_5a5a);
        assert_eq!(row(0x100), 0);
        Device::flush(&dev).unwrap();
        assert_eq!(row(0x100), 0x00a5_5a5a);

        // And a part built on that file comes up with it.
        let again = backed(medium).unwrap();
        assert_eq!(again.row(0x100), 0x00a5_5a5a);
        assert_eq!(again.row(ROW_NUM_GPIOS), dev.row(ROW_NUM_GPIOS));
    }

    #[test]
    fn a_file_that_is_not_the_whole_array_is_refused() {
        use crate::core::space::RamStore;

        let e = backed(Arc::new(RamStore::new(4096)))
            .expect_err("a quarter of the rows")
            .to_string();
        assert!(e.contains("16384"), "{e}");
    }

    /// On a board of Hazard3s, fuses that force Arm (§3.9) leave the sockets
    /// reporting Arm and raise `unselected`, which holds the harts.
    #[test]
    fn secure_boot_fuses_unselect_a_riscv_pair() {
        use crate::core::sync::{AtomicU32, Ordering};
        use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

        #[derive(Debug, Default)]
        struct Probe(AtomicU32);
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
            }
        }
        let image = factory_image(1, 30);
        let mut rows: Vec<u32> = image
            .as_chunks::<4>()
            .0
            .iter()
            .map(|w| u32::from_le_bytes(*w))
            .collect();
        for secure in [false, true] {
            if secure {
                // Three of the eight CRIT1 rows make SECURE_BOOT_ENABLE.
                for row in &mut rows[0x40..0x43] {
                    *row = 1;
                }
            }
            let dev = Otp::with_rows(rows.clone(), false, true);
            let probe = Arc::new(Probe::default());
            let id = WireIdAllocator::new().alloc();
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(&dev, UNSELECTED_PIN, WireSource::new(wire, id)).unwrap();
            Device::reset(&dev, ResetKind::Cold);
            let held = probe.0.load(Ordering::Relaxed) != 0;
            if secure {
                assert_eq!(reg(&dev, CRITICAL) & 1, 1);
                assert_eq!(reg(&dev, ARCHSEL_STATUS), 0, "secure boot selects Arm");
                assert!(held, "and the Hazard3s stay in reset");
            } else {
                assert_eq!(reg(&dev, ARCHSEL_STATUS), 3, "a blank part runs its Hazard3s");
                assert!(!held);
            }
        }
    }

    #[test]
    fn programming_only_sets_bits_and_respects_the_lock_shim() {
        let dev = blank();
        program(&dev, 0x100, 0x0000_00f0);
        program(&dev, 0x100, 0x0000_000f);
        assert_eq!(data(&dev, RAW + 4 * 0x100), Ok(0xff));
        // An ECC row, written raw the way the ROM does it.
        program(&dev, 0x101, ecc_encode(0xbeef));
        assert_eq!(data(&dev, ECC + 2 * 0x100), Ok(0xbeef_00ff));
        // Page 0 is read-only to Secure: the factory locked it.
        let chipid = dev.row(0);
        program(&dev, 0, 0x00ff_ffff);
        assert_eq!(dev.row(0), chipid);
        assert_ne!(reg(&dev, INTR) & INT_SBPI_WR_FAIL, 0);
        // The critical flags: three of eight rows make SECURE_BOOT_ENABLE.
        for row in 0x40..0x43 {
            program(&dev, row, 1);
        }
        assert_eq!(reg(&dev, CRITICAL), 0, "latched at reset, not live");
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(reg(&dev, CRITICAL), 1);
        // Secure boot forces Arm.
        set(&dev, ARCHSEL, 3);
        assert_eq!(reg(&dev, ARCHSEL), 0);
        // With DCTRL set the bridge is disconnected: nothing is programmed.
        set(&dev, USR, 1);
        set(
            &dev,
            SBPI_INSTR,
            INSTR_EXEC | INSTR_IS_WR | (TARGET_PMC << 16) | (PMC_START << 8),
        );
        assert_eq!(dev.row(0x100), 0xff);
    }

    #[test]
    fn a_hard_lock_programmed_into_a_lock_word_takes_effect_at_reset() {
        let dev = blank();
        program(&dev, 0xc5, 0x42);
        // PAGE3_LOCK1: Secure inaccessible, three copies.
        program(&dev, ROW_LOCK0 + 2 * 3 + 1, 0x0003_0303);
        assert_eq!(data(&dev, RAW + 4 * 0xc5), Ok(0x42));
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(reg(&dev, 4 * 3), 3);
        assert_eq!(data(&dev, RAW + 4 * 0xc5), Ok(u32::MAX));
        // And the lock word now protects itself.
        program(&dev, ROW_LOCK0 + 2 * 3 + 1, 0x000c_0c0c);
        assert_eq!(dev.row(ROW_LOCK0 + 2 * 3 + 1), 0x0003_0303);
    }

    #[test]
    fn a_page_key_opens_only_while_entered() {
        let dev = blank();
        // Key 1 = 0x…0002_0001, valid; page 4 needs it to read or write and
        // is inaccessible without.
        program(&dev, ROW_KEY1, ecc_encode(1));
        program(&dev, ROW_KEY1 + 1, ecc_encode(2));
        for i in 2..8 {
            program(&dev, ROW_KEY1 + i, ecc_encode(0));
        }
        program(&dev, ROW_KEY1_VALID, 0x0001_0101);
        program(&dev, 0x100, 0x77);
        let cfg = 0x40 | (1 << 3) | 1;
        program(&dev, ROW_LOCK0 + 2 * 4, cfg | cfg << 8 | cfg << 16);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(reg(&dev, KEY_VALID), 1);
        assert_eq!(data(&dev, RAW_GUARDED + 4 * 0x100), Err(BusError::Protected));
        set(&dev, CRT_KEY_W0, 0x0002_0001);
        assert_eq!(reg(&dev, CRT_KEY_W0), 0, "write-only");
        assert_eq!(data(&dev, RAW_GUARDED + 4 * 0x100), Ok(0x77));
        // The key itself is hidden once valid.
        assert_eq!(data(&dev, RAW + 4 * ROW_KEY1 as u64), Ok(u32::MAX));
        set(&dev, CRT_KEY_W0, 0);
        assert_eq!(data(&dev, RAW + 4 * 0x100), Ok(u32::MAX));
    }

    #[test]
    fn trustzone_applies_the_non_secure_locks() {
        let dev = Otp::with_rows(factory_rows(1, 30), true, false);
        let ns = MemAttrs::DEFAULT;
        let s = MemAttrs::DEFAULT.with_secure(true);
        let ops = ops(&dev, RAW_GUARDED);
        let mut word = [0u8; 4];
        // Non-secure may advance its own lock but not the Secure one.
        dev.shared.write_reg(12, 0xf, AliasOp::Write, ns).unwrap();
        assert_eq!(dev.shared.read_reg(12, ns).unwrap(), 0xc);
        assert!(ops.read(4 * 0xc0, &mut word, ns).is_err());
        assert!(ops.read(4 * 0xc0, &mut word, s).is_ok());
        assert_ne!(dev.shared.read_reg(INTR, s).unwrap() & INT_RD_NSEC_FAIL, 0);
    }

    #[test]
    fn the_irq_follows_the_enabled_and_forced_sources() {
        use crate::core::sync::{AtomicU32, Ordering};
        use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

        #[derive(Debug, Default)]
        struct Probe(AtomicU32);
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
            }
        }
        let dev = blank();
        let probe = Arc::new(Probe::default());
        let id = WireIdAllocator::new().alloc();
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(&dev, IRQ_PIN, WireSource::new(wire, id)).unwrap();
        assert_eq!(probe.0.load(Ordering::Relaxed), 0);
        set(&dev, INTE, INT_DCTRL_FAIL);
        set(&dev, USR, 0);
        let _ = data(&dev, RAW);
        assert_eq!(reg(&dev, INTS), INT_DCTRL_FAIL);
        assert_eq!(probe.0.load(Ordering::Relaxed), 1);
        set(&dev, INTR, INT_DCTRL_FAIL);
        assert_eq!(probe.0.load(Ordering::Relaxed), 0);
        set(&dev, INTE, 1);
        set(&dev, INTF, 1);
        assert_eq!(probe.0.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn bootdis_next_becomes_now_when_the_core_supply_returns() {
        let dev = blank();
        set(&dev, BOOTDIS, BOOTDIS_NEXT);
        set(&dev, BOOTDIS, 0);
        assert_eq!(reg(&dev, BOOTDIS), BOOTDIS_NEXT);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(reg(&dev, BOOTDIS), BOOTDIS_NEXT);
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(reg(&dev, BOOTDIS), BOOTDIS_NOW);
        set(&dev, BOOTDIS, 0x5afe_0001);
        assert_eq!(reg(&dev, BOOTDIS), 0);
    }

    #[test]
    fn an_image_replaces_the_factory_contents() {
        let mut image = vec![0u8; 0x42 * 4];
        image[0..4].copy_from_slice(&ecc_encode(0xcafe).to_le_bytes());
        image[0x41 * 4..].copy_from_slice(&0x0000_0008u32.to_le_bytes());
        let props = Props::new().with("image", Value::Media(Media::new("otp", image)));
        let dev = Otp::new(&props).unwrap();
        assert_eq!(data(&dev, ECC).unwrap(), 0xcafe);
        assert_eq!(data(&dev, RAW + 4 * 0x41), Ok(8));
        assert_eq!(reg(&dev, 0), 0, "no factory locks in a supplied image");
        let bad = Props::new().with("image", Value::Media(Media::new("otp", vec![0u8; 3])));
        assert!(Otp::new(&bad).is_err());
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = blank();
        program(&saved, 0x200, 0x00de_ad00);
        set(&saved, 4 * 9, 1);
        set(&saved, CRT_KEY_W0 + 4, 0x55);
        set(&saved, INTE, 0x1f);
        set(&saved, DEBUGEN, 0x105);
        set(&saved, SBPI_WDATA0, 0x0403_0201);
        let restored = Otp::new(&Props::new()).unwrap();
        crate::dev::rp2::round_trip(&saved, &restored);
        // One lock at a time: both are DEVICE rank.
        let before = saved.shared.state.lock().clone();
        assert_eq!(before, *restored.shared.state.lock());
        assert_ne!(before, State::new(factory_rows(0x1234, 30), false));
    }
