    use super::*;
    use crate::core::device::Device;

    fn nvm() -> Block<Nvmctrl> {
        build(&Props::new().with("size", 0x10_0000u64)).unwrap()
    }

    fn store(n: &Block<Nvmctrl>, region: &str, at: u64, value: u32) {
        let r = n.region(region).unwrap();
        let c = r.as_container().unwrap();
        periph::io_of(&c.children()[1].region)
            .write(at, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn word(store: &RamStore, at: u64) -> u32 {
        Arrays::word(store, at)
    }

    fn cmd(n: &Block<Nvmctrl>, c: u32) {
        n.poke_n(0x04, 2, KEY << 8 | c);
    }

    fn flags(n: &Block<Nvmctrl>) -> u32 {
        n.peek_n(0x10, 2)
    }

    #[test]
    fn a_page_is_loaded_written_and_erased() {
        let n = nvm();
        let flash = Arc::clone(n.peripheral().flash());
        for i in 0..128u32 {
            store(&n, "flash", 0x4000 + 4 * u64::from(i), 0x1000_0000 | i);
        }
        assert_eq!(word(&flash, 0x4000), 0xffff_ffff, "only buffered so far");
        assert_eq!(n.peek_n(0x12, 2) & LOAD, LOAD);
        assert_eq!(n.peek(0x14), 0x41fc, "ADDR follows the stores");
        cmd(&n, WP);
        assert_eq!(flags(&n) & (DONE | PROGE), DONE);
        assert_eq!(word(&flash, 0x4000), 0x1000_0000);
        assert_eq!(word(&flash, 0x41fc), 0x1000_007f);
        assert_eq!(n.peek_n(0x12, 2) & LOAD, 0, "the buffer is clear again");
        // Programming only clears bits.
        store(&n, "flash", 0x4000, 0x0000_ffff);
        cmd(&n, WQW);
        assert_eq!(word(&flash, 0x4000), 0x1000_0000 & 0x0000_ffff);
        assert_eq!(word(&flash, 0x4004), 0x1000_0001, "the rest of the quad was ones");
        n.poke(0x14, 0x5000);
        cmd(&n, EB);
        assert_eq!(word(&flash, 0x4000), 0xffff_ffff, "the whole 8 KiB block");
        assert_eq!(word(&flash, 0x5ffc), 0xffff_ffff);
    }

    #[test]
    fn pbldata_resets_across_a_64_bit_boundary() {
        let n = nvm();
        // Random access, as §25.6.6.2's second example.
        store(&n, "flash", 8, 1);
        store(&n, "flash", 4, 2);
        store(&n, "flash", 12, 3);
        let buffer = n.peripheral().state.lock().buffer.clone();
        let words: Vec<u32> = (0..4)
            .map(|i| u32::from_le_bytes(buffer[4 * i..4 * i + 4].try_into().unwrap()))
            .collect();
        assert_eq!(words, [0xffff_ffff, 2, 0xffff_ffff, 3]);
    }

    #[test]
    fn automatic_quad_word_mode_writes_on_the_fourth_word() {
        let n = nvm();
        n.poke_n(0x00, 2, 0x0004 | 2 << 4);
        for i in 0..3 {
            store(&n, "flash", 0x100 + 4 * i, 0x55);
        }
        assert_eq!(word(n.peripheral().flash(), 0x100), 0xffff_ffff);
        store(&n, "flash", 0x10c, 0x55);
        assert_eq!(word(n.peripheral().flash(), 0x100), 0x55);
        assert_eq!(word(n.peripheral().flash(), 0x10c), 0x55);
    }

    #[test]
    fn locked_regions_and_the_bootloader_section_refuse() {
        let n = nvm();
        n.poke(0x14, 0x8000);
        cmd(&n, LR);
        assert_eq!(n.peek(0x18), !(1 << 1), "region 1 of 32 KiB");
        cmd(&n, EB);
        assert_eq!(flags(&n) & (LOCKE | PROGE), LOCKE | PROGE);
        n.poke_n(0x10, 2, 0xffff);
        cmd(&n, UR);
        cmd(&n, EB);
        assert_eq!(flags(&n) & LOCKE, 0);
        // BOOTPROT = 13 in the user row protects 16 KiB, after a reset.
        n.poke(0x14, AUX_BASE + USER as u32);
        cmd(&n, EP);
        let w0 = USER_DEFAULT[0] & !(0xf << 26) | 13 << 26;
        store(&n, "aux", USER, w0);
        store(&n, "aux", USER + 4, USER_DEFAULT[1]);
        store(&n, "aux", USER + 8, USER_DEFAULT[2]);
        store(&n, "aux", USER + 12, USER_DEFAULT[3]);
        cmd(&n, WQW);
        assert_eq!(word(n.peripheral().aux(), USER), w0);
        n.reset(ResetKind::Warm);
        assert_eq!(n.peek_n(0x12, 2) >> 8 & 0xf, 13);
        n.poke(0x14, 0x2000);
        cmd(&n, EB);
        assert_eq!(flags(&n) & LOCKE, LOCKE);
        n.poke_n(0x10, 2, 0xffff);
        cmd(&n, SBPDIS);
        cmd(&n, EB);
        assert_eq!(flags(&n) & LOCKE, 0);
    }

    #[test]
    fn the_security_bit_takes_effect_at_reset_and_survives_it() {
        let n = nvm();
        cmd(&n, SSB);
        assert!(!n.peripheral().secured());
        n.reset(ResetKind::Warm);
        assert!(n.peripheral().secured());
        n.reset(ResetKind::Cold);
        assert!(n.peripheral().secured(), "a fuse");
    }

    #[test]
    fn a_bad_key_or_an_unknown_command_is_a_programming_error() {
        let n = nvm();
        n.poke_n(0x04, 2, 0x5a00 | WP);
        assert_eq!(flags(&n) & PROGE, PROGE);
        n.poke_n(0x10, 2, 0xffff);
        cmd(&n, 0x2f);
        assert_eq!(flags(&n) & (PROGE | DONE), PROGE | DONE);
    }

    #[test]
    fn the_calibration_area_and_user_row_hold_the_factory_defaults() {
        let n = nvm();
        let aux = n.peripheral().aux();
        let sw1 = word(aux, 0x84);
        assert_eq!(sw1 & 0x1f, 0x09, "USB TRANSN");
        assert_eq!(sw1 >> 5 & 0x1f, 0x19, "USB TRANSP");
        assert_eq!(sw1 >> 10 & 7, 6, "USB TRIM");
        assert_eq!(word(aux, USER) >> 26 & 0xf, 0xf, "BOOTPROT");
        assert_eq!(word(aux, USER + 8), u32::MAX, "NVM LOCKS");
        assert_eq!(n.peek_n(0x12, 2) & (READY | AFIRST), READY | AFIRST);
        assert_eq!(n.peek(0x08), 1 << 31 | 6 << 16 | 2048);
    }

    #[test]
    fn a_snapshot_round_trips_the_arrays() {
        let a = nvm();
        store(&a, "flash", 0x10, 0);
        cmd(&a, WQW);
        store(&a, "flash", 0x200, 0x1234);
        let b = nvm();
        periph::round_trip(&a, &b);
        assert_eq!(word(b.peripheral().flash(), 0x10), 0);
        assert_eq!(b.peek_n(0x12, 2) & LOAD, LOAD);
    }

    /// A 1 MiB part with the SmartEEPROM configured in the user row as
    /// `SBLK` blocks per sector of `4 << psz`-byte pages, after a reset.
    fn see_nvm(sblk: u32, psz: u32) -> Block<Nvmctrl> {
        let n = nvm();
        let w1 = USER_DEFAULT[1] & !0x7f | psz << 4 | sblk;
        n.peripheral().aux().write_at(USER + 4, &w1.to_le_bytes()).unwrap();
        n.reset(ResetKind::Cold);
        n
    }

    fn see_write(n: &Block<Nvmctrl>, at: u64, bytes: &[u8]) -> MemResult {
        periph::io_of(&n.region("seeprom").unwrap()).write(at, bytes, MemAttrs::DEFAULT)
    }

    fn see_read(n: &Block<Nvmctrl>, at: u64, attrs: MemAttrs) -> MemResult<u32> {
        let mut b = [0u8; 4];
        periph::io_of(&n.region("seeprom").unwrap()).read(at, &mut b, attrs)?;
        Ok(u32::from_le_bytes(b))
    }

    /// Sector 0 of an `SBLK` = 1 SmartEEPROM on a 1 MiB part.
    const SEES0: u64 = 0x10_0000 - 2 * BLOCK;

    #[test]
    fn the_smarteeprom_reads_back_what_was_written_and_keeps_it() {
        let n = see_nvm(1, 3);
        assert_eq!(n.peek(0x2c), 1 << 8 | 3 << 16, "SEESTAT: SBLK and PSZ");
        assert_eq!(see_read(&n, 0x10, MemAttrs::DEFAULT), Ok(u32::MAX), "erased");
        see_write(&n, 0x10, &0x1234_5678u32.to_le_bytes()).unwrap();
        see_write(&n, 0x15, &[0xab]).unwrap();
        assert_eq!(see_read(&n, 0x10, MemAttrs::DEFAULT), Ok(0x1234_5678));
        assert_eq!(see_read(&n, 0x14, MemAttrs::DEFAULT), Ok(0xffff_abff));
        assert_eq!(flags(&n) & SEEWRC, SEEWRC);
        // Unbuffered: the sector holds it at once, and keeps it through a
        // reset; a 1 changed back from 0 is no harder than any other write.
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x10), 0x1234_5678);
        see_write(&n, 0x10, &u32::MAX.to_le_bytes()).unwrap();
        n.reset(ResetKind::Warm);
        assert_eq!(see_read(&n, 0x10, MemAttrs::DEFAULT), Ok(u32::MAX));
        assert_eq!(see_read(&n, 0x14, MemAttrs::DEFAULT), Ok(0xffff_abff));
        // 4 KiB of data (Table 25-6, SBLK 1, PSZ 32): past it is a fault.
        assert!(see_read(&n, 0xffc, MemAttrs::DEFAULT).is_ok());
        assert_eq!(see_read(&n, 0x1000, MemAttrs::DEFAULT), Err(BusError::Unassigned));
        assert_eq!(see_write(&n, 0x1000, &[0]), Err(BusError::Unassigned));
        // Unconfigured, there is no data at all.
        let off = nvm();
        assert_eq!(see_read(&off, 0, MemAttrs::DEFAULT), Err(BusError::Unassigned));
    }

    #[test]
    fn buffered_mode_holds_a_page_until_a_flush_or_another_page() {
        let n = see_nvm(1, 7);
        n.poke_n(0x2a, 1, 1);
        see_write(&n, 0x20, &0x55u32.to_le_bytes()).unwrap();
        assert_eq!(see_read(&n, 0x20, MemAttrs::DEFAULT), Ok(0x55));
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x20), u32::MAX, "only buffered");
        assert_eq!(n.peek(0x2c) & 2, 2, "SEESTAT.LOAD");
        // A debugger's read sees the data and flushes nothing.
        assert_eq!(see_read(&n, 0x20, MemAttrs::DEBUG), Ok(0x55));
        assert_eq!(n.peek(0x2c) & 2, 2);
        // A store into the next NVM page writes the first one out.
        see_write(&n, 0x200, &0x66u32.to_le_bytes()).unwrap();
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x20), 0x55);
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x200), u32::MAX);
        cmd(&n, SEEFLUSH);
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x200), 0x66);
        assert_eq!(n.peek(0x2c) & 2, 0);
        // A reset loses what the buffer held.
        see_write(&n, 0x24, &0x77u32.to_le_bytes()).unwrap();
        n.reset(ResetKind::Warm);
        assert_eq!(see_read(&n, 0x24, MemAttrs::DEFAULT), Ok(u32::MAX));
    }

    #[test]
    fn the_locks_refuse_writes_and_the_data_lock_is_a_fuse() {
        let n = see_nvm(1, 3);
        cmd(&n, LSEE);
        assert_eq!(n.peek(0x2c) & 8, 8);
        assert_eq!(see_write(&n, 0, &[1]), Err(BusError::Protected));
        assert_eq!(see_read(&n, 0, MemAttrs::DEFAULT), Ok(u32::MAX), "discarded");
        n.reset(ResetKind::Warm);
        assert_eq!(n.peek(0x2c) & 8, 8, "SEESTAT.LOCK is non-volatile");
        cmd(&n, USEE);
        assert!(see_write(&n, 0, &[1]).is_ok());
        cmd(&n, LSEER);
        assert_eq!(n.peek(0x2c) & 0x10, 0x10);
        assert_eq!(see_write(&n, SEE_REGS, &[1]), Err(BusError::Protected));
        assert!(see_write(&n, 0, &[2]).is_ok(), "RLOCK leaves the data alone");
        n.reset(ResetKind::Warm);
        assert_eq!(n.peek(0x2c) & 0x10, 0, "RLOCK is volatile");
        assert!(see_write(&n, SEE_REGS, &[1]).is_ok());
        assert_eq!(see_write(&n, SEE_REGS + SEE_REGS_BYTES, &[1]), Err(BusError::Unassigned));
    }

    #[test]
    fn a_full_sector_reallocates_or_with_aprdis_overflows() {
        // SBLK 1, 512-byte pages: eight virtual pages, eleven SEEPs.
        let n = see_nvm(1, 7);
        see_write(&n, 0x400, &[0x42]).unwrap();
        for i in 0..10u8 {
            // Each write sets bits the last one cleared, so takes a new SEEP.
            see_write(&n, 0, &[if i % 2 == 0 { 0x0f } else { 0xf0 }]).unwrap();
        }
        assert_eq!(n.peek(0x2c) & 1, 1, "the eleventh SEEP moved it to sector 1");
        assert_eq!(see_read(&n, 0x400, MemAttrs::DEFAULT), Ok(0xffff_ff42));
        assert_eq!(see_read(&n, 0, MemAttrs::DEFAULT), Ok(0xffff_fff0));
        assert_eq!(word(n.peripheral().flash(), SEES0 + BLOCK + 0x400), 0xffff_ff42);
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x400), u32::MAX, "sector 0 erased");
        // Clearing bits on a page that has a SEEP is free.
        let used = n.peripheral().state.lock().see.used;
        see_write(&n, 0x400, &[0x40]).unwrap();
        assert_eq!(n.peripheral().state.lock().see.used, used);

        let m = see_nvm(1, 7);
        m.poke_n(0x2a, 1, 2);
        for i in 0..11u8 {
            see_write(&m, 0, &[if i % 2 == 0 { 0x0f } else { 0xf0 }]).unwrap();
        }
        assert_eq!(flags(&m) & (SEESFULL | SEESOVF), SEESFULL);
        assert_eq!(m.peek(0x2c) & 1, 0, "no automatic reallocation");
        see_write(&m, 0, &[0xf0]).unwrap();
        assert_eq!(flags(&m) & SEESOVF, SEESOVF);
        assert_eq!(see_read(&m, 0, MemAttrs::DEFAULT), Ok(0xffff_ff0f), "lost");
        cmd(&m, SEERALOC);
        assert_eq!(m.peek(0x2c) & 1, 1);
        see_write(&m, 0, &[0xf0]).unwrap();
        assert_eq!(see_read(&m, 0, MemAttrs::DEFAULT), Ok(0xffff_fff0));
    }

    #[test]
    fn the_raw_sectors_are_out_of_reach_of_commands_and_stores() {
        let n = see_nvm(1, 3);
        n.poke(0x14, SEES0 as u32);
        cmd(&n, EB);
        assert_eq!(flags(&n) & (DONE | ADDRE), DONE | ADDRE);
        let r = n.region("flash").unwrap();
        let c = r.as_container().unwrap();
        let program = periph::io_of(&c.children()[1].region);
        assert_eq!(
            program.write(SEES0, &[0; 4], MemAttrs::DEFAULT),
            Err(BusError::Protected)
        );
        assert!(program.write(SEES0 - 4, &[0; 4], MemAttrs::DEFAULT).is_ok());
    }

    #[test]
    fn the_active_sector_is_found_in_a_flash_image() {
        let n = see_nvm(1, 3);
        let flash = n.peripheral().flash();
        flash.write_at(SEES0 + BLOCK, &0xa5u32.to_le_bytes()).unwrap();
        n.peripheral().find_active_sector();
        assert_eq!(n.peek(0x2c) & 1, 1);
        assert_eq!(see_read(&n, 0, MemAttrs::DEFAULT), Ok(0xa5));
    }

    #[test]
    fn a_snapshot_round_trips_the_smarteeprom() {
        let a = see_nvm(1, 7);
        a.poke_n(0x2a, 1, 1);
        see_write(&a, 0x30, &7u32.to_le_bytes()).unwrap();
        cmd(&a, ASEES1);
        cmd(&a, LSEER);
        let b = nvm();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x2c), a.peek(0x2c));
        assert_eq!(b.peek(0x2c) & 0x13, 0x13, "ASEES, LOAD and RLOCK");
        cmd(&b, ASEES0);
        assert_eq!(see_read(&b, 0x30, MemAttrs::DEFAULT), Ok(7), "from the page buffer");
    }
