    use super::*;
    use crate::core::space::RamStore;
    use crate::core::value::Width;

    /// A flash on cs 0 of `bus` answering `03h` reads out of `contents`.
    #[derive(Debug)]
    struct Nor {
        contents: Vec<u8>,
        state: Mutex<(u32, u32)>,
    }

    impl crate::bus::spi::SpiSlave for Nor {
        fn format(&self) -> crate::bus::spi::Format {
            crate::bus::spi::Format::DEFAULT
        }
        fn select(&self, selected: bool) {
            if selected {
                *self.state.lock() = (0, 0);
            }
        }
        fn transfer(&self, mosi: u32) -> u32 {
            let mut st = self.state.lock();
            let (count, addr) = *st;
            let out = if count >= 4 {
                self.contents.get(addr as usize).copied().unwrap_or(0xff)
            } else {
                0xff
            };
            *st = match count {
                0 => (1, 0),
                1..=3 => (count + 1, (addr << 8) | (mosi & 0xff)),
                _ => (count + 1, addr + 1),
            };
            u32::from(out)
        }
    }

    fn board(flash: Vec<u8>, app: &[u8]) -> (Boot, Arc<AddressSpace>, Arc<RamStore>) {
        let props = Props::new();
        let mut boot = Boot::new(&props).unwrap();
        boot.app = Arc::from(app.to_vec());
        boot.bus
            .attach(
                ChipSelect(0),
                Arc::new(Nor {
                    contents: flash,
                    state: Mutex::with_rank(LockRank::DEVICE, (0, 0)),
                }),
            )
            .unwrap();
        let space = Arc::new(AddressSpace::new("mem", 64));
        let ram = Arc::new(RamStore::new(LOAD_LIMIT));
        space
            .topology()
            .map(Region::ram("sram", Arc::clone(&ram)), LOAD_ADDR)
            .unwrap();
        boot.binding.lock().space = Some(Arc::clone(&space));
        (boot, space, ram)
    }

    /// What `kflash.py` writes at flash address 0.
    fn kflash(app: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8];
        out.extend_from_slice(&(app.len() as u32).to_le_bytes());
        out.extend_from_slice(app);
        let digest = digest::sha256(&out);
        out.extend_from_slice(&digest);
        out
    }

    fn peek(space: &AddressSpace, addr: u64) -> u32 {
        space.read(addr, Width::U32, MemAttrs::DEBUG).unwrap() as u32
    }

    #[test]
    fn a_kflash_image_is_checked_and_copied_to_sram() {
        let app = [0x6f, 0x00, 0x00, 0x00, 0xaa, 0xbb];
        let (boot, space, _) = board(kflash(&app), &[]);
        boot.reset(ResetKind::Cold);
        assert!(boot.loaded(), "{:?}", boot.last_error());
        assert_eq!(peek(&space, LOAD_ADDR), 0x6f);
        assert_eq!(
            space.read(LOAD_ADDR + 4, Width::U16, MemAttrs::DEBUG).unwrap(),
            0xbbaa
        );
        let mut status = [0u8; 4];
        boot.rom
            .read(STATUS_OFFSET, &mut status, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(u32::from_le_bytes(status), 1);
    }

    #[test]
    fn a_corrupt_digest_an_encrypted_image_and_a_blank_flash_do_not_boot() {
        let mut bad = kflash(&[1, 2, 3, 4]);
        bad[6] ^= 1;
        let mut encrypted = kflash(&[1, 2, 3, 4]);
        encrypted[0] = 1;
        for (flash, why) in [
            (bad, "SHA-256"),
            (encrypted, "AES"),
            (vec![0xff; 64], "no image"),
        ] {
            let (boot, _, _) = board(flash, &[]);
            boot.reset(ResetKind::Cold);
            assert!(!boot.loaded());
            let e = boot.last_error().unwrap();
            assert!(e.contains(why), "{e}");
        }
    }

    #[test]
    fn an_application_image_skips_the_flash() {
        let (boot, space, _) = board(vec![0xff; 16], &[0x13, 0, 0, 0]);
        boot.reset(ResetKind::Cold);
        assert!(boot.loaded());
        assert_eq!(peek(&space, LOAD_ADDR), 0x13);
        assert_eq!(boot.loads(), 1);
    }

    #[cfg(feature = "cpu-riscv")]
    #[test]
    fn the_rom_program_disassembles_as_documented() {
        use crate::cpu::riscv::disasm;
        use crate::cpu::riscv::isa::Xlen;

        let listing = |base: u64, words: &[u32]| -> Vec<String> {
            (0..words.len())
                .map(|n| disasm::format_word(words[n], base + 4 * n as u64, Xlen::Rv64))
                .collect()
        };
        let want = [
            "csrrs a0, mhartid, zero",
            "auipc t0, 0x0",
            "lwu t1, 0xfc(t0)",
            "beq t1, zero, 0x8800004c",
            "bne a0, zero, 0x88000030",
            "lui t2, 0x38000000",
            "addi t1, zero, 1",
            "sw t1, 8(t2)",
            "sw t1, 0xc(t2)",
            "lui t1, 0x1000",
            "addi t1, t1, -0x2c8",
            "sw t1, 0x18(t2)",
            "lui sp, 0x40300000",
            "slli sp, sp, 1",
            "slli t3, a0, 15",
            "sub sp, sp, t3",
            "addi t2, zero, 1",
            "slli t2, t2, 31",
            "jalr zero, 0(t2)",
            "wfi",
            "jal zero, 0x8800004c",
        ];
        assert_eq!(listing(0x8800_0000, &rom_words()), want);
        let want = [
            "addi sp, sp, -0x150",
            "sd a0, 0x110(sp)",
            "sd a1, 0x118(sp)",
            "sd a2, 0x120(sp)",
            "sd a3, 0x128(sp)",
            "sd a4, 0x130(sp)",
            "sd a5, 0x138(sp)",
            "sd a6, 0x140(sp)",
            "sd a7, 0x148(sp)",
            "auipc t0, 0x0",
            "addi t0, t0, -0x3c",
            "lui t2, 0x38000000",
            "sd zero, 0(sp)",
            "sd sp, 0(t0)",
            "ld t1, 8(sp)",
            "beq t1, zero, 0x8800148c",
            "addi t3, sp, 0x10",
            "add t1, t1, t3",
            "lw a1, 0(t2)",
            "blt a1, zero, 0x88001460",
            "lbu a1, 0(t3)",
            "sw a1, 0(t2)",
            "addi t3, t3, 1",
            "bne t3, t1, 0x88001460",
            "ld a1, 0(sp)",
            "ld t1, 8(sp)",
            "add a1, a1, t1",
            "sd a1, 0(sp)",
            "jal zero, 0x8800144c",
            "ld a0, 0(sp)",
            "addi sp, sp, 0x150",
            "jalr zero, 0(ra)",
        ];
        assert_eq!(listing(0x8800_1418, &printf_words()), want);
        let printk = [jal(0, PRINTF_OFFSET as i32 - PRINTK_OFFSET as i32)];
        assert_eq!(listing(0x8800_16b0, &printk), ["jal zero, 0x88001418"]);
    }

    #[test]
    fn writes_are_refused_and_reads_have_no_side_effects() {
        let (boot, _, _) = board(kflash(&[0; 4]), &[]);
        assert_eq!(
            boot.rom.write(0, &[0; 4], MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        let mut w = [0u8; 4];
        boot.rom.read(0, &mut w, MemAttrs::DEBUG).unwrap();
        assert_eq!(u32::from_le_bytes(w), rom_words()[0]);
        assert_eq!(boot.loads(), 0);
    }

    #[test]
    fn the_status_round_trips_through_a_snapshot() {
        let (saved, _, _) = board(kflash(&[0; 4]), &[]);
        saved.reset(ResetKind::Cold);
        let (restored, _, _) = board(vec![], &[]);
        assert!(!restored.loaded());
        super::super::round_trip(&saved, &restored);
        assert!(restored.loaded());
    }
