    use super::*;
    use crate::core::space::{MemOps, RequesterId};
    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::testkit::*;
    use crate::dev::rp2::pins::{PAD_IE, PAD_OD, PAD_PDE, PAD_PUE};

    #[test]
    fn the_pads_come_up_at_the_datasheets_reset_values() {
        let bank0 = Pads::build(Variant::Bank0);
        assert_eq!(rd(&*bank0.regs, VOLTAGE_SELECT), 0);
        for n in 0..48 {
            assert_eq!(rd(&*bank0.regs, 4 + 4 * n), 0x116, "GPIO{n}");
        }
        assert_eq!(rd(&*bank0.regs, SWCLK), 0x05a);
        assert_eq!(rd(&*bank0.regs, SWD), 0x05a);
        assert_eq!(rd(&*bank0.regs, 0xcc), 0);

        let qspi = Pads::build(Variant::Qspi);
        let resets = [0x156, 0x156, 0x156, 0x15a, 0x15a, 0x15a];
        for (i, reset) in resets.into_iter().enumerate() {
            assert_eq!(rd(&*qspi.regs, 4 + 4 * i as u64), reset, "SCLK, SD0-3, SS");
        }
        assert_eq!(rd(&*qspi.regs, 0x1c), 0);
        assert_eq!(rd(&*qspi.regs, SWCLK), 0, "the QSPI block has no debug pads");
    }

    #[test]
    fn the_boot_rom_isolates_bank0_and_releases_qspi_through_the_aliases() {
        // NOTES-bootrom §1.3 step 11: 0x100 to the SET alias of all 48 Bank 0
        // pads, then to the CLR alias of the six QSPI pads.
        let bank0 = Pads::build(Variant::Bank0);
        let ops = Aliased(Arc::clone(&bank0.regs));
        for n in 0..48u64 {
            ops.write(0x2004 + 4 * n, &0x100u32.to_le_bytes(), A).unwrap();
            assert_eq!(rd(&*bank0.regs, 4 + 4 * n), 0x116);
        }
        let qspi = Pads::build(Variant::Qspi);
        let ops = Aliased(Arc::clone(&qspi.regs));
        for n in 0..6u64 {
            // A halfword store, as the ROM's `strh` is: replicated on the bus.
            ops.write(0x3004 + 4 * n, &0x100u16.to_le_bytes(), A).unwrap();
            assert_eq!(rd(&*qspi.regs, 4 + 4 * n) & PAD_ISO, 0);
        }
        assert_eq!(rd(&*qspi.regs, 0x18), 0x05a, "SS: still pulled up, input on");
    }

    /// §10.6.1, and erratum RP2350-E3 on A2: which pad register a
    /// `GPIO_NSMASK` bit opens to Non-secure code.
    #[test]
    fn non_secure_code_reaches_the_pads_gpio_nsmask_grants_or_e3_says() {
        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        let ns = A.with_secure(false);
        // GPIO8's bit: pad 8 on a fixed part, pad 0 on an A2.
        io.bank().set_security(1 << 8, RequesterId::ANONYMOUS);
        let pad = |n: u64| pads.regs.read_reg(4 + 4 * n, ns).unwrap();
        assert_eq!((pad(0), pad(8)), (0, 0x116));
        pads.regs
            .write_reg(4, 0, AliasOp::Write, ns)
            .unwrap();
        assert_eq!(rd(&*pads.regs, 4), 0x116, "pad 0 not granted");
        pads.set_erratum_e3(true);
        assert_eq!((pad(0), pad(8)), (0x116, 0));
        pads.regs
            .write_reg(4, 0, AliasOp::Write, ns)
            .unwrap();
        assert_eq!(rd(&*pads.regs, 4), 0);
        // Pad 29 is GPIO_NSMASK bit 47 on an A2; Secure code reaches all.
        io.bank().set_security(1 << 47, RequesterId::ANONYMOUS);
        assert_eq!((pad(29), pad(0)), (0x116, 0));
        assert_eq!(rd(&*pads.regs, 8 * 4 + 4), 0x116);
        // The class: `revision` 2 has it, 3 does not, `qspi` never.
        let a4 = Pads::new(&Props::new().with("revision", 3u64)).unwrap();
        assert!(!a4.regs.e3.load(Ordering::Relaxed));
        let a2 = Pads::new(&Props::new()).unwrap();
        assert!(a2.regs.e3.load(Ordering::Relaxed));
        let q = Pads::new(&Props::new().with("bank", "qspi")).unwrap();
        assert!(!q.regs.e3.load(Ordering::Relaxed));
    }

    #[test]
    fn the_registers_store_their_nine_bits() {
        let pads = Pads::build(Variant::Bank0);
        for offset in [0x04, 0xc0, SWCLK, SWD] {
            wr(&*pads.regs, offset, 0xffff_ffff);
            assert_eq!(rd(&*pads.regs, offset), 0x1ff);
            alias(&*pads.regs, offset, AliasOp::Clear, PAD_OD | PAD_ISO);
            assert_eq!(rd(&*pads.regs, offset), 0x07f);
        }
        wr(&*pads.regs, VOLTAGE_SELECT, 0xffff_ffff);
        assert_eq!(rd(&*pads.regs, VOLTAGE_SELECT), 1);
        // hw_write_masked, as gpio_set_pulls spells it.
        write_masked(&*pads.regs, 0x08, PAD_PUE, PAD_PUE | PAD_PDE);
        assert_eq!(rd(&*pads.regs, 0x08), 0x11a);
    }

    #[test]
    fn attached_pads_are_the_io_blocks_pins() {
        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        assert!(!Pads::build(Variant::Qspi).attach(Arc::clone(io.bank())));
        // Input on, isolation off, pull-up instead of pull-down: GPIO6 floats
        // high, and the IO block's own registers say so.
        let pad = 4 + 4 * 6;
        write_masked(&*pads.regs, pad, PAD_IE, PAD_IE | PAD_OD);
        alias(&*pads.regs, pad, AliasOp::Clear, PAD_ISO);
        assert_eq!(io.bank().inputs(A), 0);
        write_masked(&*pads.regs, pad, PAD_PUE, PAD_PUE | PAD_PDE);
        assert_eq!(io.bank().inputs(A), 1 << 6);
        assert_eq!(io.bank().pad(6), rd(&*pads.regs, pad));
    }

    #[test]
    fn the_qspi_registers_map_onto_the_banks_pin_order() {
        let pads = Pads::build(Variant::Qspi);
        let bank = pads.regs.bank();
        // SS is the last register and the fourth pin.
        wr(&*pads.regs, 0x18, 0x040);
        assert_eq!(bank.pad(3), 0x040);
        assert_eq!(bank.inputs(A) & (1 << 3), 0, "its pull-up is gone");
        wr(&*pads.regs, 0x08, 0x048);
        assert_eq!(bank.pad(4), 0x048, "SD0");
        assert_eq!(bank.pad(0), 0x040, "USB DP has no register here");
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        for variant in [Variant::Bank0, Variant::Qspi] {
            let saved = Pads::build(variant);
            wr(&*saved.regs, VOLTAGE_SELECT, 1);
            wr(&*saved.regs, 0x04, 0x0cb);
            wr(&*saved.regs, 0x18, 0x1a5);
            wr(&*saved.regs, SWD, 0x033);
            let restored = Pads::build(variant);
            crate::dev::rp2::round_trip(&saved, &restored);
            for offset in (0..0xd0).step_by(4) {
                assert_eq!(rd(&*saved.regs, offset), rd(&*restored.regs, offset));
            }
            assert_eq!(rd(&*restored.regs, 0x18), 0x1a5);
            Device::reset(&restored, ResetKind::Cold);
            assert_eq!(rd(&*restored.regs, VOLTAGE_SELECT), 0);
            assert_ne!(rd(&*restored.regs, 0x18), 0x1a5);
        }
    }

    #[test]
    fn the_resets_line_restores_every_pad_but_its_iso_bit() {
        use crate::dev::rp2::resetin::testkit as line;

        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        let ops = pads.mem();
        let bus = |offset: u64| {
            let mut word = [0u8; 4];
            ops.read(offset, &mut word, A).unwrap();
            u32::from_le_bytes(word)
        };
        let pin = line::wire(&pads);
        // Held, as at power-on: the boot ROM's ISO writes are dropped, which
        // its own comment calls harmless.
        assert_eq!(bus(0x04), 0);
        ops.write(0x2004, &0x100u32.to_le_bytes(), A).unwrap();
        ops.write(SWD, &0x033u32.to_le_bytes(), A).unwrap();
        line::set(&pin, false);
        assert_eq!(bus(0x04), 0x116);
        assert_eq!(bus(SWD), 0x05a);

        // gpio_init on GPIO6: input on, isolation off; a pull-up on GPIO7,
        // left isolated; and the block's own registers.
        wr(&*pads.regs, 4 + 4 * 6, 0x05a);
        wr(&*pads.regs, 4 + 4 * 7, 0x1cb);
        wr(&*pads.regs, VOLTAGE_SELECT, 1);
        wr(&*pads.regs, SWCLK, 0x033);
        assert_eq!(io.bank().inputs(A) & (1 << 6), 1 << 6, "pulled up");
        line::pulse(&pin);
        assert_eq!(bus(4 + 4 * 6), 0x016, "reset value, ISO still clear");
        assert_eq!(bus(4 + 4 * 7), 0x116, "reset value, ISO still set");
        assert_eq!(bus(VOLTAGE_SELECT), 0);
        assert_eq!(bus(SWCLK), 0x05a);
        assert_eq!(io.bank().inputs(A) & (1 << 6), 0, "input off, pulled down");

        // PADS_QSPI: the same rule, on its own reset values.
        let qspi = Pads::build(Variant::Qspi);
        let pin = line::released(&qspi);
        alias(&*qspi.regs, 0x18, AliasOp::Clear, PAD_ISO);
        wr(&*qspi.regs, 0x04, 0x1ff);
        line::pulse(&pin);
        assert_eq!(rd(&*qspi.regs, 0x18), 0x05a, "SS");
        assert_eq!(rd(&*qspi.regs, 0x04), 0x156, "SCLK");
    }

    /// §9.7: the switched core's isolation signal sets every `ISO` bit, so a
    /// pad that was driving keeps driving while its register goes back to
    /// its reset value behind the latch.
    #[test]
    fn the_isolation_signal_isolates_every_pad_and_moves_no_pin() {
        use crate::dev::rp2::pins::SioWord;
        use crate::dev::rp2::resetin::testkit::strobe;

        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        let bank = io.bank();
        // Pin 3: SIO function, driven high, pad transparent with input on.
        mux(bank, 3, 5);
        bank.sio_write(SioWord::Out, AliasOp::Set, 1 << 3, 1 << 3);
        bank.sio_write(SioWord::Oe, AliasOp::Set, 1 << 3, 1 << 3);
        wr(&*pads.regs, 0x04 + 4 * 3, 0x056);
        assert!(bank.pin_level(3));

        strobe(&pads, ISOLATE_PIN);
        for n in 0..30 {
            assert_eq!(rd(&*pads.regs, 0x04 + 4 * n), 0x116, "pad {n}");
        }
        assert!(bank.pin_level(3), "the latch holds what the pad was driving");

        // The SIO going blank behind it changes nothing either.
        bank.sio_write(SioWord::Out, AliasOp::Write, u64::MAX, 0);
        bank.sio_write(SioWord::Oe, AliasOp::Write, u64::MAX, 0);
        assert!(bank.pin_level(3));
        // Until software lifts the isolation.
        alias(&*pads.regs, 0x04 + 4 * 3, AliasOp::Clear, PAD_ISO);
        assert!(!bank.pin_level(3));
    }

    #[test]
    fn the_class_takes_bank_and_io_and_nothing_else() {
        let qspi = Pads::new(&Props::new().with("bank", "qspi")).unwrap();
        assert_eq!(qspi.regs.variant, Variant::Qspi);
        assert_eq!(Device::region(&qspi, "").unwrap().len(), BLOCK_BYTES);
        assert!(Pads::new(&Props::new().with("bank", "bank1")).is_err());
        assert!(Pads::new(&Props::new().with("pins", 30u64)).is_err());
    }
