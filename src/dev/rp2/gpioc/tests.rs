    use super::*;
    use crate::dev::rp2::sio::Sio;

    const OUT: u8 = 0;
    const OE: u8 = 4;
    const IN: u8 = 8;

    fn enc(form: Form, opc1: u8, crm: u8) -> Encoding {
        Encoding {
            form,
            opc1,
            opc2: 0,
            crn: 0,
            crm,
            crd: 0,
        }
    }

    /// A coprocessor on an SIO with banks of its own: an RP2350A's thirty
    /// user pins and the eight QSPI-bank pins.
    fn rig() -> (Gpioc, Sio) {
        let sio = Sio::default();
        let gpioc = Gpioc::new(&Props::new()).unwrap();
        gpioc.attach(sio.gpio_port());
        (gpioc, sio)
    }

    fn mcr(g: &Gpioc, opc1: u8, crm: u8, rt: u32) {
        assert_eq!(
            g.execute(enc(Form::Mcr, opc1, crm), true, u64::from(rt), true),
            Some(0)
        );
    }

    fn mcrr(g: &Gpioc, opc1: u8, crm: u8, rt: u32, rt2: u32) {
        let data = u64::from(rt) | u64::from(rt2) << 32;
        assert_eq!(g.execute(enc(Form::Mcrr, opc1, crm), true, data, true), Some(0));
    }

    fn mrc(g: &Gpioc, crm: u8) -> u32 {
        g.execute(enc(Form::Mrc, 0, crm), true, 0, true).unwrap() as u32
    }

    fn mrrc(g: &Gpioc, crm: u8) -> u64 {
        g.execute(enc(Form::Mrrc, 0, crm), true, 0, true).unwrap()
    }

    #[test]
    fn the_mask_writes_are_the_sios_put_xor_set_and_clr() {
        let (g, sio) = rig();
        for (base, oe) in [(OUT, false), (OE, true)] {
            mcr(&g, 0, base, 0x0000_00f0); // put
            assert_eq!(sio.gpio_read(oe), 0xf0);
            mcr(&g, 1, base, 0x0000_0ff0); // xor
            assert_eq!(sio.gpio_read(oe), 0xf00);
            mcr(&g, 2, base, 0x0000_000f); // set
            assert_eq!(sio.gpio_read(oe), 0xf0f);
            mcr(&g, 3, base, 0x0000_0f01); // clr
            assert_eq!(sio.gpio_read(oe), 0x00e);
            // The high word: QSPI SCK and SD0 are bits 26 and 28.
            mcr(&g, 0, base + 1, 0x1400_0000);
            assert_eq!(sio.gpio_read(oe), 0x1400_0000_0000_000e);
            mcr(&g, 1, base + 1, 0x0400_0000);
            mcr(&g, 2, base + 1, 0x8000_0000);
            mcr(&g, 3, base + 1, 0x1000_0000);
            assert_eq!(sio.gpio_read(oe), 0x8000_0000_0000_000e);
            // A put of one word leaves the other alone.
            mcr(&g, 0, base, 0x21);
            assert_eq!(sio.gpio_read(oe), 0x8000_0000_0000_0021);
            assert_eq!(mrc(&g, base), 0x21);
            assert_eq!(mrc(&g, base + 1), 0x8000_0000);
            assert_eq!(mrrc(&g, base), 0x8000_0000_0000_0021);
        }
        // The other register of each pair was never touched by its twin.
        assert_eq!(sio.gpio_read(false), sio.gpio_read(true));
    }

    #[test]
    fn the_two_word_writes_take_rt2_as_the_high_word() {
        let (g, sio) = rig();
        mcrr(&g, 0, OUT, 0x0000_0003, 0x0c00_0000);
        assert_eq!(sio.gpio_read(false), 0x0c00_0000_0000_0003);
        mcrr(&g, 1, OUT, 0x0000_0006, 0x0400_0000);
        assert_eq!(sio.gpio_read(false), 0x0800_0000_0000_0005);
        mcrr(&g, 2, OUT, 0x0000_0100, 0x1000_0000);
        assert_eq!(sio.gpio_read(false), 0x1800_0000_0000_0105);
        mcrr(&g, 3, OUT, 0x0000_0001, 0x0800_0000);
        assert_eq!(sio.gpio_read(false), 0x1000_0000_0000_0104);
        mcrr(&g, 0, OE, 0x2000_0000, 0);
        assert_eq!(sio.gpio_read(true), 0x2000_0000);
        // An RP2350A has no GPIO30 and up: those bits store nothing.
        mcrr(&g, 0, OUT, 0xffff_ffff, 0x0000_ffff);
        assert_eq!(sio.gpio_read(false), 0x3fff_ffff);
    }

    #[test]
    fn the_single_bit_writes_index_all_sixty_four_bits() {
        let (g, sio) = rig();
        for (base, oe) in [(OUT, false), (OE, true)] {
            mcrr(&g, 4, base, 5, 1); // bit put 1
            mcrr(&g, 4, base, 6, 0xffff_ffff); // only bit 0 of the value counts
            mcrr(&g, 4, base, 7, 2);
            assert_eq!(sio.gpio_read(oe), 0x60);
            mcrr(&g, 4, base, 5, 0); // bit put 0
            assert_eq!(sio.gpio_read(oe), 0x40);
            mcr(&g, 5, base, 6); // xor
            mcr(&g, 5, base, 9);
            assert_eq!(sio.gpio_read(oe), 0x200);
            mcr(&g, 6, base, 3); // set
            mcr(&g, 6, base, 32 + 27); // QSPI CSn
            assert_eq!(sio.gpio_read(oe), 0x0800_0000_0000_0208);
            mcr(&g, 7, base, 9); // clr
            assert_eq!(sio.gpio_read(oe), 0x0800_0000_0000_0008);
            // The conditional forms do nothing on an even Rt2.
            mcrr(&g, 5, base, 3, 0);
            mcrr(&g, 6, base, 4, 2);
            mcrr(&g, 7, base, 3, 0);
            assert_eq!(sio.gpio_read(oe), 0x0800_0000_0000_0008);
            mcrr(&g, 5, base, 3, 1);
            mcrr(&g, 6, base, 4, 3);
            mcrr(&g, 7, base, 32 + 27, 1);
            assert_eq!(sio.gpio_read(oe), 0x10);
            // Past the register: nothing.
            mcr(&g, 6, base, 64);
            mcr(&g, 5, base, 0x8000_0004);
            assert_eq!(sio.gpio_read(oe), 0x10);
        }
    }

    #[test]
    fn the_indexed_writes_pick_the_word_with_rt2() {
        let (g, sio) = rig();
        mcrr(&g, 8, OUT, 0x0000_00aa, 0); // put, low
        mcrr(&g, 8, OUT, 0x0c00_0000, 1); // put, high
        assert_eq!(sio.gpio_read(false), 0x0c00_0000_0000_00aa);
        mcrr(&g, 9, OUT, 0x0000_00ff, 0); // xor
        mcrr(&g, 10, OUT, 0x1000_0000, 1); // set
        mcrr(&g, 11, OUT, 0x0400_0000, 1); // clr
        assert_eq!(sio.gpio_read(false), 0x1800_0000_0000_0055);
        mcrr(&g, 10, OE, 0x0000_0001, 0);
        mcrr(&g, 10, OE, 0x0000_0001, 2); // no such word
        assert_eq!(sio.gpio_read(true), 1);
    }

    #[test]
    fn the_input_reads_are_gpio_in() {
        let (g, sio) = rig();
        // Nothing drives a pin, and QSPI CSn reads high through its pull-up.
        let pins = sio.gpio_in();
        assert_eq!(pins & 1 << (32 + 27), 1 << (32 + 27));
        assert_eq!(mrrc(&g, IN), pins);
        assert_eq!(mrc(&g, IN), 0);
        assert_eq!(mrc(&g, IN + 1), (pins >> 32) as u32);
    }

    #[test]
    fn what_the_tables_do_not_list_is_undefined() {
        let (g, sio) = rig();
        let undefined = |e: Encoding| assert_eq!(g.execute(e, true, 1, true), None, "{e:?}");
        undefined(enc(Form::Cdp, 0, 0));
        undefined(enc(Form::Mcr, 4, OUT)); // the one-register bit put
        undefined(enc(Form::Mcr, 0, IN)); // a write to GPIO_IN
        undefined(enc(Form::Mcr, 0, 2)); // CRm[1] is reserved
        undefined(enc(Form::Mcr, 5, OUT + 1)); // a bit write has no high form
        undefined(enc(Form::Mcrr, 0, OUT + 1));
        undefined(enc(Form::Mcrr, 12, OUT));
        undefined(enc(Form::Mrc, 1, OUT));
        undefined(enc(Form::Mrc, 0, 12));
        undefined(enc(Form::Mrrc, 0, IN + 1));
        undefined(Encoding {
            opc2: 1,
            ..enc(Form::Mrc, 0, OUT)
        });
        undefined(Encoding {
            crn: 1,
            ..enc(Form::Mcr, 2, OUT)
        });
        // The `2` forms.
        assert_eq!(g.execute(enc(Form::Mcr, 2, OUT), false, 1, true), None);
        assert_eq!(sio.gpio_read(false), 0);
    }

    #[test]
    fn non_secure_code_has_no_pins() {
        let (g, sio) = rig();
        mcr(&g, 2, OUT, 0x10);
        assert_eq!(g.execute(enc(Form::Mcr, 2, OUT), true, 0x20, false), Some(0));
        assert_eq!(sio.gpio_read(false), 0x10);
        assert_eq!(g.execute(enc(Form::Mrc, 0, OUT), true, 0, false), Some(0));
        assert_eq!(g.execute(enc(Form::Mrrc, 0, IN), true, 0, false), Some(0));
        // An unlisted instruction is UNDEFINED in either state.
        assert_eq!(g.execute(enc(Form::Cdp, 0, 0), true, 0, false), None);
    }

    /// §10.6.1: with `GPIO_NSMASK` granting a pin, Non-secure instructions
    /// reach that pin and nothing else, in every form.
    #[test]
    fn non_secure_code_reaches_the_pins_gpio_nsmask_grants() {
        use crate::dev::rp2::pins::PinBank;
        let (g, sio) = rig();
        let (bank0, qspi) = (PinBank::bank0(30), PinBank::qspi());
        assert!(sio.attach_banks(Arc::clone(&bank0), Arc::clone(&qspi)));
        // GPIO4 and QSPI SD3 (bit 31 of the high word).
        bank0.set_security(1 << 4, RequesterId::ANONYMOUS);
        qspi.set_security(1 << 7, RequesterId::ANONYMOUS);
        mcr(&g, 0, OUT, 0x31);
        let ns = |opc1, crm, data| g.execute(enc(Form::Mcrr, opc1, crm), true, data, false);
        // Put both words: only the granted bits move.
        assert_eq!(ns(0, OUT, u64::MAX), Some(0));
        assert_eq!(sio.gpio_read(false), 0x8000_0000_0000_0031);
        assert_eq!(ns(0, OUT, 0), Some(0));
        assert_eq!(sio.gpio_read(false), 0x21);
        // A single bit not granted does nothing; a granted one does.
        assert_eq!(ns(4, OUT, 5 | 1 << 32), Some(0));
        assert_eq!(ns(4, OUT, 4 | 1 << 32), Some(0));
        assert_eq!(sio.gpio_read(false), 0x31);
        assert_eq!(g.execute(enc(Form::Mrrc, 0, OUT), true, 0, false), Some(0x10));
        assert_eq!(mrrc(&g, OUT), 0x31, "Secure code sees every pin");
    }

    #[test]
    fn unattached_it_reads_zero_and_drops_writes() {
        let g = Gpioc::new(&Props::new()).unwrap();
        mcr(&g, 2, OUT, 0x10);
        assert_eq!(mrrc(&g, OUT), 0);
        assert_eq!(mrrc(&g, IN), 0);
    }

    #[test]
    fn a_coprocessor_write_and_a_register_write_are_one_state() {
        let (g, sio) = rig();
        sio.gpio_write(false, AliasOp::Set, 0x3);
        mcr(&g, 3, OUT, 0x1);
        mcr(&g, 6, OE, 1);
        assert_eq!(sio.gpio_read(false), 0x2);
        assert_eq!(mrc(&g, OUT), 0x2);
        // GPIO1 is an output driving high: once its pad is out of isolation
        // and on function 5 the pin follows. That path is the banks', and
        // `tests/rp2350_coproc.rs` runs it with real firmware.
        assert_eq!(sio.gpio_read(true), 0x2);
    }

    #[test]
    fn the_class_takes_a_sio_link_and_nothing_else() {
        assert!(Gpioc::new(&Props::new().with("pins", crate::core::props::Value::from(3u64))).is_err());
        assert_eq!(CLASS.name, "rp.gpioc");
        assert_eq!(schemas().len(), 1);
    }
