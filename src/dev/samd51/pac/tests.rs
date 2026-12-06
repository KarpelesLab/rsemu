    use super::*;
    use crate::core::device::Device;

    /// SERCOM2 is peripheral 9 on bridge B: PERID 41.
    const SERCOM2: u32 = 41;

    #[test]
    fn an_access_error_is_an_event_with_erreo() {
        let p = build(&Props::new()).unwrap();
        let quiet = p.shared().run(|p, ctx| {
            p.report(ctx, 41);
            alloc::format!("{ctx:?}")
        });
        assert!(!quiet.contains("High"), "ERREO off: {quiet}");
        p.poke(0x04, 1);
        let loud = p.shared().run(|p, ctx| {
            p.report(ctx, 41);
            alloc::format!("{ctx:?}")
        });
        assert!(loud.contains("(0, High), (0, Low)"), "ev-accerr pulsed: {loud}");
    }

    #[test]
    fn set_clear_and_lock_follow_wrctrl() {
        let p = build(&Props::new()).unwrap();
        assert_eq!(p.peek(0x34), 0x1_0000);
        p.poke(0x00, KEY_SET << 16 | SERCOM2);
        assert!(p.peripheral().protected(SERCOM2));
        assert_eq!(p.peek(0x38), 0x02 | 1 << 9);
        p.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert!(!p.peripheral().protected(SERCOM2));
        assert_eq!(p.peek(0x14), 0, "no error so far");
        p.poke(0x00, KEY_SETLCK << 16 | SERCOM2);
        p.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert!(p.peripheral().protected(SERCOM2), "locked until reset");
        assert_eq!(p.peek(0x14) & PAC_FLAG, PAC_FLAG, "a write to a locked protection");
        p.reset(ResetKind::Warm);
        assert!(!p.peripheral().protected(SERCOM2));
    }

    #[test]
    fn wrctrl_errors_set_the_pac_flag_and_change_nothing() {
        let p = build(&Props::new()).unwrap();
        let errs = |p: &Block<Pac>| {
            let e = p.peek(0x14) & PAC_FLAG;
            p.poke(0x14, PAC_FLAG);
            e
        };
        // The DSU (33) starts protected: a second SET is a double write.
        p.poke(0x00, KEY_SET << 16 | 33);
        assert_eq!(errs(&p), PAC_FLAG);
        p.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert_eq!(errs(&p), PAC_FLAG, "a double clear");
        p.poke_n(0x00, 2, SERCOM2);
        assert_eq!(errs(&p), PAC_FLAG, "a halfword store");
        p.poke(0x00, 7 << 16 | SERCOM2);
        assert_eq!(errs(&p), PAC_FLAG, "an unknown key");
        p.poke(0x00, KEY_OFF << 16 | SERCOM2);
        assert_eq!(errs(&p), 0);
        assert!(!p.peripheral().protected(SERCOM2));
    }

    #[test]
    fn a_report_raises_the_flag_and_the_interrupt() {
        let p = build(&Props::new()).unwrap();
        p.shared().run(|p, ctx| p.report(ctx, SERCOM2));
        assert_eq!(p.peek(0x18), 1 << 9);
        assert_eq!(p.irq(), 0, "ERR not enabled");
        p.poke_n(0x09, 1, 1);
        p.shared().refresh_irq();
        assert_eq!(p.irq(), 1);
        p.poke(0x18, 1 << 9);
        assert_eq!(p.irq(), 0);
        // INTFLAGn stay writable under the PAC's own protection.
        assert_eq!(p.peripheral().pac_exempt(0x18), u32::MAX);
        assert_eq!(p.peripheral().pac_exempt(0x04), 0);
    }

    #[test]
    fn a_protected_block_refuses_stores_but_not_its_exempt_registers() {
        use crate::core::space::MemAttrs;
        use crate::dev::samd51::sercom;

        let pac = build(&Props::new()).unwrap();
        let s2 = sercom::build(&Props::new()).unwrap();
        s2.attach_pac(pac.shared(), Some(SERCOM2));
        let regs = s2.region("regs").unwrap();
        let ops = periph::io_of(&regs);
        let store = |at: u64, v: u32, attrs| ops.write(at, &v.to_le_bytes(), attrs);
        assert!(store(0x0c, 0x55, MemAttrs::DEFAULT).is_ok(), "unprotected: BAUD lands");
        pac.poke(0x00, KEY_SET << 16 | SERCOM2);
        assert_eq!(store(0x0c, 0x66, MemAttrs::DEFAULT), Err(BusError::Protected));
        assert_eq!(s2.peek_n(0x0c, 2), 0x55, "the write is discarded");
        assert_eq!(pac.peek(0x18), 1 << 9, "INTFLAGB.SERCOM2");
        // INTFLAG and DATA stay writable; a debugger is never refused.
        assert!(ops.write(0x18, &[0xff], MemAttrs::DEFAULT).is_ok());
        assert!(store(0x28, 0x41, MemAttrs::DEFAULT).is_ok());
        assert!(store(0x0c, 0x77, MemAttrs::DEBUG).is_ok());
        assert_eq!(s2.peek_n(0x0c, 2), 0x77);
        pac.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert!(store(0x0c, 0x88, MemAttrs::DEFAULT).is_ok());
        assert_eq!(s2.peek_n(0x0c, 2), 0x88);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x00, KEY_SETLCK << 16 | 70);
        a.shared().run(|p, ctx| p.report(ctx, 70));
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert!(b.peripheral().protected(70));
        assert_eq!(b.peek(0x1c), 1 << 6);
    }
