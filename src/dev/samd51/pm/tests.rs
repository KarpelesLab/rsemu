    use super::*;

    #[test]
    fn a_sleepcfg_write_is_ready_at_once() {
        let pm = build(&Props::new()).unwrap();
        assert_eq!(pm.peek_n(0x01, 1), 2);
        pm.poke_n(0x05, 1, SLEEPRDY);
        pm.poke_n(0x01, 1, 4);
        assert_eq!(pm.peek_n(0x01, 1), 4);
        assert_eq!(pm.peek_n(0x06, 1), SLEEPRDY);
        assert_eq!(pm.irq(), 1);
        pm.poke_n(0x06, 1, SLEEPRDY);
        assert_eq!(pm.irq(), 0);
        // A byte to INTENCLR leaves its neighbours alone.
        assert_eq!(pm.peek_n(0x05, 1), 1);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke_n(0x01, 1, 5);
        a.poke_n(0x12, 1, 0x83);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x12, 1), 0x83);
    }
