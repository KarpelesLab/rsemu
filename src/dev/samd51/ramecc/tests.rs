    use super::*;

    #[test]
    fn no_error_is_ever_flagged() {
        let r = build(&Props::new()).unwrap();
        r.poke_n(0x01, 1, 3);
        assert_eq!(r.peek_n(0x01, 1), 3);
        assert_eq!(r.peek_n(0x02, 1), 0);
        assert_eq!(r.peek_n(0x03, 1), 1, "ECCDIS");
        assert_eq!(r.irq(), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke_n(0x01, 1, 2);
        a.poke_n(0x0f, 1, 1);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x0f, 1), 1);
    }
