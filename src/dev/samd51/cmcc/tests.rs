    use super::*;

    #[test]
    fn csts_follows_cen() {
        let c = build(&Props::new()).unwrap();
        assert_eq!(c.peek(0x00), TYPE);
        assert_eq!(c.peek(0x0c), 0);
        c.poke(0x08, 1);
        assert_eq!(c.peek(0x0c), 1);
        c.poke(0x20, 1); // INVALL
        assert_eq!(c.peek(0x20), 0, "write-only");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x08, 1);
        a.poke(0x10, 3);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x10), 3);
    }
